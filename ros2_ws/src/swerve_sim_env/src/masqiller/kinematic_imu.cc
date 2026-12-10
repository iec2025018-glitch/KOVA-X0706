// masqiller (sim only): kinematic accelerometer input for the gz IMU sensors of one model.
//
// Why: a gz IMU publishes ONE physics-step sample of the DART link acceleration per output (no averaging, no
// filter). The wheel velocity commands step every 20 ms (50 Hz driver); the DART velocity servos follow each step
// within one physics step, so the chassis acceleration is a train of 1-step impulses at 50 Hz. A 100 / 200 Hz IMU
// samples every 10th / 5th step, phase-locked to that train: depending on the phase it reads ~0.4x or ~3-7x the
// true deceleration (aliasing; slip agent v330 / v330L). Static gravity and sliding decelerations are smooth.
//
// What: every physics step (Update, after the Physics system, priority 0 > -64) for each IMU sensor of the model:
//   v_s     = world linear velocity of the SENSOR point (Physics component)
//   a_world = (v_s[k] - v_s[k-N]) / (N dt) N = physics steps per IMU sample (box average over one sample period:
//                                          zeros at every multiple of the IMU rate, so nothing aliases to DC)
//   a_s     = R_s^T a_world                (sensor frame)
//   out     = 2nd-order Butterworth low-pass of a_s at the accelerometer bandwidth (default: BMI088 normal mode,
//             Table 8 of the datasheet: ODR 100 Hz -> 40 Hz, 200 Hz -> 80 Hz; ODR = the sensor's update_rate)
// (the debug CSV 'kin' columns are the 1-step derivative (v[k] - v[k-1]) / dt, i.e. the truth before filtering)
// and writes `out` to the sensor's LinearAcceleration component, which the gz Imu system reads in PostUpdate:
// it then subtracts gravity and applies the sensor's own <noise> model and publishes on its usual topic, so
// topics, frames, noise and gyro are unchanged; only the acceleration source differs.
//
// SDF (model plugin, added by spawn_masqiller.launch.py with imu_accel_source:=kinematic|diagnose):
//   <plugin filename="gz-sim-masq-kinematic-imu-system" name="masqiller::KinematicImu">
//     <mode>kinematic</mode>          <!-- kinematic: overwrite | diagnose: only log (gz accel untouched) -->
//     <sensors>imu imu_a</sensors>    <!-- optional: sensor names; empty = every IMU of the model -->
//     <cutoff_hz>0</cutoff_hz>        <!-- optional: 0 / absent = BMI088 table by update_rate; < 0 = no filter -->
//     <debug_csv>/path/f.csv</debug_csv>  <!-- optional per-step log: t, sensor, dart xyz, kin xyz, out xyz -->
//     <debug_max_s>120</debug_max_s>  <!-- optional: stop logging after this sim time -->
//   </plugin>
#include <array>
#include <chrono>
#include <deque>
#include <cmath>
#include <fstream>
#include <map>
#include <memory>
#include <set>
#include <sstream>
#include <string>

#include <gz/common/Console.hh>
#include <gz/math/Pose3.hh>
#include <gz/math/Vector3.hh>
#include <gz/plugin/Register.hh>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/Imu.hh>
#include <gz/sim/components/LinearAcceleration.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/LinearVelocity.hh>
#include <gz/sim/components/Pose.hh>
#include <sdf/Element.hh>

namespace masqiller
{
using gz::math::Vector3d;

/// BMI088 accelerometer, normal filter mode (acc_bwp 0xA): 3 dB cutoff by ODR (datasheet Table 8).
static double Bmi088Cutoff(double odr)
{
  static const std::array<std::array<double, 2>, 8> table{{{12.5, 5}, {25, 10}, {50, 20}, {100, 40},
                                                            {200, 80}, {400, 145}, {800, 230}, {1600, 280}}};
  double best = table[0][1], err = 1e18;
  for (const auto &row : table)
  {
    const double e = std::abs(std::log(row[0] / std::max(odr, 1e-3)));
    if (e < err) { err = e; best = row[1]; }
  }
  return best;
}

/// 2nd-order Butterworth low-pass (bilinear transform, prewarped), one per axis.
struct Biquad
{
  double b0{1}, b1{0}, b2{0}, a1{0}, a2{0};
  double x1{0}, x2{0}, y1{0}, y2{0};
  bool primed{false}, bypass{true};

  void Design(double fc, double fs)
  {
    bypass = !(fc > 0.0) || fc >= 0.45 * fs;
    if (bypass) return;
    const double k = std::tan(M_PI * fc / fs), s2 = std::sqrt(2.0);
    const double n = 1.0 / (1.0 + s2 * k + k * k);
    b0 = k * k * n; b1 = 2.0 * b0; b2 = b0;
    a1 = 2.0 * (k * k - 1.0) * n; a2 = (1.0 - s2 * k + k * k) * n;
  }
  double Step(double x)
  {
    if (bypass) return x;
    if (!primed) { x1 = x2 = y1 = y2 = x; primed = true; }   // start at steady state: no start-up transient
    const double y = b0 * x + b1 * x1 + b2 * x2 - a1 * y1 - a2 * y2;
    x2 = x1; x1 = x; y2 = y1; y1 = y;
    return y;
  }
};

struct Track
{
  std::string name;
  double rate{100.0};
  double cutoff{40.0};
  double fsDesigned{0.0};
  bool havePrev{false};
  Vector3d vPrev;
  std::deque<Vector3d> vHist;   // last N+1 sensor-point velocities (box average over one IMU sample period)
  std::array<Biquad, 3> lp;
};

class KinematicImu : public gz::sim::System,
                     public gz::sim::ISystemConfigure,
                     public gz::sim::ISystemPreUpdate,
                     public gz::sim::ISystemUpdate
{
public:
  void Configure(const gz::sim::Entity &_entity, const std::shared_ptr<const sdf::Element> &_sdf,
                 gz::sim::EntityComponentManager &, gz::sim::EventManager &) override
  {
    this->model = _entity;
    if (_sdf->HasElement("mode"))
      this->diagnose = _sdf->Get<std::string>("mode") == "diagnose";
    if (_sdf->HasElement("sensors"))
    {
      std::istringstream ss(_sdf->Get<std::string>("sensors"));
      for (std::string s; ss >> s;) this->only.insert(s);
    }
    if (_sdf->HasElement("cutoff_hz")) this->cutoffOverride = _sdf->Get<double>("cutoff_hz");
    if (_sdf->HasElement("debug_max_s")) this->debugMax = _sdf->Get<double>("debug_max_s");
    if (_sdf->HasElement("debug_csv"))
    {
      const auto path = _sdf->Get<std::string>("debug_csv");
      if (!path.empty())
      {
        this->csv.open(path);
        if (this->csv)
          this->csv << "t,sensor,dart_x,dart_y,dart_z,kin_x,kin_y,kin_z,out_x,out_y,out_z\n";
        else
          gzerr << "[KinematicImu] cannot open debug_csv " << path << "\n";
      }
    }
    gzmsg << "[KinematicImu] mode " << (this->diagnose ? "diagnose (gz accel untouched)" : "kinematic")
          << (this->only.empty() ? std::string(", all IMUs of the model") : ", selected IMUs") << "\n";
  }

  void PreUpdate(const gz::sim::UpdateInfo &, gz::sim::EntityComponentManager &_ecm) override
  {
    // sensors are created after the model's plugins are configured: pick up new IMUs of this model, and make
    // the Physics system fill the world velocity / pose of the sensor point
    _ecm.Each<gz::sim::components::Imu, gz::sim::components::Name>(
        [&](const gz::sim::Entity &_e, const gz::sim::components::Imu *_imu,
            const gz::sim::components::Name *_name) -> bool
        {
          if (this->tracks.count(_e) || this->ignored.count(_e)) return true;
          if (gz::sim::topLevelModel(_e, _ecm) != this->model ||
              (!this->only.empty() && !this->only.count(_name->Data())))
          {
            this->ignored.insert(_e);
            return true;
          }
          Track t;
          t.name = _name->Data();
          t.rate = _imu->Data().UpdateRate() > 0 ? _imu->Data().UpdateRate() : 100.0;
          t.cutoff = this->cutoffOverride > 0 ? this->cutoffOverride
                   : (this->cutoffOverride < 0 ? 0.0 : Bmi088Cutoff(t.rate));
          if (!_ecm.Component<gz::sim::components::WorldLinearVelocity>(_e))
            _ecm.CreateComponent(_e, gz::sim::components::WorldLinearVelocity());
          if (!_ecm.Component<gz::sim::components::WorldPose>(_e))
            _ecm.CreateComponent(_e, gz::sim::components::WorldPose());
          gzmsg << "[KinematicImu] " << t.name << ": " << t.rate << " Hz, low-pass "
                << (t.cutoff > 0 ? std::to_string(t.cutoff) + " Hz" : std::string("off")) << "\n";
          this->tracks.emplace(_e, std::move(t));
          return true;
        });
  }

  void Update(const gz::sim::UpdateInfo &_info, gz::sim::EntityComponentManager &_ecm) override
  {
    if (_info.paused) return;
    const double dt = std::chrono::duration<double>(_info.dt).count();
    const double t = std::chrono::duration<double>(_info.simTime).count();
    if (!(dt > 0.0)) return;
    const bool reset = t < this->lastT;          // sim time went backwards (world reset)
    this->lastT = t;
    for (auto &[e, tr] : this->tracks)
    {
      auto *vC = _ecm.Component<gz::sim::components::WorldLinearVelocity>(e);
      auto *pC = _ecm.Component<gz::sim::components::WorldPose>(e);
      auto *aC = _ecm.Component<gz::sim::components::LinearAcceleration>(e);
      if (!vC || !pC || !aC) continue;
      const Vector3d v = vC->Data();
      if (!tr.havePrev || reset)
      {
        tr.vPrev = v; tr.havePrev = true;
        tr.vHist.assign(1, v);
        continue;                                // no derivative yet: leave the gz value this step
      }
      const double fs = 1.0 / dt;
      if (std::abs(fs - tr.fsDesigned) > 1e-6 * fs)
      {
        for (auto &f : tr.lp) f.Design(tr.cutoff, fs);
        tr.fsDesigned = fs;
      }
      const auto &rot = pC->Data().Rot();
      const Vector3d kin = rot.RotateVectorReverse((v - tr.vPrev) / dt);   // 1-step derivative (debug / truth)
      tr.vPrev = v;
      const std::size_t nBox = std::max<std::size_t>(1, static_cast<std::size_t>(std::lround(fs / tr.rate)));
      tr.vHist.push_back(v);
      while (tr.vHist.size() > nBox + 1) tr.vHist.pop_front();
      const double span = (tr.vHist.size() - 1) * dt;
      const Vector3d box = rot.RotateVectorReverse((tr.vHist.back() - tr.vHist.front()) / span);
      const Vector3d out(tr.lp[0].Step(box.X()), tr.lp[1].Step(box.Y()), tr.lp[2].Step(box.Z()));
      if (this->csv && t <= this->debugMax)
      {
        const Vector3d d = aC->Data();
        this->csv << t << ',' << tr.name << ',' << d.X() << ',' << d.Y() << ',' << d.Z() << ',' << kin.X() << ','
                  << kin.Y() << ',' << kin.Z() << ',' << out.X() << ',' << out.Y() << ',' << out.Z() << '\n';
      }
      if (!this->diagnose)
        *aC = gz::sim::components::LinearAcceleration(out);
    }
  }

private:
  gz::sim::Entity model{gz::sim::kNullEntity};
  bool diagnose{false};
  double cutoffOverride{0.0};
  double debugMax{1e18};
  double lastT{-1.0};
  std::set<std::string> only;
  std::set<gz::sim::Entity> ignored;
  std::map<gz::sim::Entity, Track> tracks;
  std::ofstream csv;
};
}  // namespace masqiller

GZ_ADD_PLUGIN(masqiller::KinematicImu, gz::sim::System, masqiller::KinematicImu::ISystemConfigure,
              masqiller::KinematicImu::ISystemPreUpdate, masqiller::KinematicImu::ISystemUpdate)
GZ_ADD_PLUGIN_ALIAS(masqiller::KinematicImu, "masqiller::KinematicImu")
