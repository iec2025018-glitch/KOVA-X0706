// TerrainZones: per-wheel soil physics and terrain effects for the Yosemite world (Suite A).
//
// Gazebo Sim 10 ships DART, Bullet and TPE; none of them reads <ode><kp>/<kd>/<soft_cfm>,
// so swamp "softness" cannot come from contact stiffness. This system supplies it instead:
// every step, for each wheel link of the robot that is on the ground, it looks up the
// surface class under the wheel in a 1 m raster (built from NAIP + 3DEP lidar) and applies
//   rolling resistance   F = -crr * N * v_h / max(|v_h|, v0)      (classes without soil data)
//   viscous mud drag     F = -c_visc * v_h
//   sponge damping       F = -c_vert * v_z
// where N is the robot's weight shared over the grounded wheels. Sinking itself is geometric:
// the collision mesh of soft classes sits `sink` metres below the visual surface.
//
// Optional extensions (all enabled by extra SDF elements, see models/yosemite_real/
// yosemite_effects/terrainzones_params.xml and its README):
//  * Terramechanics (<soil>): Bekker pressure-sinkage gives the static sinkage z and the
//    compaction resistance Rc (replaces crr*N); Janosi-Hanamoto shear limits the thrust the
//    soil can carry at the current slip, H(s). DART friction is rigid, so any contact traction
//    above H is cancelled by an opposing force on the wheel: the net soil thrust becomes H(s).
//    Wheel load W comes from the wheel's contact wrench (Physics ContactSensorData).
//  * Moisture (<moisture_map>, gravimetric %): wetter cells than a soil row weaken kc, kphi, c
//    and phi with the rates given on the row.
//  * Standing water (<water_map>, mm): riverbed-like soil + drag where depth > 0, buoyancy of
//    wheels and chassis, quadratic water drag on the chassis.
//  * Vegetation (<veg_map>, 0-255 stem density): push-through drag on wheels and chassis.
//  * Particles: wheel dust (<dust_map>), mud / water spray (<splash_map>) and wind-blown dust
//    on gusts (<ambient_dust>) as gz-sim particle emitters created at run time; rate follows
//    wheel speed x slip x dust potential, particles drift with the WindEffects wind, and the GPU
//    lidar sees them through `particle_scatter_ratio`.
//
// Topics (gz, all std strings, ~10 Hz of sim time):
//   <topic> (/terrain/surface), unchanged:  fl_wheel=wet_marsh:18.2;fr_wheel=...
//   <wheels_topic> (/terrain/wheels):  fl_wheel=dry_meadow:R=5.6:z=0.0050:s=0.12:H=8.1:W=40.2:...
//   <effects_topic> (/terrain/effects): wind_ms=2.71;wind_from_deg=246;...
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <fstream>
#include <map>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

#include <gz/common/Console.hh>
#include <gz/math/Pose3.hh>
#include <gz/math/Quaternion.hh>
#include <gz/math/Vector3.hh>
#include <gz/msgs/contacts.pb.h>
#include <gz/msgs/particle_emitter.pb.h>
#include <gz/msgs/stringmsg.pb.h>
#include <gz/msgs/Utility.hh>
#include <gz/plugin/Register.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/Collision.hh>
#include <gz/sim/components/ContactSensorData.hh>
#include <gz/sim/components/Inertial.hh>
#include <gz/sim/components/LinearVelocity.hh>
#include <gz/sim/components/Link.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/ParentEntity.hh>
#include <gz/sim/components/ParticleEmitter.hh>
#include <gz/sim/components/Pose.hh>
#include <gz/sim/components/Wind.hh>
#include <gz/transport/Node.hh>

namespace swerve_sim_env
{
using gz::math::Vector3d;

constexpr double kG = 9.80665;
constexpr double kRhoWater = 1000.0;

struct Surface
{
  std::string name{"unknown"};
  double crr{0.0}, cVisc{0.0}, cVert{0.0}, sink{0.0}, mu{1.0};
};

// Bekker / Janosi-Hanamoto soil row (SI after Configure)
struct Soil
{
  bool valid{false};
  double w{0}, n{1}, kc{0}, kphi{0}, c{0}, phi{0}, K{0.02};
  double dkc{0}, dkphi{0}, dc{0}, dphi{0};
  double visc{1};   // share of the surface's c_visc kept on top of Bekker
};

// effective soil at the wheel's current cell (cached until the cell changes)
struct SoilEff
{
  bool valid{false};
  double n{1}, k{0}, c{0}, tanPhi{0}, K{0.02}, zCoef{0}, zExp{1};
};

struct EmitterCfg
{
  bool enabled{false};
  std::string sprite, colors;
  double perM{0}, lifetime{1}, size{0.1}, scaleRate{0}, kick{0}, lift{0}, scatter{0};
};

struct Wheel
{
  gz::sim::Entity entity{gz::sim::kNullEntity};
  gz::sim::Entity steer{gz::sim::kNullEntity};
  std::array<gz::sim::Entity, 4> colls{};
  int nColl{0};
  std::string name;
  int lastClass{-1};
  double lastForce{0.0};   // horizontal soil resistance last step (N), for /terrain/surface
  // soil cache
  long lastIdx{-1};
  int lastSoilClass{-1};
  SoilEff soil;
  double wFilt{0.0};
  // window accumulators (cleared at every publish)
  double aR{0}, aZ{0}, aS{0}, aH{0}, aW{0}, aCut{0}, aVeg{0}, aBuoy{0}, aCur{0};
  Vector3d aV, aF;
  double aSlipV{0};
  int nAcc{0}, nGround{0};
  // last cell values
  double moist{0}, dustPot{0}, splashPot{0}, water{0}, veg{0};
  // particle emitters
  gz::sim::Entity dustEm{gz::sim::kNullEntity}, splashEm{gz::sim::kNullEntity};
  double dustRate{0}, splashRate{0};
};

class TerrainZones : public gz::sim::System,
                     public gz::sim::ISystemConfigure,
                     public gz::sim::ISystemPreUpdate
{
public:
  void Configure(const gz::sim::Entity &_entity, const std::shared_ptr<const sdf::Element> &_sdf,
                 gz::sim::EntityComponentManager &, gz::sim::EventManager &) override
  {
    this->world = _entity;
    auto get = [&](const char *k, auto def) {
      return _sdf->Get<decltype(def)>(k, def).first;
    };
    this->modelName = get("model_name", std::string("swerve_rig"));
    this->suffix = get("link_suffix", std::string("_wheel"));
    this->wheelRadius = get("wheel_radius", 0.075);
    this->band = get("contact_band", 0.04);
    this->ox = get("origin_x", 0.0);
    this->oy = get("origin_y", 0.0);
    this->res = get("resolution", 1.0);
    this->width = get("width", 0);
    this->height = get("height", 0);
    this->topic = get("topic", std::string("/terrain/surface"));
    // extensions
    this->wheelWidth = get("wheel_width", 0.05);
    this->steerSuffix = get("steer_link_suffix", std::string("_steer"));
    this->chassisName = get("chassis_link", std::string("base_link"));
    this->chassisSize = get("chassis_size", Vector3d(0.30, 0.22, 0.08));
    this->wheelsTopic = get("wheels_topic", std::string());
    this->effectsTopic = get("effects_topic", std::string());
    this->tractionLimit = get("traction_limit", true);
    this->waterClass = get("water_class", -1);

    for (auto e = _sdf->FindElement("surface"); e; e = e->GetNextElement("surface"))
    {
      Surface s;
      int id = 0;
      e->GetAttribute("id")->Get(id);
      e->GetAttribute("name")->Get(s.name);
      if (auto a = e->GetAttribute("crr")) a->Get(s.crr);
      if (auto a = e->GetAttribute("c_visc")) a->Get(s.cVisc);
      if (auto a = e->GetAttribute("c_vert")) a->Get(s.cVert);
      if (auto a = e->GetAttribute("sink")) a->Get(s.sink);
      if (auto a = e->GetAttribute("mu")) a->Get(s.mu);
      this->surfaces[id] = s;
    }
    auto attr = [](const sdf::ElementConstPtr &e, const char *k, double def) {
      double v = def;
      if (e && e->HasAttribute(k))
        e->GetAttribute(k)->Get(v);
      return v;
    };
    auto sattr = [](const sdf::ElementConstPtr &e, const char *k) {
      std::string v;
      if (e && e->HasAttribute(k))
        e->GetAttribute(k)->Get(v);
      return v;
    };
    for (auto e = _sdf->FindElement("soil"); e; e = e->GetNextElement("soil"))
    {
      const int id = static_cast<int>(attr(e, "class", -1));
      if (id < 0 || id > 255)
        continue;
      Soil &s = this->soils[id];
      s.valid = true;
      s.w = attr(e, "w", 0);
      s.n = attr(e, "n", 1.0);
      s.kc = attr(e, "kc", 0) * 1e3;      // kN/m^(n+1) -> N/m^(n+1)
      s.kphi = attr(e, "kphi", 0) * 1e3;  // kN/m^(n+2) -> N/m^(n+2)
      s.c = attr(e, "c", 0) * 1e3;        // kPa -> Pa
      s.phi = attr(e, "phi", 0);          // deg (converted when used)
      s.K = std::max(1e-4, attr(e, "K", 0.02));
      s.dkc = attr(e, "dkc", 0);
      s.dkphi = attr(e, "dkphi", 0);
      s.dc = attr(e, "dc", 0);
      s.dphi = attr(e, "dphi", 0);
      s.visc = attr(e, "visc", 1.0);
      ++this->nSoils;
    }
    auto emitterCfg = [&](const char *tag, EmitterCfg &c) {
      if (!_sdf->HasElement(tag))
        return;
      auto e = _sdf->FindElement(tag);
      c.sprite = this->Resolve(sattr(e, "sprite"), true);
      c.colors = this->Resolve(sattr(e, "colors"), true);
      c.perM = attr(e, "per_m", 50);
      c.lifetime = attr(e, "lifetime", 2);
      c.size = attr(e, "size", 0.1);
      c.scaleRate = attr(e, "scale_rate", 0.2);
      c.kick = attr(e, "kick", 0.3);
      c.lift = attr(e, "lift", 0.2);
      c.scatter = attr(e, "lidar_scatter", 0.3);
      c.enabled = !c.sprite.empty() && std::ifstream(c.sprite).good();
      if (!c.enabled)
        gzwarn << "[TerrainZones] <" << tag << "> sprite not found; emitter disabled\n";
    };
    emitterCfg("dust", this->dustCfg);
    emitterCfg("splash", this->splashCfg);
    emitterCfg("ambient_dust", this->ambCfg);
    if (_sdf->HasElement("ambient_dust"))
    {
      auto e = _sdf->FindElement("ambient_dust");
      this->ambU10t = attr(e, "u10_threshold", 3.6);
      this->z0 = attr(e, "z0", 0.03);
      this->ambRateMax = attr(e, "rate_max", 30);
      this->ambBox = attr(e, "box", 14);
      this->ambUpwind = attr(e, "upwind", 7);
      this->gustWindow = attr(e, "gust_window", 3.0);
    }
    if (_sdf->HasElement("veg"))
    {
      auto e = _sdf->FindElement("veg");
      this->vegFBend = attr(e, "f_bend", 6.0);
      this->vegCVisc = attr(e, "c_visc", 10.0);
      this->vegChassisShare = attr(e, "chassis_share", 0.4);
    }

    const size_t n = static_cast<size_t>(this->width) * this->height;
    bool ok = n > 0 && this->Load(get("class_map", std::string()), this->classes, n) &&
              this->Load(get("ground_z", std::string()), this->groundZ, n);
    if (!ok)
    {
      gzerr << "[TerrainZones] could not load the zone rasters; plugin disabled\n";
      this->enabled = false;
      return;
    }
    // optional u8 rasters on the same grid; a missing file only switches its feature off
    auto optional = [&](const char *tag, std::vector<uint8_t> &out) {
      const std::string uri = get(tag, std::string());
      if (uri.empty())
        return;
      const std::string path = this->Resolve(uri, true);
      if (path.empty() || !this->Load(path, out, n))
      {
        gzwarn << "[TerrainZones] optional <" << tag << "> " << uri
               << " not found or wrong size; that effect is off\n";
        out.clear();
      }
      else
        gzmsg << "[TerrainZones] loaded " << tag << " " << path << "\n";
    };
    optional("moisture_map", this->moisture);
    optional("dust_map", this->dust);
    optional("splash_map", this->splash);
    optional("water_map", this->waterMm);
    optional("veg_map", this->veg);
    // river: water depth over the bed (cm) and current (int8, 2 cm/s units, east / north)
    optional("river_depth_map", this->riverDepth);
    optional("river_u_map", this->riverU);
    optional("river_v_map", this->riverV);
    if (this->riverU.size() != this->riverV.size())
      this->riverU.clear(), this->riverV.clear();
    this->vegStatus = this->veg.empty() ? (_sdf->HasElement("veg_map") ? "missing" : "off") : "on";

    this->pub = this->node.Advertise<gz::msgs::StringMsg>(this->topic);
    if (!this->wheelsTopic.empty())
      this->pubWheels = this->node.Advertise<gz::msgs::StringMsg>(this->wheelsTopic);
    if (!this->effectsTopic.empty())
      this->pubEffects = this->node.Advertise<gz::msgs::StringMsg>(this->effectsTopic);
    gzmsg << "[TerrainZones] " << this->surfaces.size() << " surfaces, " << this->nSoils
          << " soil rows, raster " << this->width << "x" << this->height << " @ " << this->res
          << " m, model '" << this->modelName << "'\n";
  }

  void PreUpdate(const gz::sim::UpdateInfo &_info, gz::sim::EntityComponentManager &_ecm) override
  {
    if (!this->enabled || _info.paused)
      return;
    const double dt = std::chrono::duration<double>(_info.dt).count();
    this->UpdateWind(_ecm, dt);
    if (this->wheels.empty())
    {
      // the robot is spawned after the world: look for it about twice a second of sim time
      if (this->searchTimer-- > 0)
        return;
      this->searchTimer = 250;
      this->FindWheels(_ecm);
      if (this->wheels.empty())
        return;
    }

    // pass 1: which wheels are on the ground
    int nGrounded = 0;
    for (auto &wh : this->wheels)
    {
      gz::sim::Link link(wh.entity);
      auto pose = link.WorldPose(_ecm);
      auto vel = link.WorldLinearVelocity(_ecm);
      wh.lastForce = 0.0;
      this->hit[&wh - &this->wheels[0]] = {false, -1, 0, {}, {}, {}};
      if (!pose || !vel)
        continue;
      const double x = pose->Pos().X(), y = pose->Pos().Y(), z = pose->Pos().Z();
      const long idx = this->Index(x, y);
      int cls = -1;
      if (idx >= 0)
      {
        cls = this->classes[idx];
        const double gap = (z - this->wheelRadius) - this->groundZ[idx];
        if (gap < this->band)
        {
          auto &h = this->hit[&wh - &this->wheels[0]];
          h = {true, cls, idx, *pose, *vel, link.WorldAngularVelocity(_ecm).value_or(Vector3d::Zero)};
          ++nGrounded;
        }
        else
          cls = -1;  // airborne
      }
      wh.lastClass = cls;
    }

    const double nLoad = nGrounded ? this->mass * kG / nGrounded : 0.0;
    const double b = this->wheelWidth, D = 2 * this->wheelRadius, R = this->wheelRadius;
    for (size_t k = 0; k < this->wheels.size(); ++k)
    {
      Wheel &wh = this->wheels[k];
      const Hit &h = this->hit[k];
      if (!h.grounded)
        continue;
      const long idx = h.idx;
      // per-cell properties
      wh.moist = this->moisture.empty() ? -1.0 : this->moisture[idx] * 0.25;
      wh.dustPot = this->dust.empty() ? 0.0 : this->dust[idx] / 255.0;
      wh.splashPot = this->splash.empty() ? 0.0 : this->splash[idx] / 255.0;
      wh.water = this->WaterDepth(idx);
      wh.veg = this->veg.empty() ? 0.0 : this->veg[idx] / 255.0;
      int effCls = h.cls;
      if (wh.water > 0.005 && this->waterClass >= 0)
      {
        effCls = this->waterClass;   // standing water: riverbed-like soil and drag
        wh.splashPot = 1.0;
        wh.dustPot = 0.0;
      }

      Vector3d f = Vector3d::Zero;    // applied at the wheel centre
      Vector3d fp = Vector3d::Zero;   // soil forces at the contact patch (no spurious pitch moment)
      const Vector3d vh(h.vel.X(), h.vel.Y(), 0.0);
      const double sp = vh.Length();
      const Vector3d vdir = vh / std::max(sp, 0.05);

      // wheel geometry: axle = wheel Y axis, forward = axle x up
      const Vector3d axle = h.pose.Rot().RotateVector(Vector3d::UnitY);
      Vector3d fwd = axle.Cross(Vector3d::UnitZ);
      if (fwd.Length() < 1e-6)
        fwd = Vector3d::UnitX;
      fwd.Normalize();
      const double wR = R * h.omega.Dot(axle);
      const double vLong = h.vel.Dot(fwd);
      const double slipV = wR - vLong;
      double s = slipV / std::max({std::abs(wR), std::abs(vLong), 0.05});
      s = std::clamp(s, -1.0, 1.0);

      // contact wrench on the wheel (last step): normal load and longitudinal traction
      Vector3d fc = Vector3d::Zero;
      bool haveContact = false;
      for (int c = 0; c < wh.nColl; ++c)
      {
        auto *cd = _ecm.Component<gz::sim::components::ContactSensorData>(wh.colls[c]);
        if (!cd)
          continue;
        for (const auto &ct : cd->Data().contact())
          for (int q = 0; q < ct.wrench_size(); ++q)
          {
            // ground-like contacts only (a tyre pressed against a rock face is not soil thrust)
            if (q < ct.normal_size() && std::abs(ct.normal(q).z()) < 0.7)
              continue;
            const auto &fw = ct.wrench(q).body_1_wrench().force();
            fc += Vector3d(fw.x(), fw.y(), fw.z());
            haveContact = true;
          }
      }
      if (haveContact && fc.Z() < 0)
        fc = -fc;   // engines differ in which body the force refers to; ground pushes up
      double W = nLoad;
      if (haveContact && fc.Z() > 1e-3)
        W = std::min(fc.Z(), 4.0 * nLoad);
      // light low-pass (20 ms) against contact-solver noise
      wh.wFilt = wh.wFilt <= 0 ? W : wh.wFilt + std::min(1.0, dt / 0.02) * (W - wh.wFilt);
      W = wh.wFilt;

      auto it = this->surfaces.find(effCls);
      const Surface *surf = it == this->surfaces.end() ? nullptr : &it->second;
      double Rc = 0.0, z = 0.0, Hs = 0.0, cut = 0.0;
      const Soil &soilRow = this->soils[std::clamp(effCls, 0, 255)];
      if (soilRow.valid && W > 0)
      {
        if (idx != wh.lastIdx || effCls != wh.lastSoilClass)
        {
          wh.lastIdx = idx;
          wh.lastSoilClass = effCls;
          wh.soil = this->Effective(soilRow, wh.moist);
        }
        const SoilEff &se = wh.soil;
        // Bekker: W = b sqrt(D) (3-n)/3 k z^((2n+1)/2)  ->  z = (W / zCoef)^(2/(2n+1))
        z = std::min(std::pow(W / se.zCoef, se.zExp), 0.8 * R);
        Rc = b * se.k * std::pow(z, se.n + 1.0) / (se.n + 1.0);
        const double L = std::sqrt(D * z);
        const double Hmax = b * L * se.c + W * se.tanPhi;
        const bool moving = std::max(std::abs(wR), std::abs(vLong)) > 0.05;
        if (moving)
        {
          const double x = std::abs(s) * L / se.K;
          Hs = Hmax * (x < 1e-4 ? 0.5 * x : 1.0 - (1.0 - std::exp(-x)) / x);
        }
        else
          Hs = Hmax;   // parked: full Mohr-Coulomb strength holds the wheel
        fp += -Rc * vdir;
        if (this->tractionLimit && haveContact)
        {
          const double Fl = fc.Dot(fwd);
          if (std::abs(Fl) > Hs)
          {
            cut = std::clamp(Fl - std::copysign(Hs, Fl), -1.5 * W, 1.5 * W);
            fp += -cut * fwd;
          }
        }
      }
      else if (surf)
      {
        Rc = surf->crr * nLoad;
        f += -Rc * vdir;   // legacy path: unchanged
      }
      if (surf)
        f += -surf->cVisc * (soilRow.valid ? soilRow.visc : 1.0) * vh;
      wh.lastForce = std::hypot(f.X() + fp.X() + cut * fwd.X(), f.Y() + fp.Y() + cut * fwd.Y());   // soil resistance
      if (surf)
        f.Z(f.Z() - surf->cVert * h.vel.Z());

      // vegetation push-through drag (wheel share)
      double vegF = 0.0;
      if (wh.veg > 0)
      {
        const double share = (1.0 - this->vegChassisShare) / std::max<size_t>(1, this->wheels.size());
        const Vector3d fv = -wh.veg * share * (this->vegFBend * vdir + this->vegCVisc * vh);
        f += fv;
        vegF = fv.Length();
      }
      // buoyancy of the submerged wheel segment
      double buoy = 0.0;
      if (wh.water > 0.005)
      {
        const double zw = this->groundZ[idx] + wh.water;
        const double hs = std::clamp(zw - (h.pose.Pos().Z() - R), 0.0, 2 * R);
        const double a = R * R * std::acos((R - hs) / R) - (R - hs) * std::sqrt(std::max(0.0, 2 * R * hs - hs * hs));
        buoy = kRhoWater * kG * a * b;
        f.Z(f.Z() + buoy);
        // drag of the water on the submerged part of the wheel, relative to the moving water:
        // a wheel standing in the river is pushed downstream by the current
        const Vector3d vrel = vh - this->WaterVel(idx);
        const double vr = vrel.Length();
        if (vr > 1e-4)
        {
          const Vector3d u = vrel / vr;
          const Vector3d axl = h.pose.Rot().RotateVector(Vector3d::UnitY);
          const double area = hs * (b * std::sqrt(std::max(0.0, 1.0 - std::pow(u.Dot(axl), 2))) + D * std::abs(u.Dot(axl)));
          const Vector3d fw = -0.5 * kRhoWater * 1.0 * area * vr * vrel;   // Cd 1.0 (short cylinder)
          f += fw;
          wh.aCur += fw.Length();
        }
      }
      gz::sim::Link wl(wh.entity);
      wl.AddWorldForce(_ecm, f);
      if (fp != Vector3d::Zero)   // position is in the (spinning) wheel frame: the lowest point
        wl.AddWorldForce(_ecm, fp, h.pose.Rot().RotateVectorReverse(Vector3d(0, 0, -(R - z))));

      wh.aR += Rc;
      wh.aZ += z;
      wh.aS += s;
      wh.aH += Hs;
      wh.aW += W;
      wh.aCut += std::abs(cut);
      wh.aVeg += vegF;
      wh.aBuoy += buoy;
      wh.aV += h.vel;
      wh.aSlipV += slipV;
      ++wh.nGround;
    }
    for (auto &wh : this->wheels)
      ++wh.nAcc;

    this->ChassisForces(_ecm);

    // publish ~10 Hz of sim time
    if (_info.simTime - this->lastPub >= std::chrono::milliseconds(100))
    {
      this->lastPub = _info.simTime;
      this->UpdateEmitters(_ecm);
      this->Publish();
    }
  }

private:
  struct Hit
  {
    bool grounded{false};
    int cls{-1};
    long idx{0};
    gz::math::Pose3d pose;
    Vector3d vel, omega;
  };

  long Index(double x, double y) const
  {
    const int j = static_cast<int>(std::lround((x - this->ox) / this->res));
    const int i = static_cast<int>(std::lround((this->oy - y) / this->res));
    if (i < 0 || j < 0 || i >= this->height || j >= this->width)
      return -1;
    return static_cast<long>(i) * this->width + j;
  }

  SoilEff Effective(const Soil &s, double moist) const
  {
    SoilEff e;
    const double dw = moist < 0 ? 0.0 : std::max(0.0, moist - s.w);
    const double kc = s.kc * std::exp(-s.dkc * dw);
    const double kphi = s.kphi * std::exp(-s.dkphi * dw);
    e.valid = true;
    e.n = s.n;
    e.k = kc / this->wheelWidth + kphi;
    e.c = s.c * std::exp(-s.dc * dw);
    e.tanPhi = std::tan(std::max(3.0, s.phi - s.dphi * dw) * M_PI / 180.0);
    e.K = s.K;
    e.zCoef = this->wheelWidth * std::sqrt(2 * this->wheelRadius) * (3.0 - s.n) / 3.0 * e.k;
    e.zExp = 2.0 / (2.0 * s.n + 1.0);
    return e;
  }

  void UpdateWind(gz::sim::EntityComponentManager &_ecm, double dt)
  {
    if (this->windEntity == gz::sim::kNullEntity)
    {
      if (this->windSearch-- > 0)
        return;
      this->windSearch = 500;
      this->windEntity = _ecm.EntityByComponents(gz::sim::components::Wind());
      if (this->windEntity == gz::sim::kNullEntity)
        return;
    }
    auto *v = _ecm.Component<gz::sim::components::WorldLinearVelocity>(this->windEntity);
    if (!v)
      return;
    // WMO gust = running 3 s mean of the wind
    const double a = std::min(1.0, dt / std::max(0.1, this->gustWindow));
    if (!this->windInit)
    {
      this->wind3s = v->Data();
      this->windInit = true;
    }
    this->wind3s += a * (v->Data() - this->wind3s);
  }

  // wind at height zh above the ground from the 10 m wind (log profile, roughness z0)
  Vector3d WindAt(double zh) const
  {
    const double f = std::log(std::max(zh, this->z0 * 1.5) / this->z0) / std::log(10.0 / this->z0);
    return Vector3d(this->wind3s.X() * f, this->wind3s.Y() * f, 0.0);
  }

  void ChassisForces(gz::sim::EntityComponentManager &_ecm)
  {
    this->chVeg = this->chWater = this->chBuoy = 0.0;
    if (this->chassis == gz::sim::kNullEntity)
      return;
    gz::sim::Link link(this->chassis);
    auto pose = link.WorldPose(_ecm);
    auto vel = link.WorldLinearVelocity(_ecm);
    if (!pose || !vel)
      return;
    const long idx = this->Index(pose->Pos().X(), pose->Pos().Y());
    if (idx < 0)
      return;
    this->chassisPos = pose->Pos();
    Vector3d f = Vector3d::Zero;
    const Vector3d vh(vel->X(), vel->Y(), 0.0);
    const double sp = vh.Length();
    if (!this->veg.empty() && this->veg[idx] > 0)
    {
      const double d = this->veg[idx] / 255.0;
      const Vector3d fv = -d * this->vegChassisShare * (this->vegFBend * vh / std::max(sp, 0.05) + this->vegCVisc * vh);
      f += fv;
      this->chVeg = fv.Length();
    }
    const double wd = this->WaterDepth(idx);
    if (wd > 0.005)
    {
      const double zw = this->groundZ[idx] + wd;
      const double zb = pose->Pos().Z() - this->chassisSize.Z() / 2;
      const double hw = std::clamp(zw - zb, 0.0, this->chassisSize.Z());
      if (hw > 0)
      {
        this->chBuoy = kRhoWater * kG * this->chassisSize.X() * this->chassisSize.Y() * hw;
        const Vector3d bx = pose->Rot().RotateVector(Vector3d::UnitX);
        const Vector3d by = pose->Rot().RotateVector(Vector3d::UnitY);
        const Vector3d vrel = vh - this->WaterVel(idx);   // relative to the current
        const double vr = vrel.Length();
        const Vector3d u = vrel / std::max(vr, 1e-6);
        const double width = std::abs(u.Dot(bx)) * this->chassisSize.Y() + std::abs(u.Dot(by)) * this->chassisSize.X();
        const Vector3d fd = -0.5 * kRhoWater * 1.05 * width * hw * vr * vrel;   // Cd 1.05 (box)
        this->chWater = fd.Length();
        f += fd;
        f.Z(f.Z() + this->chBuoy);
      }
    }
    if (f != Vector3d::Zero)
      link.AddWorldForce(_ecm, f);
  }

  // ---------------------------------------------------------------- particle emitters
  gz::sim::Entity MakeEmitter(gz::sim::EntityComponentManager &_ecm, gz::sim::Entity parent,
                              const std::string &name, const EmitterCfg &c, const Vector3d &box)
  {
    gz::msgs::ParticleEmitter m;
    m.set_name(name);
    m.set_type(gz::msgs::ParticleEmitter::BOX);
    gz::msgs::Set(m.mutable_size(), box);
    m.mutable_rate()->set_data(0.0f);
    m.mutable_duration()->set_data(0.0f);
    m.mutable_emitting()->set_data(true);
    gz::msgs::Set(m.mutable_particle_size(), Vector3d(c.size, c.size, c.size));
    m.mutable_lifetime()->set_data(static_cast<float>(c.lifetime));
    auto *mat = m.mutable_material();
    gz::msgs::Set(mat->mutable_diffuse(), gz::math::Color(1, 1, 1, 1));
    gz::msgs::Set(mat->mutable_specular(), gz::math::Color(0, 0, 0, 1));
    mat->mutable_pbr()->set_type(gz::msgs::Material::PBR::METAL);
    mat->mutable_pbr()->set_albedo_map(c.sprite);
    m.mutable_min_velocity()->set_data(0.1f);
    m.mutable_max_velocity()->set_data(0.2f);
    if (!c.colors.empty())
      m.mutable_color_range_image()->set_data(c.colors);
    m.mutable_scale_rate()->set_data(static_cast<float>(c.scaleRate));
    m.mutable_particle_scatter_ratio()->set_data(static_cast<float>(c.scatter));
    gz::msgs::Set(m.mutable_pose(), gz::math::Pose3d::Zero);
    auto e = _ecm.CreateEntity();
    _ecm.CreateComponent(e, gz::sim::components::ParticleEmitter(m));
    _ecm.CreateComponent(e, gz::sim::components::Pose(gz::math::Pose3d::Zero));
    _ecm.CreateComponent(e, gz::sim::components::Name(name));
    _ecm.CreateComponent(e, gz::sim::components::ParentEntity(parent));
    gzmsg << "[TerrainZones] particle emitter '" << name << "' created\n";
    return e;
  }

  void Command(gz::sim::EntityComponentManager &_ecm, gz::sim::Entity e, double rate,
               const gz::math::Pose3d &pose, double vmin, double vmax, double scatter)
  {
    gz::msgs::ParticleEmitter m;
    m.mutable_rate()->set_data(static_cast<float>(rate));
    m.mutable_emitting()->set_data(rate > 0);
    gz::msgs::Set(m.mutable_pose(), pose);
    m.mutable_min_velocity()->set_data(static_cast<float>(vmin));
    m.mutable_max_velocity()->set_data(static_cast<float>(vmax));
    m.mutable_particle_scatter_ratio()->set_data(static_cast<float>(scatter));
    // RenderUtil (Sensors system / GUI) applies and then removes this component
    auto *cmd = _ecm.Component<gz::sim::components::ParticleEmitterCmd>(e);
    if (!cmd)
      _ecm.CreateComponent(e, gz::sim::components::ParticleEmitterCmd(m));
    else
    {
      cmd->Data() = m;
      _ecm.SetChanged(e, gz::sim::components::ParticleEmitterCmd::typeId,
                      gz::sim::ComponentState::OneTimeChange);
    }
  }

  // pose (in the parent link frame) of an emitter at `local` that sprays along world dir `d`
  static gz::math::Pose3d Aim(const gz::math::Pose3d &parent, const Vector3d &local, const Vector3d &d)
  {
    gz::math::Quaterniond q;
    q.SetFrom2Axes(Vector3d::UnitX, d.Length() > 1e-6 ? d.Normalized() : Vector3d::UnitZ);
    return gz::math::Pose3d(local, parent.Rot().Inverse() * q);
  }

  void UpdateEmitters(gz::sim::EntityComponentManager &_ecm)
  {
    const double R = this->wheelRadius;
    double scatter = 0.0;
    struct Cmd { gz::sim::Entity e; double rate; gz::math::Pose3d pose; double vmin, vmax; };
    std::array<Cmd, 17> cmds;
    int nc = 0;
    const Vector3d windLow = this->WindAt(0.3);
    for (auto &wh : this->wheels)
    {
      const int ng = wh.nGround;
      Vector3d v = ng ? wh.aV / ng : Vector3d::Zero;
      const double slipV = ng ? wh.aSlipV / ng : 0.0;
      const double groundFrac = wh.nAcc ? static_cast<double>(ng) / wh.nAcc : 0.0;
      const Vector3d vh(v.X(), v.Y(), 0);
      const double travel = vh.Length() + 0.5 * std::abs(slipV);   // slipping tyres throw more
      if (wh.steer == gz::sim::kNullEntity)
        continue;
      auto sp = gz::sim::Link(wh.steer).WorldPose(_ecm);
      if (!sp)
        continue;
      const Vector3d fwd = sp->Rot().RotateVector(Vector3d::UnitX);
      const Vector3d fh = Vector3d(fwd.X(), fwd.Y(), 0).Normalized();
      const double dir = (vh.Dot(fh) + slipV) >= 0 ? 1.0 : -1.0;   // which side of the tyre leaves the ground
      const Vector3d local(-dir * 0.55 * R, 0, -R + 0.02);
      // dust: thrown back relative to the ground, lifted, then carried by the near-ground wind
      if (this->dustCfg.enabled)
      {
        const auto &c = this->dustCfg;
        wh.dustRate = std::min(250.0, c.perM * wh.dustPot * travel * groundFrac);
        if (wh.dustRate > 0.5 && wh.dustEm == gz::sim::kNullEntity)
          wh.dustEm = this->MakeEmitter(_ecm, wh.steer, wh.name + "_dust", c, Vector3d(0.04, 0.10, 0.05));
        if (wh.dustEm != gz::sim::kNullEntity)
        {
          const Vector3d d = -c.kick * (vh + 0.5 * slipV * fh) + Vector3d(0, 0, c.lift) + windLow;
          const double s = std::max(0.05, d.Length());
          cmds[nc++] = {wh.dustEm, wh.dustRate, Aim(*sp, local, d), 0.45 * s, 1.1 * s};
          const double ref = c.perM * 0.6;   // full-potential ground at 0.6 m/s
          scatter = std::max(scatter, c.scatter * std::min(1.0, wh.dustRate / ref));
        }
      }
      if (this->splashCfg.enabled)
      {
        const auto &c = this->splashCfg;
        wh.splashRate = std::min(250.0, c.perM * wh.splashPot * travel * groundFrac);
        if (wh.splashRate > 0.5 && wh.splashEm == gz::sim::kNullEntity)
          wh.splashEm = this->MakeEmitter(_ecm, wh.steer, wh.name + "_splash", c, Vector3d(0.02, 0.05, 0.03));
        if (wh.splashEm != gz::sim::kNullEntity)
        {
          const double spd = std::max(0.15, vh.Length() + std::abs(slipV));
          const Vector3d d = -c.kick * spd * dir * fh + Vector3d(0, 0, c.lift * spd);
          const double s = d.Length();
          cmds[nc++] = {wh.splashEm, wh.splashRate, Aim(*sp, local, d), 0.6 * s, 1.2 * s};
          scatter = std::max(scatter, this->dustCfg.scatter * std::min(1.0, wh.splashRate / (c.perM * 0.6)));
        }
      }
    }
    // wind-blown dust upwind of the robot, only on gusts over dry, erodible ground
    this->ambRate = 0.0;
    const double U = Vector3d(this->wind3s.X(), this->wind3s.Y(), 0).Length();
    if (this->ambCfg.enabled && this->chassis != gz::sim::kNullEntity && U > 0.1)
    {
      const Vector3d wd = Vector3d(this->wind3s.X(), this->wind3s.Y(), 0) / U;
      const Vector3d cpos = this->chassisPos - this->ambUpwind * wd;
      const long idx = this->Index(cpos.X(), cpos.Y());
      const double avail = (idx >= 0 && !this->dust.empty()) ? std::min(1.0, this->dust[idx] / 255.0 / 0.3) : 0.0;
      const double k = 0.4 / std::log(10.0 / this->z0);
      const double us = U * k, ust = this->ambU10t * k;
      if (us > ust && avail > 0)
      {
        // White (1979) saltation flux ~ u*^3 (1 + u*t/u*) (1 - u*t^2/u*^2), normalised at u* = 2 u*t
        const double q = us * us * us * (1 + ust / us) * (1 - ust * ust / (us * us));
        this->ambRate = std::min(this->ambRateMax, this->ambRateMax * avail * q / (9.0 * ust * ust * ust));
      }
      if (this->ambRate > 0.2 && this->ambEm == gz::sim::kNullEntity)
        this->ambEm = this->MakeEmitter(_ecm, this->world, "wind_dust", this->ambCfg,
                                        Vector3d(1.0, this->ambBox, 0.5));
      if (this->ambEm != gz::sim::kNullEntity && idx >= 0)
      {
        const Vector3d d = this->WindAt(1.0) + Vector3d(0, 0, 0.08 * U);
        gz::math::Pose3d world(Vector3d(cpos.X(), cpos.Y(), this->groundZ[idx] + 0.4), gz::math::Quaterniond::Identity);
        const double s = d.Length();
        cmds[nc++] = {this->ambEm, this->ambRate, Aim(world, world.Pos(), d), 0.7 * s, 1.2 * s};
        if (this->ambRate > 0)
          scatter = std::max(scatter, this->ambCfg.scatter);
      }
    }
    // gz-rendering applies the scatter ratio of the first particle system a lidar sees to all
    // particles in view, so every emitter carries the same, strongest current value
    this->scatterNow = scatter;
    for (int i = 0; i < nc; ++i)
      this->Command(_ecm, cmds[i].e, cmds[i].rate, cmds[i].pose, cmds[i].vmin, cmds[i].vmax, scatter);
  }

  void Publish()
  {
    std::ostringstream os, ow;   // os: legacy /terrain/surface format, default float formatting
    ow.setf(std::ios::fixed);
    for (size_t k = 0; k < this->wheels.size(); ++k)
    {
      Wheel &wh = this->wheels[k];
      const int c = wh.lastClass;
      auto it = this->surfaces.find(c);
      const std::string sname = (c < 0 ? "air" : (it == this->surfaces.end() ? "unknown" : it->second.name));
      os << (k ? ";" : "") << wh.name << "=" << sname << ":" << std::lround(wh.lastForce * 10) / 10.0;
      const double n = std::max(1, wh.nGround);
      ow.precision(1);
      ow << (k ? ";" : "") << wh.name << "=" << sname << ":R=" << wh.aR / n;
      ow.precision(4);
      ow << ":z=" << wh.aZ / n;
      ow.precision(2);
      ow << ":s=" << wh.aS / n;
      ow.precision(1);
      ow << ":H=" << wh.aH / n << ":W=" << wh.aW / n << ":cut=" << wh.aCut / n
         << ":w=" << std::max(0.0, wh.moist) << ":dust=" << wh.dustRate << ":splash=" << wh.splashRate;
      ow.precision(3);
      ow << ":water=" << wh.water;
      ow.precision(1);
      ow << ":veg=" << wh.aVeg / n << ":buoy=" << wh.aBuoy / n << ":water_drag=" << wh.aCur / n;
      wh.aR = wh.aZ = wh.aS = wh.aH = wh.aW = wh.aCut = wh.aVeg = wh.aBuoy = wh.aCur = wh.aSlipV = 0;
      wh.aV = Vector3d::Zero;
      wh.nAcc = wh.nGround = 0;
    }
    gz::msgs::StringMsg msg;
    msg.set_data(os.str());
    this->pub.Publish(msg);
    if (!this->wheelsTopic.empty())
    {
      msg.set_data(ow.str());
      this->pubWheels.Publish(msg);
    }
    if (!this->effectsTopic.empty())
    {
      std::ostringstream oe;
      oe.setf(std::ios::fixed);
      const double U = std::hypot(this->wind3s.X(), this->wind3s.Y());
      double from = std::atan2(-this->wind3s.X(), -this->wind3s.Y()) * 180.0 / M_PI;
      if (from < 0)
        from += 360.0;
      oe.precision(2);
      oe << "wind_ms=" << U;
      oe.precision(0);
      oe << ";wind_from_deg=" << from;
      oe.precision(2);
      oe << ";wind_at_0.3m_ms=" << this->WindAt(0.3).Length() << ";u10_dust_threshold=" << this->ambU10t;
      oe.precision(1);
      oe << ";wind_dust_rate=" << this->ambRate << ";chassis_veg_N=" << this->chVeg
         << ";chassis_water_N=" << this->chWater << ";chassis_buoyancy_N=" << this->chBuoy;
      oe.precision(2);
      oe << ";lidar_scatter=" << this->scatterNow << ";veg_map=" << this->vegStatus;
      msg.set_data(oe.str());
      this->pubEffects.Publish(msg);
    }
  }

  bool Load(const std::string &uri, std::vector<uint8_t> &out, size_t n)
  {
    std::ifstream f(this->Resolve(uri), std::ios::binary);
    out.resize(n);
    return f && f.read(reinterpret_cast<char *>(out.data()), static_cast<std::streamsize>(n)).gcount() ==
                    static_cast<std::streamsize>(n);
  }

  bool Load(const std::string &uri, std::vector<float> &out, size_t n)
  {
    std::ifstream f(this->Resolve(uri), std::ios::binary);
    out.resize(n);
    const auto bytes = static_cast<std::streamsize>(n * sizeof(float));
    return f && f.read(reinterpret_cast<char *>(out.data()), bytes).gcount() == bytes;
  }

  // model://name/rest -> first match on GZ_SIM_RESOURCE_PATH; anything else is a file path.
  // _quiet: return "" instead of logging an error when the file does not exist.
  std::string Resolve(const std::string &uri, bool _quiet = false) const
  {
    const std::string pre = "model://";
    if (uri.rfind(pre, 0) != 0)
      return uri;
    const std::string rest = uri.substr(pre.size());
    const char *env = std::getenv("GZ_SIM_RESOURCE_PATH");
    std::stringstream ss(env ? env : "");
    std::string dir;
    while (std::getline(ss, dir, ':'))
    {
      if (dir.empty())
        continue;
      const std::string p = dir + "/" + rest;
      if (std::ifstream(p).good())
        return p;
    }
    if (_quiet)
      return std::string();
    gzerr << "[TerrainZones] cannot resolve " << uri << " on GZ_SIM_RESOURCE_PATH\n";
    return uri;
  }

  void FindWheels(gz::sim::EntityComponentManager &_ecm)
  {
    auto modelEnt = _ecm.EntityByComponents(gz::sim::components::Name(this->modelName),
                                            gz::sim::components::Model());
    if (modelEnt == gz::sim::kNullEntity)
      return;
    this->mass = 0.0;
    std::map<std::string, gz::sim::Entity> links;
    // every link below the model (nested models included) counts toward the weight
    _ecm.Each<gz::sim::components::Link, gz::sim::components::Name, gz::sim::components::Inertial>(
      [&](const gz::sim::Entity &e, const gz::sim::components::Link *, const gz::sim::components::Name *nm,
          const gz::sim::components::Inertial *in) -> bool {
        if (gz::sim::topLevelModel(e, _ecm) != modelEnt)
          return true;
        this->mass += in->Data().MassMatrix().Mass();
        const std::string &n = nm->Data();
        links[n] = e;
        if (n.size() >= this->suffix.size() &&
            n.compare(n.size() - this->suffix.size(), this->suffix.size(), this->suffix) == 0)
        {
          Wheel w;
          w.entity = e;
          w.name = n;
          gz::sim::Link(e).EnableVelocityChecks(_ecm, true);
          this->wheels.push_back(w);
        }
        return true;
      });
    if (this->wheels.size() > this->hit.size())
      this->wheels.resize(this->hit.size());
    for (auto &w : this->wheels)
    {
      // emitters hang on the steering link (it yaws with the wheel but does not spin)
      const std::string base = w.name.substr(0, w.name.size() - this->suffix.size());
      auto it = links.find(base + this->steerSuffix);
      w.steer = it != links.end() ? it->second : gz::sim::kNullEntity;
      // wheel collisions: read their contact wrench (create the data component if no sensor did)
      _ecm.Each<gz::sim::components::Collision, gz::sim::components::ParentEntity>(
        [&](const gz::sim::Entity &ce, const gz::sim::components::Collision *,
            const gz::sim::components::ParentEntity *p) -> bool {
          if (p->Data() == w.entity && w.nColl < static_cast<int>(w.colls.size()))
          {
            w.colls[w.nColl++] = ce;
            if (!_ecm.Component<gz::sim::components::ContactSensorData>(ce))
              _ecm.CreateComponent(ce, gz::sim::components::ContactSensorData());
          }
          return true;
        });
    }
    auto ch = links.find(this->chassisName);
    if (ch != links.end())
    {
      this->chassis = ch->second;
      gz::sim::Link(this->chassis).EnableVelocityChecks(_ecm, true);
    }
    if (!this->wheels.empty())
      gzmsg << "[TerrainZones] tracking " << this->wheels.size() << " wheels of '" << this->modelName
            << "', mass " << this->mass << " kg, chassis "
            << (this->chassis != gz::sim::kNullEntity ? this->chassisName : "none") << "\n";
  }

  bool enabled{true};
  gz::sim::Entity world{gz::sim::kNullEntity};
  std::string modelName, suffix, topic, wheelsTopic, effectsTopic, steerSuffix, chassisName, vegStatus;
  double wheelRadius{0.075}, band{0.04}, ox{0}, oy{0}, res{1.0}, mass{0.0}, wheelWidth{0.05};
  Vector3d chassisSize;
  bool tractionLimit{true};
  int waterClass{-1};
  int width{0}, height{0};
  int searchTimer{0};
  std::vector<uint8_t> classes, moisture, dust, splash, waterMm, veg, riverDepth, riverU, riverV;

  // water standing over the ground at a cell (m): puddles / pools or the river
  double WaterDepth(long idx) const
  {
    const double a = this->waterMm.empty() ? 0.0 : this->waterMm[idx] * 1e-3;
    const double r = this->riverDepth.empty() ? 0.0 : this->riverDepth[idx] * 0.01;
    return std::max(a, r);
  }
  // velocity of that water (m/s, world frame, horizontal)
  Vector3d WaterVel(long idx) const
  {
    if (this->riverU.empty())
      return Vector3d::Zero;
    return Vector3d(static_cast<int8_t>(this->riverU[idx]) * 0.02, static_cast<int8_t>(this->riverV[idx]) * 0.02, 0.0);   // 2 cm/s units
  }
  std::vector<float> groundZ;
  std::map<int, Surface> surfaces;
  std::array<Soil, 256> soils;
  int nSoils{0};
  std::vector<Wheel> wheels;
  std::array<Hit, 8> hit;
  gz::sim::Entity chassis{gz::sim::kNullEntity};
  Vector3d chassisPos;
  double chVeg{0}, chWater{0}, chBuoy{0};
  double vegFBend{6.0}, vegCVisc{10.0}, vegChassisShare{0.4};
  EmitterCfg dustCfg, splashCfg, ambCfg;
  gz::sim::Entity ambEm{gz::sim::kNullEntity};
  double ambU10t{3.6}, z0{0.03}, ambRateMax{30}, ambBox{14}, ambUpwind{7}, ambRate{0}, gustWindow{3.0};
  double scatterNow{0};
  gz::sim::Entity windEntity{gz::sim::kNullEntity};
  int windSearch{0};
  bool windInit{false};
  Vector3d wind3s;
  gz::transport::Node node;
  gz::transport::Node::Publisher pub, pubWheels, pubEffects;
  std::chrono::steady_clock::duration lastPub{0};
};
}  // namespace swerve_sim_env

GZ_ADD_PLUGIN(swerve_sim_env::TerrainZones, gz::sim::System, swerve_sim_env::TerrainZones::ISystemConfigure,
              swerve_sim_env::TerrainZones::ISystemPreUpdate)
