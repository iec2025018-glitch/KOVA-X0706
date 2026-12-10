// Port of RoboTerrain's actor_publisher/src/actor_pos_publisher.cc (Apache-2.0,
// Jack Vice) from Gazebo Fortress (gazebo 6) to Gazebo Sim 10 (Jetty).
//
// Publishes the world pose of an actor as gz.msgs.Pose on a gz-transport topic
// (default "/<actor name>/pose", e.g. /linear_actor/pose) at <rate_hz> (default
// 30 Hz, sim time), exactly like the upstream plugin.
//
// Difference to upstream: upstream read Actor::WorldPose(). In gz-sim a scripted
// <trajectory> is played back by the rendering side only, so the server-side
// pose component stays at the trajectory origin and upstream effectively
// published a constant pose. This port evaluates the SDF <script> itself
// (same timing rules as gz-sim's SceneManager: trajectories played back to back,
// each starting at its first waypoint time, <delay_start>, <loop>, <auto_start>)
// and interpolates linearly (position) / slerp (rotation) between waypoints.
// A manually set TrajectoryPose (FollowActor style) takes precedence.
//
// SDF (inside an <actor>, or inside <world> with <actor_name>):
//   <plugin filename="gz-sim-rt-actor-pose-publisher-system"
//           name="gz::sim::systems::ActorPosePublisher">
//     <actor_name>linear_actor</actor_name>   <!-- optional when inside <actor> -->
//     <topic>/linear_actor/pose</topic>       <!-- optional -->
//     <rate_hz>30</rate_hz>                   <!-- optional -->
//   </plugin>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include <gz/math/Pose3.hh>
#include <gz/math/Quaternion.hh>
#include <gz/msgs/pose.pb.h>
#include <gz/msgs/Utility.hh>
#include <gz/plugin/Register.hh>
#include <gz/sim/Actor.hh>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/EventManager.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/Actor.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/Pose.hh>
#include <gz/common/Console.hh>
#include <gz/transport/Node.hh>
#include <sdf/Actor.hh>
#include <sdf/Element.hh>

namespace gz {
namespace sim {
namespace systems {

class ActorPosePublisher final
  : public System,
    public ISystemConfigure,
    public ISystemPostUpdate
{
  struct Key { double t; math::Pose3d pose; };
  struct Segment { double start{0}; double duration{0}; std::vector<Key> keys; };

public:
  void Configure(const Entity &_entity,
                 const std::shared_ptr<const sdf::Element> &_sdf,
                 EntityComponentManager &_ecm,
                 EventManager &) override
  {
    if (_sdf && _sdf->HasElement("actor_name"))
      this->actorName = _sdf->Get<std::string>("actor_name");
    if (_sdf && _sdf->HasElement("topic"))
      this->topic = _sdf->Get<std::string>("topic");
    if (_sdf && _sdf->HasElement("rate_hz"))
      this->rateHz = _sdf->Get<double>("rate_hz");
    if (this->rateHz <= 0.0)
      this->rateHz = 30.0;

    // Attached to the actor itself (upstream usage). Otherwise (attached to the
    // world) the actor is resolved by <actor_name> in PostUpdate.
    if (_ecm.Component<components::Actor>(_entity))
      this->actorEntity = _entity;

    if (this->actorEntity != kNullEntity && this->actorName.empty())
    {
      auto name = _ecm.Component<components::Name>(this->actorEntity);
      if (name)
        this->actorName = name->Data();
    }
    if (this->actorEntity == kNullEntity && this->actorName.empty())
    {
      gzerr << "ActorPosePublisher: not attached to an <actor> and no "
            << "<actor_name> given; plugin disabled.\n";
      this->disabled = true;
      return;
    }
    if (this->topic.empty())
      this->topic = "/" + this->actorName + "/pose";

    this->pub = this->node.Advertise<msgs::Pose>(this->topic);
    if (!this->pub)
    {
      gzerr << "ActorPosePublisher: cannot advertise [" << this->topic << "]\n";
      this->disabled = true;
      return;
    }
    if (this->actorEntity != kNullEntity)
      this->LoadScript(_ecm);
    gzmsg << "ActorPosePublisher: actor [" << this->actorName << "] -> ["
          << this->topic << "] at " << this->rateHz << " Hz\n";
  }

  void PostUpdate(const UpdateInfo &_info,
                  const EntityComponentManager &_ecm) override
  {
    if (this->disabled || _info.paused)
      return;

    if (this->actorEntity == kNullEntity)
    {
      // World-level plugin: the actor may be created after Configure.
      Entity e = kNullEntity;
      _ecm.Each<components::Actor, components::Name>(
        [&](const Entity &_e, const components::Actor *,
            const components::Name *_name) -> bool
        {
          if (_name->Data() != this->actorName)
            return true;
          e = _e;
          return false;
        });
      if (e == kNullEntity)
        return;
      this->actorEntity = e;
      this->LoadScript(_ecm);
    }

    const double now = std::chrono::duration<double>(_info.simTime).count();
    if (this->nextEmit >= 0.0 && now + 1e-9 < this->nextEmit)
      return;
    // Keep the grid (no drift), but never fall behind more than one period.
    const double period = 1.0 / this->rateHz;
    this->nextEmit = (this->nextEmit < 0.0 || now - this->nextEmit > period)
                       ? now + period : this->nextEmit + period;

    const auto pose = this->CurrentPose(now, _ecm);
    if (!pose)
      return;

    msgs::Pose msg;
    msg.set_name(this->actorName);
    msg.mutable_header()->mutable_stamp()->CopyFrom(
      msgs::Convert(_info.simTime));
    auto frame = msg.mutable_header()->add_data();
    frame->set_key("frame_id");
    frame->add_value("world");
    msgs::Set(msg.mutable_position(), pose->Pos());
    msgs::Set(msg.mutable_orientation(), pose->Rot());
    this->pub.Publish(msg);
  }

private:
  void LoadScript(const EntityComponentManager &_ecm)
  {
    this->segments.clear();
    this->totalDuration = 0.0;
    auto comp = _ecm.Component<components::Actor>(this->actorEntity);
    if (!comp)
      return;
    const sdf::Actor &actor = comp->Data();
    this->loop = actor.ScriptLoop();
    this->delayStart = actor.ScriptDelayStart();
    this->autoStart = actor.ScriptAutoStart();

    double start = 0.0;
    for (uint64_t i = 0; i < actor.TrajectoryCount(); ++i)
    {
      const sdf::Trajectory *traj = actor.TrajectoryByIndex(i);
      if (!traj || traj->WaypointCount() == 0)
        continue;
      Segment seg;
      for (uint64_t j = 0; j < traj->WaypointCount(); ++j)
      {
        const sdf::Waypoint *wp = traj->WaypointByIndex(j);
        // gz-sim keys waypoints by millisecond time; equal times collapse to the
        // last one. Do the same so playback matches what is rendered.
        const double t = std::round(wp->Time() * 1000.0) / 1000.0;
        if (!seg.keys.empty() && std::abs(seg.keys.back().t - t) < 1e-9)
          seg.keys.back().pose = wp->Pose();
        else
          seg.keys.push_back({t, wp->Pose()});
      }
      std::stable_sort(seg.keys.begin(), seg.keys.end(),
                       [](const Key &a, const Key &b) { return a.t < b.t; });
      const double t0 = seg.keys.front().t;
      for (auto &k : seg.keys)
        k.t -= t0;
      seg.duration = seg.keys.back().t;
      seg.start = start;
      start += seg.duration;
      this->segments.push_back(std::move(seg));
    }
    this->totalDuration = start;
  }

  static math::Pose3d Interpolate(const Segment &_seg, double _t)
  {
    const auto &k = _seg.keys;
    if (k.size() == 1 || _t <= 0.0)
      return k.front().pose;
    if (_t >= k.back().t)
      return k.back().pose;
    auto it = std::upper_bound(k.begin(), k.end(), _t,
                               [](double v, const Key &key) { return v < key.t; });
    const Key &b = *it;
    const Key &a = *(it - 1);
    const double span = b.t - a.t;
    const double f = span > 0.0 ? (_t - a.t) / span : 1.0;
    const math::Vector3d p = a.pose.Pos() + (b.pose.Pos() - a.pose.Pos()) * f;
    const math::Quaterniond q =
      math::Quaterniond::Slerp(f, a.pose.Rot(), b.pose.Rot(), true);
    return math::Pose3d(p, q);
  }

  std::optional<math::Pose3d> CurrentPose(double _now,
                                          const EntityComponentManager &_ecm) const
  {
    Actor actor(this->actorEntity);
    if (!actor.Valid(_ecm))
      return std::nullopt;
    // Trajectory origin (the actor's own <pose>); actors are top level, so this
    // is a world pose.
    const math::Pose3d origin = actor.Pose(_ecm).value_or(math::Pose3d::Zero);

    if (auto manual = actor.TrajectoryPose(_ecm))
      return origin * (*manual);

    if (!this->segments.empty() && this->totalDuration > 0.0 && this->autoStart)
    {
      double t = _now - this->delayStart;
      if (t < 0.0)
        t = 0.0;
      if (this->loop)
        t = std::fmod(t, this->totalDuration);
      else
        t = std::min(t, this->totalDuration);
      const Segment *seg = &this->segments.back();
      for (const auto &s : this->segments)
      {
        if (t <= s.start + s.duration) { seg = &s; break; }
      }
      return origin * Interpolate(*seg, t - seg->start);
    }
    if (!this->segments.empty())
      return origin * this->segments.front().keys.front().pose;

    if (auto wp = actor.WorldPose(_ecm))
      return wp;
    return origin;
  }

  std::string actorName;
  std::string topic;
  double rateHz{30.0};
  bool disabled{false};

  Entity actorEntity{kNullEntity};


  std::vector<Segment> segments;
  double totalDuration{0.0};
  double delayStart{0.0};
  bool loop{true};
  bool autoStart{true};
  double nextEmit{-1.0};

  transport::Node node;
  transport::Node::Publisher pub;
};

}  // namespace systems
}  // namespace sim
}  // namespace gz

GZ_ADD_PLUGIN(gz::sim::systems::ActorPosePublisher,
              gz::sim::System,
              gz::sim::ISystemConfigure,
              gz::sim::ISystemPostUpdate)

GZ_ADD_PLUGIN_ALIAS(gz::sim::systems::ActorPosePublisher,
                    "ActorPosePublisher")

GZ_ADD_PLUGIN_ALIAS(gz::sim::systems::ActorPosePublisher,
                    "gz::sim::systems::ActorPosePublisher")
