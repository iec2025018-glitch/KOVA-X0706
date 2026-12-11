"""Reliable side-force (EntityWrench) client for the Gazebo Sim ApplyLinkWrench system (gz-sim 10).

Why not `gz topic -p`: it starts a new gz-transport node per call, publishes once and exits. If discovery has not
paired it with the simulator's subscriber yet (slow under load, several sims sharing the CPU), the message is dropped
silently: the wind test then reported exactly 0 drift / 0.0 deg roll with no error anywhere.

Here one node lives for the whole test; it waits until BOTH topics have the simulator as a connected subscriber
(Publisher.has_connections()) and the world clock is flowing, so every publish is delivered.

ApplyLinkWrench semantics (gz-sim 10, /world/<w>/wrench...):
  /wrench             one-shot: applied during ONE physics step only (useless for a sustained wind)
  /wrench/persistent  appended to a list and applied every step until cleared; publishing it twice STACKS (2x force)
  /wrench/clear       gz.msgs.Entity: removes every persistent wrench of that entity; clears are processed at the next
                      PreUpdate, so a clear and a following persistent arriving in the same step could also remove
                      the new one. set() therefore clears, waits for sim time to advance, then sends one persistent.
The entity is given by scoped name + type LINK; base_link is merged into base_footprint by the URDF->SDF conversion,
so the body link is "masqiller::base_footprint" (the force acts at that merged link's centre of mass)."""
import atexit, time
from gz.transport import Node
from gz.msgs.clock_pb2 import Clock
from gz.msgs.entity_pb2 import Entity
from gz.msgs.entity_wrench_pb2 import EntityWrench


class LinkWrench:
    def __init__(self, world, link='masqiller::base_footprint', timeout=120.0):
        self.node = Node()
        base = f'/world/{world}/wrench'
        self.pub_set = self.node.advertise(base + '/persistent', EntityWrench)
        self.pub_clr = self.node.advertise(base + '/clear', Entity)
        self.ent = Entity(name=link, type=Entity.LINK)
        self.sim_t = None
        self.topics = []
        self.subscribe(Clock, f'/world/{world}/clock', self._clock)
        atexit.register(self.close)   # a live python subscription segfaults at interpreter teardown (rc 139)
        t0 = time.time()
        while not (self.pub_set.has_connections() and self.pub_clr.has_connections() and self.sim_t is not None):
            if time.time() - t0 > timeout:
                raise RuntimeError(f'ApplyLinkWrench not reachable on {base}/persistent|clear after {timeout:.0f} s '
                                   f'(set {self.pub_set.has_connections()}, clear {self.pub_clr.has_connections()}, '
                                   f'clock {self.sim_t is not None}): is the plugin in the world and GZ_PARTITION right?')
            time.sleep(0.05)
        self.connect_s = time.time() - t0
        time.sleep(0.5)   # let the zmq data connection settle after discovery (slow-joiner margin)
        self.force = (0.0, 0.0, 0.0)

    def subscribe(self, msg_type, topic, cb):
        """Extra gz subscriptions on this node (e.g. pose/info); close() / exit unsubscribes them all."""
        self.node.subscribe(msg_type, topic, cb)
        self.topics.append(topic)

    def close(self):
        while self.topics:
            self.node.unsubscribe(self.topics.pop())
        time.sleep(0.05)

    def _clock(self, m):
        self.sim_t = m.sim.sec + m.sim.nsec * 1e-9

    def _wait_sim(self, dt, timeout=60.0):
        t0, w0 = self.sim_t, time.time()
        while self.sim_t - t0 < dt:
            if time.time() - w0 > timeout:
                raise RuntimeError('world clock stopped while applying the wrench')
            time.sleep(0.005)

    def clear(self):
        self.pub_clr.publish(self.ent)
        self._wait_sim(0.02)          # >= 20 physics steps: the clear has surely been processed
        self.force = (0.0, 0.0, 0.0)

    def set(self, fx=0.0, fy=0.0, fz=0.0, offset=(0.0, 0.0, 0.0)):
        """Replace the persistent force on the link (world frame, N). set() with all zeros = clear().
        offset: point of application from the LINK ORIGIN, in the link frame (gz-sim 10 Link::AddWorldWrench).
        Note: base_footprint's origin is at ground level, so a side force with offset 0 acts at the tyre contact
        height and makes no roll moment (that was why the wind test read exactly 0 roll)."""
        self.clear()
        if fx or fy or fz:
            msg = EntityWrench()
            msg.entity.CopyFrom(self.ent)
            msg.wrench.force.x, msg.wrench.force.y, msg.wrench.force.z = float(fx), float(fy), float(fz)
            msg.wrench.force_offset.x, msg.wrench.force_offset.y, msg.wrench.force_offset.z = map(float, offset)
            if not (self.pub_set.has_connections() and self.pub_set.publish(msg)):
                raise RuntimeError('persistent wrench publish failed (no subscriber)')
            self._wait_sim(0.002)
            self.force = (fx, fy, fz)
