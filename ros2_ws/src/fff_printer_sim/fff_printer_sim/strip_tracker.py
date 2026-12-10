"""Deposited-strip tracker: bead geometry from the printer, physics from physics.py.

Records the bead from /joint_states: nozzle tip = print_origin + (x, y, z) joints and
filament fed = e joint, both from the same step (Gazebo physics, or the player in lite),
so motion and extrusion can never drift apart. Each segment is mass-conserving:

    width w = filament volume fed over the segment / (segment length * layer height)

Each segment is laid at the hot end's melt exit temperature for the commanded flow, then
evolves in physics.Strip: fan/air convection, radiation, conduction to the bed or the
strand below (reheating it), crystallization and weld healing. Layer height, flow,
temperatures and fan come from /printer/nozzle_cmd. Material and hot-end parameters are
ROS parameters named as in physics.PLA / physics.HOTEND (illustrative PLA defaults).

Publishes /strip/markers (visualization_msgs/MarkerArray), coloured by parameter color_by
(changeable at run time: ros2 param set /strip_tracker color_by weld):
  temperature   : red -> yellow above Tg (soft), blue below Tg (glassy)
  weld          : red (no healing) -> green (fully healed bond to the strand below)
  crystallinity : red (amorphous) -> green (cryst_max)
"""
import math

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from geometry_msgs.msg import Point
from sensor_msgs.msg import JointState
from std_msgs.msg import ColorRGBA
from visualization_msgs.msg import Marker, MarkerArray

from fff_msgs.msg import NozzleState
from fff_printer_sim import physics

JOINTS = ('x_joint', 'y_joint', 'z_joint', 'e_joint')


class StripTracker(Node):

    def __init__(self):
        super().__init__('strip_tracker')
        p = lambda name, value: self.declare_parameter(name, value).value  # noqa: E731
        self.frame = p('frame', 'print_origin')
        self.min_segment = p('min_segment', 0.0005)              # m
        self.max_dry_gap = p('max_dry_gap', 0.002)               # m of travel that ends a bead
        self.min_display_width = p('min_display_width', 0.0008)  # m, thinner lines vanish
        self.default_layer_h = p('default_layer_height', 0.2)    # mm
        self.h_free = p('h_free', 10.0)               # W/(m^2 K), natural convection
        self.h_fan = p('h_fan', 80.0)                 # W/(m^2 K) added at 100 % fan
        self.t_amb = p('ambient_temperature', 25.0)   # degC
        self.t_default = p('default_nozzle_temperature', 210.0)
        p('color_by', 'temperature')                  # temperature | weld | crystallinity
        # Melt leaving the hot end was heated over seconds: the melt model sees the commanded
        # flow averaged over this time, so retract/unretract spikes do not reach it.
        # ponytail: fixed time constant; the true one is the melt-zone residence time V/Q.
        self.melt_tau = p('melt_time_constant', 2.0)  # s
        self.q_avg, self.t_state = 0.0, None          # averaged flow [mm3/s], last stamp [s]
        rate = p('publish_rate', 4.0)
        self.m = {k: p(k, v) for k, v in physics.PLA.items()}
        self.he = {k: p(k, v) for k, v in physics.HOTEND.items()}
        self.tg = self.m['glass_transition']

        self.strip = physics.Strip(self.m, self.he)
        self.points = []                    # cached marker points, 2 per segment
        self.rgba = []                      # cached marker colours, 2 per segment
        self.shown = np.zeros(0)            # value each cached colour was made from
        self.color_by = None
        self.t_hot = self.t_default
        self.state = None       # latest NozzleState (layer height, temperatures, fan)
        self.laying = False     # inside a bead
        self.last = None        # start of the segment being laid [m]
        self.prev_tip = None    # tip at the previous joint state [m]
        self.dry = 0.0          # distance moved without feeding since the last feed [m]
        self.e_max = None       # filament high-water mark [m]
        self.volume = 0.0       # filament volume out of the nozzle since self.last [m^3]
        self.deposited = 0.0    # total volume laid down [m^3]
        self.t_prev = None

        self.create_subscription(NozzleState, '/printer/nozzle_cmd', self.on_state, 10)
        self.create_subscription(JointState, '/joint_states', self.on_joints, 50)
        self.pub = self.create_publisher(MarkerArray, '/strip/markers', 10)
        self.create_timer(1.0 / rate, self.tick)

    def on_state(self, msg):
        self.state = msg
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if self.t_state is not None and t > self.t_state:
            a = 1.0 - math.exp(-(t - self.t_state) / self.melt_tau)
            self.q_avg += a * (max(msg.volumetric_flow_rate, 0.0) - self.q_avg)
        self.t_state = t

    def on_joints(self, msg):
        q = dict(zip(msg.name, msg.position))
        if any(j not in q for j in JOINTS):
            return
        tip = np.array([q['x_joint'], q['y_joint'], q['z_joint']])
        e = q['e_joint']
        if self.e_max is None:
            self.e_max, self.prev_tip = e, tip
        # Only filament beyond the high-water mark leaves the nozzle: an unretract just
        # refills what the retract pulled back.
        fed = max(0.0, e - self.e_max)
        self.e_max = max(self.e_max, e)
        prev, self.prev_tip = self.prev_tip, tip
        step = float(np.linalg.norm(tip - prev))
        if fed <= 1e-12 or self.state is None:
            # Not feeding. A retract or a real travel ends the bead; a short dry step is
            # kept (one tick's setpoints can reach Gazebo in different physics steps).
            self.dry += step
            if self.laying and (self.dry > self.max_dry_gap or e < self.e_max - 1e-9):
                self.lay(self.fed_tip)    # bead ends where the feed stopped, tail included
                self.laying = False
            return
        self.dry = 0.0
        if not self.laying:   # the player puts a sample on the feed edge: the bead starts there
            self.laying, self.last, self.volume = True, prev, 0.0
        self.fed_tip = tip
        fil_d = (self.state.filament_diameter or 1.75) * 1e-3
        self.volume += fed * math.pi * fil_d ** 2 / 4.0
        if np.linalg.norm(tip - self.last) >= self.min_segment:
            self.lay(tip)

    def lay(self, tip):
        """Deposit the volume fed since self.last as one bead segment self.last -> tip."""
        length = float(np.linalg.norm(tip - self.last))
        if length > 1e-9:
            nozzle = (self.state.nozzle_diameter or 0.4) * 1e-3
            layer_h = (self.state.layer_height or self.default_layer_h) * 1e-3
            w = min(max(self.volume / (length * layer_h), 0.5 * nozzle), 3.0 * nozzle)
            self.strip.add(self.last, tip, w, layer_h, self.melt_temperature())
            self.points += [Point(x=x, y=y, z=z) for x, y, z in (self.last, tip)]
        self.deposited += self.volume
        self.last, self.volume = tip, 0.0

    def melt_temperature(self):
        s = self.state
        self.t_hot = s.nozzle_temperature_target or self.t_default
        return physics.melt_exit_temperature(
            self.q_avg * 1e-9, self.t_hot, self.t_amb,
            (s.filament_diameter or 1.75) * 1e-3, self.m, self.he)

    def values(self, mode):
        """Colour field per segment and the change that is worth re-colouring for."""
        st = self.strip
        if mode == 'weld':
            return np.nan_to_num(st.weld(), nan=-1.0), 0.01
        if mode == 'crystallinity':
            return st.crystallinity() / self.m['cryst_max'], 0.01
        return st.T[:st.n].copy(), 0.5

    def colors(self, v, mode):
        if mode != 'temperature':   # 0 red -> 1 green; -1 (no strand below) grey
            v = np.clip(v, -1.0, 1.0)
            none = v < 0
            return np.stack([np.where(none, 0.5, 1.0 - v), np.where(none, 0.5, v),
                             np.where(none, 0.5, 0.15)], axis=1)
        temp = v
        # Above Tg: yellow (Tg) -> red (nozzle T). Below Tg: dark blue (ambient) -> light blue.
        hot = np.clip((temp - self.tg) / max(self.t_hot - self.tg, 1.0), 0.0, 1.0)
        cold = np.clip((temp - self.t_amb) / max(self.tg - self.t_amb, 1.0), 0.0, 1.0)
        soft = temp >= self.tg
        r = np.where(soft, 1.0, 0.15 + 0.45 * cold)
        g = np.where(soft, 1.0 - hot, 0.25 + 0.45 * cold)
        b = np.where(soft, 0.0, 0.6 + 0.4 * cold)
        return np.stack([r, g, b], axis=1)

    def tick(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        dt, self.t_prev = (now - self.t_prev if self.t_prev is not None else 0.0), now
        st, s = self.strip, self.state
        if st.n == 0 or now == 0.0 or s is None:
            return
        fan = s.fan_speed
        st.step(dt, self.t_amb, s.bed_temperature_target or self.t_amb,
                self.h_free + fan * self.h_fan)
        temp = st.T[:st.n]

        stamp = self.get_clock().now().to_msg()
        line = Marker(type=Marker.LINE_LIST, action=Marker.ADD, ns='strip', id=0)
        line.header.frame_id, line.header.stamp = self.frame, stamp
        line.pose.orientation.w = 1.0
        line.scale.x = max(float(np.mean(st.w[:st.n])), self.min_display_width)
        # Rebuild colours only from the oldest segment whose value moved since it was
        # coloured (settled segments keep theirs): cheap even for long prints.
        mode = self.get_parameter('color_by').value
        if mode != self.color_by:
            self.color_by, self.shown = mode, np.zeros(0)
        v, tol = self.values(mode)
        old = self.shown
        moved = np.nonzero(np.abs(v[:len(old)] - old) > tol)[0]
        i0 = int(moved[0]) if len(moved) else len(old)
        self.shown = np.concatenate([old[:i0], v[i0:]])
        self.rgba[2 * i0:] = [ColorRGBA(r=r, g=g, b=b, a=1.0)
                              for r, g, b in np.repeat(self.colors(v[i0:], mode), 2, axis=0)]
        line.points, line.colors = self.points, self.rgba

        text = Marker(type=Marker.TEXT_VIEW_FACING, action=Marker.ADD, ns='strip', id=1)
        text.header.frame_id, text.header.stamp = self.frame, stamp
        pts = st.mid[:st.n]                           # label beside the print, clear of the head
        lo, hi = pts.min(axis=0), pts.max(axis=0)
        text.pose.position.x, text.pose.position.y, text.pose.position.z = (
            hi[0] + 0.02, lo[1] - 0.01, hi[2] + 0.01)
        text.pose.orientation.w = 1.0
        text.scale.z = 0.006
        text.color = ColorRGBA(r=1.0, g=1.0, b=1.0, a=1.0)
        t_melt = self.melt_temperature()
        dp = physics.nozzle_pressure(self.q_avg * 1e-9, t_melt,
                                     (s.nozzle_diameter or 0.4) * 1e-3, self.m, self.he)
        below = st.below[:st.n]
        on = below >= 0
        frozen = on & (0.5 * (temp + temp[np.where(on, below, 0)]) < self.tg)
        weld = st.weld()[frozen]
        text.text = (f'layer {s.layer}  Q {s.volumetric_flow_rate:.1f} mm3/s  fan {fan:.0%}  '
                     f'{self.deposited * 1e9:.1f} mm3 laid\n'
                     f'melt {t_melt:.0f} C  nozzle dP {dp / 1e6:.2f} MPa '
                     f'(mean flow {self.q_avg:.1f} mm3/s)\n'
                     f'{int(np.sum(temp >= self.tg))}/{st.n} segments above Tg, '
                     f'coldest {temp.min():.0f} C\n'
                     f'welds (set): weakest {weld.min() if len(weld) else float("nan"):.2f} '
                     f'mean {weld.mean() if len(weld) else float("nan"):.2f}  '
                     f'crystallinity max {st.crystallinity().max():.3f}')
        self.pub.publish(MarkerArray(markers=[line, text]))


def main():
    rclpy.init()
    node = StripTracker()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
