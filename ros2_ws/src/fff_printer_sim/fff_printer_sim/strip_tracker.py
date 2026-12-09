"""Deposited-strip tracker with a PLACEHOLDER lumped cooling model.

Records the bead from /joint_states: nozzle tip = print_origin + (x, y, z) joints and
filament fed = e joint, both from the same step (Gazebo physics, or the player in lite),
so motion and extrusion can never drift apart. Each segment is mass-conserving:

    width w = filament volume fed over the segment / (segment length * layer height)

and is coloured by a lumped-capacitance temperature:

    dT/dt = -(h P / (rho c A)) (T - T_amb),     h = h_free + fan * h_fan
    A = w * layer_height,  P = w + 2 * layer_height   (top + sides; contact below ignored)

This marks the slot for the real-time reduced-order thermal layer. It is NOT a
validated model: no conduction to the bed or previous layer, no reheating, no latent heat.
Layer height, nozzle temperature and fan come from /printer/nozzle_cmd.

Publishes /strip/markers (visualization_msgs/MarkerArray):
  red -> yellow : above Tg (still soft),  blue : below Tg (glassy).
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
        # PLA-like defaults; override per material.
        self.rho = p('density', 1240.0)               # kg/m^3
        self.cp = p('specific_heat', 1800.0)          # J/(kg K)
        self.h_free = p('h_free', 10.0)               # W/(m^2 K), natural convection
        self.h_fan = p('h_fan', 80.0)                 # W/(m^2 K) added at 100 % fan
        self.t_amb = p('ambient_temperature', 25.0)   # degC
        self.tg = p('glass_transition', 60.0)         # degC
        self.t_default = p('default_nozzle_temperature', 210.0)
        rate = p('publish_rate', 4.0)

        self.n = 0
        self.seg = np.zeros((1024, 2, 3))   # segment endpoints [m]
        self.temp = np.zeros(1024)          # degC
        self.k = np.zeros(1024)             # P / (rho c A) [m^2 K / J]
        self.width = np.zeros(1024)         # m
        self.points = []                    # cached marker points, 2 per segment
        self.rgba = []                      # cached marker colours, 2 per segment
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

        self.create_subscription(NozzleState, '/printer/nozzle_cmd',
                                 lambda m: setattr(self, 'state', m), 10)
        self.create_subscription(JointState, '/joint_states', self.on_joints, 50)
        self.pub = self.create_publisher(MarkerArray, '/strip/markers', 10)
        self.create_timer(1.0 / rate, self.tick)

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
            self.t_hot = self.state.nozzle_temperature_target or self.t_default
            self.append(self.last, tip, self.t_hot,
                        (w + 2 * layer_h) / (self.rho * self.cp * w * layer_h), w)
        self.deposited += self.volume
        self.last, self.volume = tip, 0.0

    def append(self, a, b, temp, k, w):
        if self.n == len(self.temp):
            grow = lambda arr: np.concatenate([arr, np.zeros_like(arr)])  # noqa: E731
            self.seg, self.temp, self.k, self.width = map(
                grow, (self.seg, self.temp, self.k, self.width))
        self.seg[self.n] = (a, b)
        self.temp[self.n], self.k[self.n], self.width[self.n] = temp, k, w
        self.n += 1
        self.points += [Point(x=x, y=y, z=z) for x, y, z in (a, b)]

    def colors(self, temp):
        """Above Tg: yellow (Tg) -> red (nozzle T). Below Tg: dark blue (ambient) -> light blue."""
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
        if self.n == 0 or now == 0.0:
            return
        fan = self.state.fan_speed if self.state else 0.0
        h = self.h_free + fan * self.h_fan
        temp = self.temp[:self.n]
        temp[:] = self.t_amb + (temp - self.t_amb) * np.exp(-h * self.k[:self.n] * max(dt, 0.0))

        stamp = self.get_clock().now().to_msg()
        line = Marker(type=Marker.LINE_LIST, action=Marker.ADD, ns='strip', id=0)
        line.header.frame_id, line.header.stamp = self.frame, stamp
        line.pose.orientation.w = 1.0
        line.scale.x = max(float(np.mean(self.width[:self.n])), self.min_display_width)
        # Rebuild colours only from the oldest segment that is still cooling (older ones,
        # within 0.5 C of ambient, keep their colour): cheap even for long prints.
        warm = np.nonzero(temp > self.t_amb + 0.5)[0]
        i0 = min(int(warm[0]) if len(warm) else self.n, len(self.rgba) // 2)
        self.rgba[2 * i0:] = [ColorRGBA(r=r, g=g, b=b, a=1.0)
                              for r, g, b in np.repeat(self.colors(temp[i0:]), 2, axis=0)]
        line.points, line.colors = self.points, self.rgba

        text = Marker(type=Marker.TEXT_VIEW_FACING, action=Marker.ADD, ns='strip', id=1)
        text.header.frame_id, text.header.stamp = self.frame, stamp
        pts = self.seg[:self.n].reshape(-1, 3)        # label beside the print, clear of the head
        lo, hi = pts.min(axis=0), pts.max(axis=0)
        text.pose.position.x, text.pose.position.y, text.pose.position.z = (
            hi[0] + 0.02, lo[1] - 0.01, hi[2] + 0.01)
        text.pose.orientation.w = 1.0
        text.scale.z = 0.006
        text.color = ColorRGBA(r=1.0, g=1.0, b=1.0, a=1.0)
        s = self.state
        text.text = (f'layer {s.layer}  Q {s.volumetric_flow_rate:.1f} mm3/s  fan {fan:.0%}  '
                     f'{self.deposited * 1e9:.1f} mm3 laid\n'
                     f'{int(np.sum(temp >= self.tg))}/{self.n} segments above Tg, '
                     f'coldest {temp.min():.0f} C') if s else ''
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
