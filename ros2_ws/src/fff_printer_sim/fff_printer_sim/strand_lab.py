"""Strand lab: one vertical PLA strand, a heat source and a cooling jet.

Drag the red ball (heat source), the blue ball (cooling jet) or the grey block at the strand's
base in RViz; they move independently. Segment temperatures, states and crystallinity come
from physics.Rod. The handles are also ROS parameters:

  ros2 param set /strand_lab heater_z 0.01         # heat source 10 mm up the strand
  ros2 param set /strand_lab cooler_h 0.0          # cooling jet off
  ros2 param set /strand_lab strand_x 0.005        # move the strand, not the points
  ros2 param set /strand_lab reset 210.0           # whole strand back to 210 C, no crystals
  ros2 param set /strand_lab color_by temperature  # state | temperature | crystallinity

Each point is gas at <name>_temperature with convection coefficient <name>_h [W/(m2 K)],
decaying as a Gaussian of distance with <name>_radius. Still air (h_free, ambient_temperature)
and radiation act everywhere. Strand size and segment count are read at start.
"""
import math

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from geometry_msgs.msg import Point, Quaternion
from interactive_markers import InteractiveMarkerServer
from rcl_interfaces.msg import SetParametersResult
from rclpy.node import Node
from rclpy.parameter import Parameter
from std_msgs.msg import ColorRGBA
from visualization_msgs.msg import (InteractiveMarker, InteractiveMarkerControl,
                                    InteractiveMarkerFeedback, Marker, MarkerArray)

from fff_printer_sim import physics as ph

FRAME = 'lab'
POINTS = {  # name: position [m], gas temperature [C], h [W/(m2 K)], radius [m], colour
    'heater': ((0.003, 0.0, 0.022), 250.0, 300.0, 0.003, (1.0, 0.25, 0.1)),
    'cooler': ((-0.004, 0.0, 0.008), 20.0, 150.0, 0.005, (0.2, 0.5, 1.0)),
}
HANDLES = ('strand',) + tuple(POINTS)
STATE_RGB = np.array([[0.2, 0.45, 1.0], [1.0, 0.65, 0.1], [1.0, 0.1, 0.1]])  # glassy, rubbery, liquid
S = math.sqrt(0.5)
AXES = {'x': Quaternion(w=S, x=S), 'y': Quaternion(w=S, z=S), 'z': Quaternion(w=S, y=S)}


def ball(rgb, diameter, alpha=1.0, shape=Marker.SPHERE):
    m = Marker(type=shape)
    m.scale.x = m.scale.y = m.scale.z = diameter
    m.color = ColorRGBA(r=rgb[0], g=rgb[1], b=rgb[2], a=alpha)
    return m


class StrandLab(Node):
    def __init__(self):
        super().__init__('strand_lab')
        defaults = {'strand_length': 0.03, 'strand_diameter': 0.0004, 'segments': 60,
                    'strand_x': 0.0, 'strand_y': 0.0, 'strand_z': 0.0,
                    'ambient_temperature': 25.0, 'h_free': 10.0, 'reset': 210.0,
                    'time_scale': 1.0, 'rate': 20.0, 'color_by': 'state', **ph.PLA}
        for name, (pos, t, h, r, _) in POINTS.items():
            defaults.update({f'{name}_x': pos[0], f'{name}_y': pos[1], f'{name}_z': pos[2],
                             f'{name}_temperature': t, f'{name}_h': h, f'{name}_radius': r})
        for k, v in defaults.items():
            self.declare_parameter(k, v)
        p = self.p
        self.rod = ph.Rod(p('segments'), p('strand_length'), p('strand_diameter'), p('reset'))
        self.pub = self.create_publisher(MarkerArray, '/strand_lab/markers', 2)
        self.server = InteractiveMarkerServer(self, 'strand_lab')
        self.halo = {}                                  # radius each point's halo is drawn with
        for name in HANDLES:
            self.server.insert(self.make_handle(name), feedback_callback=self.on_drag)
        self.server.applyChanges()
        self.dragging = False
        self.add_on_set_parameters_callback(self.on_params)
        self.last = self.get_clock().now()
        self.create_timer(1.0 / p('rate'), self.tick)

    def p(self, name):
        return self.get_parameter(name).value

    def pos(self, name):
        return np.array([self.p(f'{name}_{a}') for a in 'xyz'])

    def make_handle(self, name):
        im = InteractiveMarker(name=name, scale=0.006)
        im.header.frame_id = FRAME
        im.pose.position = Point(**dict(zip('xyz', map(float, self.pos(name)))))
        grab = InteractiveMarkerControl(always_visible=True,
                                        interaction_mode=InteractiveMarkerControl.MOVE_3D)
        if name == 'strand':
            grab.markers.append(ball((0.6, 0.6, 0.6), 0.002, shape=Marker.CUBE))
        else:
            rgb = POINTS[name][4]
            radius = self.halo[name] = self.p(f'{name}_radius')
            grab.markers.append(ball(rgb, 0.0015))
            halo = InteractiveMarkerControl(always_visible=True)   # reach of the point, not draggable
            halo.markers.append(ball(rgb, 2 * radius, alpha=0.12))
            im.controls.append(halo)
        im.controls.append(grab)
        for axis, q in AXES.items():
            im.controls.append(InteractiveMarkerControl(
                name='move_' + axis, orientation=q, interaction_mode=InteractiveMarkerControl.MOVE_AXIS))
        return im

    def on_drag(self, fb):
        if fb.event_type == InteractiveMarkerFeedback.POSE_UPDATE:
            q = fb.pose.position
            self.dragging = True
            self.set_parameters([Parameter(f'{fb.marker_name}_{a}', value=float(getattr(q, a)))
                                 for a in 'xyz'])
            self.dragging = False

    def on_params(self, params):
        moved = {}
        for prm in params:
            if prm.name == 'reset':
                self.rod.T[:] = prm.value
                self.rod.theta[:] = 0.0
            name, _, axis = prm.name.rpartition('_')
            if name in HANDLES and axis in ('x', 'y', 'z') and not self.dragging:
                moved.setdefault(name, {})[axis] = float(prm.value)
        for name, xyz in moved.items():   # a param set from outside: move the handle too
            pose = self.server.get(name).pose
            for axis, v in xyz.items():
                setattr(pose.position, axis, v)
            self.server.setPose(name, pose)
        if moved:
            self.server.applyChanges()
        return SetParametersResult(successful=True)

    def tick(self):
        now = self.get_clock().now()
        dt = min((now - self.last).nanoseconds * 1e-9, 1.0) * self.p('time_scale')
        self.last = now
        rod, p = self.rod, self.p
        rod.m = {k: p(k) for k in ph.PLA}
        n, t_amb = len(rod.T), p('ambient_temperature')
        mid = self.pos('strand') + np.outer((np.arange(n) + 0.5) * rod.dz, [0.0, 0.0, 1.0])
        h = np.full(n, p('h_free'))
        ht = h * t_amb
        for name in POINTS:
            hk = p(f'{name}_h') * np.exp(-((mid - self.pos(name)) ** 2).sum(1) / p(f'{name}_radius') ** 2)
            h, ht = h + hk, ht + hk * p(f'{name}_temperature')
        rod.step(dt, h, ht / h, t_amb)
        self.publish(mid)
        for name in POINTS:   # redraw a halo whose radius was changed
            if p(f'{name}_radius') != self.halo[name]:
                self.server.insert(self.make_handle(name), feedback_callback=self.on_drag)
                self.server.applyChanges()

    def colours(self, mode):
        rod = self.rod
        if mode == 'temperature':   # blue (ambient) -> red (hottest source or reset temperature)
            t_amb = self.p('ambient_temperature')
            hot = max([self.p(f'{n}_temperature') for n in POINTS] + [self.p('reset')])
            v = np.clip((rod.T - t_amb) / max(hot - t_amb, 1.0), 0.0, 1.0)
            return np.stack([v, 0.2 * (1 - abs(2 * v - 1)), 1 - v], axis=1)
        if mode == 'crystallinity':   # grey (amorphous) -> green (cryst_max)
            v = rod.crystallinity() / max(rod.m['cryst_max'], 1e-9)
            return np.stack([0.5 - 0.4 * v, 0.5 + 0.5 * v, 0.5 - 0.4 * v], axis=1)
        return STATE_RGB[rod.state()]

    def publish(self, mid):
        rod, stamp = self.rod, self.get_clock().now().to_msg()
        out = MarkerArray()
        for i, (c, rgb) in enumerate(zip(mid, self.colours(self.p('color_by')))):
            m = ball(rgb, rod.d, shape=Marker.CYLINDER)
            m.header.frame_id, m.header.stamp, m.ns, m.id = FRAME, stamp, 'strand', i
            m.scale.z = rod.dz
            m.pose.position = Point(x=c[0], y=c[1], z=c[2])
            m.pose.orientation.w = 1.0
            out.markers.append(m)
        st, hot = rod.state(), int(np.argmax(rod.T))
        label = ball((1.0, 1.0, 1.0), 0.0012, shape=Marker.TEXT_VIEW_FACING)
        label.header.frame_id, label.header.stamp, label.ns = FRAME, stamp, 'label'
        top = mid[-1] + [0.0, 0.0, 0.004]
        label.pose.position = Point(x=top[0], y=top[1], z=top[2])
        label.text = (f'T {rod.T.min():.0f}..{rod.T.max():.0f} C, hottest at {(hot + 0.5) * rod.dz * 1e3:.1f} mm\n'
                      f'liquid {np.sum(st == 2)}  rubbery {np.sum(st == 1)}  glassy {np.sum(st == 0)} '
                      f'of {len(st)} segments\n'
                      f'crystallinity max {rod.crystallinity().max():.3f}  (colour: {self.p("color_by")})')
        out.markers.append(label)
        self.pub.publish(out)


def main():
    rclpy.init()
    node = StrandLab()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
