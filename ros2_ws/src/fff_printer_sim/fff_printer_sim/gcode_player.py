"""Play a G-code file in (sim) time.

Publishes
  /printer/joint_cmd/{x,y,z,e} std_msgs/Float64      axis setpoints [m] for Gazebo;
                                                    e = cumulative filament fed, so extrusion
                                                    runs through the sim like any other axis
  /joint_states                sensor_msgs/JointState  instead of the above when
                                                    publish_joint_states:=true (lite mode:
                                                    ideal axes, the planner already caps speeds)
  /printer/nozzle_cmd          fff_msgs/NozzleState  pose, velocity, flow rate, temperatures

Uses the node clock, so with use_sim_time:=true playback follows Gazebo: if the
simulation runs slower than real time, the print slows down with it.
"""
from bisect import bisect_right
import math

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64

from fff_msgs.msg import NozzleState
from fff_printer_sim import gcode


class GcodePlayer(Node):

    def __init__(self):
        super().__init__('gcode_player')
        p = self.declare_parameter
        self.path = p('gcode', '').value
        self.time_scale = p('time_scale', 1.0).value
        self.start_delay = p('start_delay', 3.0).value
        self.filament_d = p('filament_diameter', 1.75).value
        self.nozzle_d = p('nozzle_diameter', 0.4).value
        rate = p('rate', 50.0).value
        self.lite = p('publish_joint_states', False).value
        max_xy = p('max_speed_xy', 500.0).value    # mm/s, keep <= URDF joint limits
        max_z = p('max_speed_z', 20.0).value
        max_e = p('max_speed_e', 120.0).value
        accel = p('acceleration', 1000.0).value    # mm/s2, 0 = constant-speed moves
        accel_z = p('max_accel_z', 200.0).value
        corner = p('square_corner_velocity', 5.0).value

        # caps apply to the played-back speed
        with open(self.path) as f:
            self.program = gcode.parse(f.read(), max_speed_xy=max_xy / self.time_scale,
                                       max_speed_z=max_z / self.time_scale,
                                       max_speed_e=max_e / self.time_scale,
                                       acceleration=accel or None, max_accel_z=accel_z,
                                       square_corner_velocity=corner)
        for w in self.program.warnings:
            self.get_logger().warning(w)
        self.get_logger().info(
            f'{self.path}: {len(self.program.moves)} moves, '
            f'{self.program.duration:.1f} s of printing (time_scale {self.time_scale})')

        if self.lite:
            self.js_pub = self.create_publisher(JointState, '/joint_states', 10)
        else:
            self.axis_pubs = [self.create_publisher(Float64, f'/printer/joint_cmd/{a}', 10)
                              for a in 'xyze']
        self.state_pub = self.create_publisher(NozzleState, '/printer/nozzle_cmd', 10)
        self.t_start = None
        self.t_prev = 0.0       # program time of the previous sample [s]
        self.held = 0.0         # time spent landing samples on feed edges [s]
        self.done = False
        self.next_report = 0.1
        self.create_timer(1.0 / rate, self.tick)

    def tick(self):
        now = self.get_clock().now()
        if now.nanoseconds == 0:               # sim time: no /clock yet
            return
        if self.t_start is None:
            self.t_start = now.nanoseconds * 1e-9 + self.start_delay
            self.get_logger().info(f'starting in {self.start_delay:.1f} s')
        t = (now.nanoseconds * 1e-9 - self.t_start) * self.time_scale - self.held
        edges = self.program.feed_edges
        i = bisect_right(edges, self.t_prev)
        if t > 0.0 and i < len(edges) and edges[i] < t:
            # land exactly on the extrusion on/off edge; later samples shift by under one tick
            self.held += t - edges[i]
            t = edges[i]
        self.t_prev = max(t, 0.0)
        move, pos, vel, e_rate, e_total = self.program.sample(max(t, 0.0))
        if t < 0.0:                            # hold the start point until the delay is over
            move = self.program.moves[0] if self.program.moves else None
            pos = move.start if move else pos
            vel, e_rate, e_total = (0.0, 0.0, 0.0), 0.0, 0.0
        vel = tuple(v * self.time_scale for v in vel)
        e_rate *= self.time_scale

        axes = [v / 1000.0 for v in (*pos, e_total)]
        if self.lite:
            js = JointState(name=['x_joint', 'y_joint', 'z_joint', 'e_joint'], position=axes,
                            velocity=[v / 1000.0 for v in (*vel, e_rate)])
            js.header.stamp = now.to_msg()
            self.js_pub.publish(js)
        else:
            for pub, v in zip(self.axis_pubs, axes):
                pub.publish(Float64(data=v))

        msg = NozzleState()
        msg.header.stamp = now.to_msg()
        msg.header.frame_id = 'print_origin'
        msg.position.x, msg.position.y, msg.position.z = (v / 1000.0 for v in pos)
        msg.velocity.x, msg.velocity.y, msg.velocity.z = (v / 1000.0 for v in vel)
        msg.filament_feed_rate = e_rate
        msg.volumetric_flow_rate = max(e_rate, 0.0) * math.pi * self.filament_d ** 2 / 4.0
        msg.extruding = msg.volumetric_flow_rate > 0.0
        msg.filament_diameter = self.filament_d
        msg.nozzle_diameter = self.nozzle_d
        if move is not None:
            msg.layer_height = move.layer_height
            msg.nozzle_temperature_target = move.nozzle_temp
            msg.bed_temperature_target = move.bed_temp
            msg.fan_speed = move.fan
            msg.layer = move.layer
            msg.gcode_line = move.line
        self.state_pub.publish(msg)

        progress = t / self.program.duration if self.program.duration > 0 else 1.0
        if not self.done and progress >= self.next_report:
            self.get_logger().info(f'{100 * min(progress, 1.0):.0f} %  layer {msg.layer}  '
                                   f'Q = {msg.volumetric_flow_rate:.2f} mm^3/s')
            self.next_report += 0.1
        if not self.done and progress >= 1.0:
            self.done = True
            self.get_logger().info('G-code finished')


def main():
    rclpy.init()
    node = GcodePlayer()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
