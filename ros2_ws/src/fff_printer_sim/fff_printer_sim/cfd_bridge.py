"""Couple the printer to the OpenFOAM strand CFD through preCICE (participant Printer).

Owns the simulation clock: publishes /clock in real time until the nozzle starts
extruding, then one preCICE time window at a time, so the G-code player and the strip
tracker (use_sim_time) wait for the CFD. Each window it sends the latest
/printer/nozzle_cmd to the CFD (flow, speed, melt temperature from physics.py) and gets
back the strand temperature and section at the probe behind the nozzle.

Publishes
  /clock        rosgraph_msgs/Clock
  /cfd/strand   fff_msgs/CfdStrand            once per time window
  /strip/markers visualization_msgs/MarkerArray  probe point and label (ns cfd)

The case and its precice-config.xml come from foam/strip.py coupled:=true; see
launch/coupled.launch.py (./run.sh coupled).
"""
import math
from pathlib import Path
import re
import threading
import time

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from rosgraph_msgs.msg import Clock
from std_msgs.msg import ColorRGBA
from visualization_msgs.msg import Marker, MarkerArray

from fff_msgs.msg import CfdStrand, NozzleState
from fff_printer_sim import physics

K = 273.15


class CfdBridge(Node):

    def __init__(self):
        super().__init__('cfd_bridge')
        p = lambda name, value: self.declare_parameter(name, value).value  # noqa: E731
        self.case = Path(p('case', '/ws/foam_runs/coupled'))
        self.frame = p('frame', 'print_origin')
        self.t_amb = p('ambient_temperature', 25.0)
        self.m = {k: p(k, v) for k, v in physics.PLA.items()}
        self.he = {k: p(k, v) for k, v in physics.HOTEND.items()}
        self.t = 0.0                  # simulation time [s]
        self.coupled = False          # True while the CFD sets the pace
        self.cmd = None               # latest NozzleState
        self.fresh = threading.Event()
        self.launched = time.time()
        self.wall = time.monotonic()
        self.clock_pub = self.create_publisher(Clock, '/clock', 10)
        self.strand_pub = self.create_publisher(CfdStrand, '/cfd/strand', 10)
        self.marker_pub = self.create_publisher(MarkerArray, '/strip/markers', 10)
        self.create_subscription(NozzleState, '/printer/nozzle_cmd', self.on_cmd, 10)
        self.create_timer(0.01, self.tick)
        self.thread = None

    def on_cmd(self, msg):
        self.cmd = msg
        if Time.from_msg(msg.header.stamp).nanoseconds * 1e-9 >= self.t - 1e-6:
            self.fresh.set()
        if msg.extruding and self.thread is None:
            self.coupled = True
            self.thread = threading.Thread(target=self.couple, daemon=True)
            self.thread.start()

    def tick(self):
        now = time.monotonic()
        if not self.coupled:
            self.t += now - self.wall
            self.publish_clock()
        self.wall = now

    def publish_clock(self):
        msg = Clock()
        msg.clock.sec = int(self.t)
        msg.clock.nanosec = int((self.t - int(self.t)) * 1e9)
        self.clock_pub.publish(msg)

    def couple(self):
        import precice                     # only in the foam image
        log = self.get_logger()
        cfg = self.case / 'precice-config.xml'
        log.info(f'extrusion started at t = {self.t:.2f} s: clock held, waiting for {cfg}')
        while not (cfg.exists() and cfg.stat().st_mtime > self.launched):
            time.sleep(0.5)
        ctrl = (self.case / 'system' / 'controlDict').read_text()
        probe = float(re.search(r'probeX\s+([^;\s]+)', ctrl)[1])
        part = precice.Participant('Printer', str(cfg), 0, 1)
        ids = part.set_mesh_vertices('Printer-Mesh', np.zeros((1, 3)))
        log.info('connecting to OpenFOAM')
        part.initialize()
        log.info('coupled: the clock now follows the CFD')
        while part.is_coupling_ongoing():
            dt = part.get_max_time_step_size()
            c = self.cmd
            q = c.volumetric_flow_rate * 1e-9
            sent = {'FlowRate': q, 'PrintSpeed': math.hypot(c.velocity.x, c.velocity.y),
                    'MeltTemperature': K + physics.melt_exit_temperature(
                        q, c.nozzle_temperature_target or 210.0, self.t_amb,
                        c.filament_diameter * 1e-3, self.m, self.he)}
            for name, value in sent.items():
                part.write_data('Printer-Mesh', name, ids, [value])
            part.advance(dt)
            self.t += dt
            self.fresh.clear()
            self.publish_clock()
            if part.is_coupling_ongoing():
                got = {n: float(part.read_data('Printer-Mesh', n, ids,
                                               part.get_max_time_step_size())[0])
                       for n in ('StrandTemperature', 'StrandArea')}
                self.publish_strand(c, probe, sent, got)
            self.fresh.wait(0.25)          # the player's command for the new time
        part.finalize()
        log.info(f'CFD finished at t = {self.t:.2f} s: clock back to real time')
        self.coupled = False

    def publish_strand(self, c, probe, sent, got):
        msg = CfdStrand()
        msg.header.stamp.sec = int(self.t)
        msg.header.stamp.nanosec = int((self.t - int(self.t)) * 1e9)
        msg.header.frame_id = self.frame
        msg.probe_distance = probe
        arrived = got['StrandArea'] > 1e-9       # m^2
        msg.temperature = got['StrandTemperature'] - K if arrived else math.nan
        msg.area = got['StrandArea'] * 1e6
        msg.flow_rate = sent['FlowRate'] * 1e9
        msg.print_speed = sent['PrintSpeed']
        msg.melt_temperature = sent['MeltTemperature'] - K
        self.strand_pub.publish(msg)

        # probe point on the bead: behind the nozzle along the motion
        v = math.hypot(c.velocity.x, c.velocity.y)
        ux, uy = (c.velocity.x / v, c.velocity.y / v) if v > 0 else (0.0, 0.0)
        x, y, z = (c.position.x - ux * probe, c.position.y - uy * probe,
                   max(c.position.z - (c.layer_height or 0.2) * 5e-4, 0.0))
        dot = Marker(type=Marker.SPHERE, action=Marker.ADD, ns='cfd', id=0)
        text = Marker(type=Marker.TEXT_VIEW_FACING, action=Marker.ADD, ns='cfd', id=1)
        for mk in (dot, text):
            mk.header.frame_id = self.frame       # stamp 0: latest transform
            mk.pose.orientation.w = 1.0
        dot.pose.position.x, dot.pose.position.y, dot.pose.position.z = x, y, z
        dot.scale.x = dot.scale.y = dot.scale.z = 0.0008
        dot.color = ColorRGBA(r=1.0, g=1.0, b=1.0, a=1.0)
        text.pose.position.x, text.pose.position.y, text.pose.position.z = x, y, z + 0.008
        text.scale.x = text.scale.y = text.scale.z = 0.003   # RViz scales text by all three
        text.color = dot.color
        text.text = (f'CFD t {self.t:.2f} s, {probe * 1e3:.1f} mm behind the nozzle: '
                     + (f'{msg.temperature:.0f} C, {msg.area:.3f} mm2' if arrived
                        else 'strand not there yet'))
        self.marker_pub.publish(MarkerArray(markers=[dot, text]))


def main():
    rclpy.init()
    node = CfdBridge()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
