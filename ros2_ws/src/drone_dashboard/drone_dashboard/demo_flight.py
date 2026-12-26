#!/usr/bin/env python3
"""Automated demo flight for the drone position dashboard (PX4 SITL only!).

Streams offboard position setpoints over uXRCE-DDS to make the simulated
drone arm, take off, fly a square or circle at constant altitude, hold,
land and disarm. It exists purely to exercise the dashboard: every motion
shows up as live X/Y/Z, altitude, ARMED state and a plotted flight path.

Sequence: wait for link -> prestream setpoints -> ARM -> OFFBOARD ->
climb to --alt -> fly path -> hold -> land -> disarm.
"""

import argparse
import math
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

from px4_msgs.msg import (
    OffboardControlMode,
    TrajectorySetpoint,
    VehicleCommand,
    VehicleLocalPosition,
    VehicleStatus,
)

NAN = float('nan')

# BEST_EFFORT + TRANSIENT_LOCAL publishers match PX4's uXRCE-DDS readers for
# either durability configuration PX4 may request.
PUB_QOS = QoSProfile(
    reliability=ReliabilityPolicy.BEST_EFFORT,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
    history=HistoryPolicy.KEEP_LAST,
    depth=1,
)
SUB_QOS = QoSProfile(
    reliability=ReliabilityPolicy.BEST_EFFORT,
    durability=DurabilityPolicy.VOLATILE,
    history=HistoryPolicy.KEEP_LAST,
    depth=1,
)

STAGE_TIMEOUTS = {
    'prestream': 10.0,
    'wait_arm': 20.0,
    'wait_offboard': 15.0,
    'climb': 25.0,
    'hold': 12.0,
    'land': 30.0,
}


class DemoFlight(Node):
    def __init__(self, opts):
        super().__init__('demo_flight')
        self.opts = opts
        self.alt = float(opts.alt)
        self.size = float(opts.size)
        self.speed = float(opts.speed)

        self.offboard_pub = self.create_publisher(
            OffboardControlMode, '/fmu/in/offboard_control_mode', PUB_QOS)
        self.traj_pub = self.create_publisher(
            TrajectorySetpoint, '/fmu/in/trajectory_setpoint', PUB_QOS)
        self.cmd_pub = self.create_publisher(
            VehicleCommand, '/fmu/in/vehicle_command', PUB_QOS)
        self.create_subscription(
            VehicleLocalPosition, '/fmu/out/vehicle_local_position', self._on_local, SUB_QOS)
        self.create_subscription(
            VehicleStatus, '/fmu/out/vehicle_status', self._on_status, SUB_QOS)

        # telemetry mirror
        self.x = self.y = self.z = 0.0
        self.heading = 0.0
        self.pos_valid = False
        self.pos_stamp = 0.0
        self.armed = False
        self.nav_state = 0
        self.status_stamp = 0.0

        # mission state
        self.stage = 'wait_link'
        self.stage_t = time.monotonic()
        self._last_tick = time.monotonic()
        self._last_sent = {}
        self._last_wait_log = time.monotonic()
        self.home = (0.0, 0.0)
        self.travel = 0.0
        self.land_touch_t = None
        self.finished = False
        self.failed = False

        self.create_timer(0.05, self._tick)
        self._log(f'waiting for PX4 telemetry (shape={opts.shape}, alt={self.alt} m, '
                  f'size={self.size} m, speed={self.speed} m/s) ...')

    # -- helpers -----------------------------------------------------------
    @staticmethod
    def _log(msg):
        print(f'[demo] {msg}', flush=True)

    def _stamp_us(self):
        return int(self.get_clock().now().nanoseconds / 1000)

    def _cmd_due(self, key, period=1.0):
        now = time.monotonic()
        if now - self._last_sent.get(key, -1e9) >= period:
            self._last_sent[key] = now
            return True
        return False

    def _stream(self, north, east, down, yaw=NAN):
        ts = self._stamp_us()
        ocm = OffboardControlMode()
        ocm.timestamp = ts
        ocm.position = True
        ocm.velocity = False
        ocm.acceleration = False
        ocm.attitude = False
        ocm.body_rate = False
        ocm.actuator = False
        self.offboard_pub.publish(ocm)

        sp = TrajectorySetpoint()
        sp.timestamp = ts
        sp.position = [float(north), float(east), float(down)]
        sp.velocity = [NAN, NAN, NAN]
        sp.acceleration = [NAN, NAN, NAN]
        sp.jerk = [NAN, NAN, NAN]
        sp.yaw = float(yaw)
        sp.yawspeed = NAN
        self.traj_pub.publish(sp)

    def _send_command(self, command, p1=0.0, p2=0.0, p3=0.0, p4=0.0,
                      p5=0.0, p6=0.0, p7=0.0):
        cmd = VehicleCommand()
        cmd.timestamp = self._stamp_us()
        cmd.command = command
        cmd.param1 = float(p1)
        cmd.param2 = float(p2)
        cmd.param3 = float(p3)
        cmd.param4 = float(p4)
        cmd.param5 = float(p5)
        cmd.param6 = float(p6)
        cmd.param7 = float(p7)
        cmd.target_system = 1
        cmd.target_component = 1
        cmd.source_system = 1
        cmd.source_component = 1
        cmd.confirmation = 0
        cmd.from_external = True
        self.cmd_pub.publish(cmd)

    def _set_stage(self, stage, now):
        self.stage = stage
        self.stage_t = now

    def _finish(self, failed=False):
        self.finished = True
        self.failed = failed

    # -- telemetry callbacks ------------------------------------------------
    def _on_local(self, msg):
        self.x, self.y, self.z = msg.x, msg.y, msg.z
        self.heading = msg.heading
        self.pos_valid = bool(msg.xy_valid and msg.z_valid)
        self.pos_stamp = time.monotonic()

    def _on_status(self, msg):
        self.armed = msg.arming_state == VehicleStatus.ARMING_STATE_ARMED
        self.nav_state = msg.nav_state
        self.status_stamp = time.monotonic()

    # -- path geometry -------------------------------------------------------
    def _path_point(self, dist):
        """Return (north, east, yaw, total_length) at arc length `dist`."""
        x0, y0 = self.home
        if self.opts.shape == 'circle':
            r = self.size
            total = 2.0 * math.pi * r
            th = min(dist, total) / r
            north = x0 + r * math.sin(th)
            east = y0 + r * (1.0 - math.cos(th))
            return north, east, th, total

        s = self.size
        wps = [(x0, y0), (x0 + s, y0), (x0 + s, y0 + s), (x0, y0 + s), (x0, y0)]
        total = 4.0 * s
        remain = max(0.0, dist)
        for (an, ae), (bn, be) in zip(wps, wps[1:]):
            seg = math.hypot(bn - an, be - ae)
            if remain <= seg:
                f = remain / seg
                yaw = math.atan2(be - ae, bn - an)
                return an + (bn - an) * f, ae + (be - ae) * f, yaw, total
            remain -= seg
        (an, ae), (bn, be) = wps[-2], wps[-1]
        yaw = math.atan2(be - ae, bn - an)
        return bn, be, yaw, total

    # -- 20 Hz mission state machine -----------------------------------------
    def _tick(self):
        if self.finished:
            return
        now = time.monotonic()
        dt = now - self._last_tick
        self._last_tick = now
        link_ok = (self.pos_stamp > 0 and now - self.pos_stamp < 1.5
                   and self.status_stamp > 0 and now - self.status_stamp < 5.0)
        x0, y0 = self.home
        altitude = -self.z

        if self.stage == 'wait_link':
            if link_ok and self.pos_valid:
                self.home = (self.x, self.y)
                x0, y0 = self.home
                self._set_stage('prestream', now)
                self._log(f'link up (local_position + vehicle_status). '
                          f'home = N {x0:+.2f} m, E {y0:+.2f} m')
            else:
                if now - self._last_wait_log > 4.0:
                    self._last_wait_log = now
                    self._log('still waiting: no /fmu/out/vehicle_local_position yet ...')
            return

        # Any active stage needs a live telemetry link.
        if self.stage not in ('land', 'hover') and not link_ok:
            if time.monotonic() - self.stage_t > 5.0:
                self._log('ERROR: telemetry link lost mid-flight - aborting')
                self._finish(failed=True)
            return

        if self.stage == 'prestream':
            x0, y0 = self.home
            self._stream(x0, y0, -self.alt, NAN)
            if now - self.stage_t >= 2.0:
                self._send_command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, p1=1.0)
                self._set_stage('wait_arm', now)
                self._log('sending ARM command')

        elif self.stage == 'wait_arm':
            x0, y0 = self.home
            self._stream(x0, y0, -self.alt, NAN)
            if self.armed:
                self._send_command(VehicleCommand.VEHICLE_CMD_DO_SET_MODE, p1=1.0, p2=6.0)
                self._set_stage('wait_offboard', now)
                self._log('ARMED - requesting OFFBOARD mode')
            elif self._cmd_due('arm'):
                self._send_command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, p1=1.0)

        elif self.stage == 'wait_offboard':
            x0, y0 = self.home
            self._stream(x0, y0, -self.alt, NAN)
            if self.nav_state == VehicleStatus.NAVIGATION_STATE_OFFBOARD:
                self._set_stage('climb', now)
                self._log(f'OFFBOARD active - climbing to {self.alt:.1f} m')
            elif self._cmd_due('offboard'):
                self._send_command(VehicleCommand.VEHICLE_CMD_DO_SET_MODE, p1=1.0, p2=6.0)

        elif self.stage == 'climb':
            x0, y0 = self.home
            self._stream(x0, y0, -self.alt, NAN)
            if altitude >= self.alt - 0.3:
                self.travel = 0.0
                self._set_stage('path', now)
                self._log(f'airborne at {altitude:.2f} m - flying {self.opts.shape} path')

        elif self.stage == 'path':
            self.travel += self.speed * dt
            north, east, yaw, total = self._path_point(self.travel)
            self._stream(north, east, -self.alt, yaw)
            if self.travel >= total:
                self._stream(north, east, -self.alt, NAN)
                self._set_stage('hold', now)
                self._log(f'path complete ({total:.1f} m) - holding for 2 s')

        elif self.stage == 'hold':
            # Both paths end back at home.
            x0, y0 = self.home
            self._stream(x0, y0, -self.alt, NAN)
            if now - self.stage_t >= 2.0:
                if self.opts.land:
                    self._send_command(VehicleCommand.VEHICLE_CMD_NAV_LAND)
                    self._set_stage('land', now)
                    self.land_touch_t = None
                    self._log('landing')
                else:
                    self._set_stage('hover', now)
                    self._log(f'hovering at {altitude:.2f} m - Ctrl+C to stop (or run: commander land)')

        elif self.stage == 'hover':
            x0, y0 = self.home
            self._stream(x0, y0, -self.alt, NAN)

        elif self.stage == 'land':
            if not self.armed:
                self._log('landed and disarmed - demo complete')
                self._finish()
                return
            if altitude < 0.15:
                if self.land_touch_t is None:
                    self.land_touch_t = now
                elif now - self.land_touch_t >= 0.8 and self._cmd_due('disarm'):
                    self._send_command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, p1=0.0)
            else:
                self.land_touch_t = None

        # Stage watchdog
        timeout = STAGE_TIMEOUTS.get(self.stage)
        if timeout is not None and now - self.stage_t > timeout:
            self._log(f'ERROR: stage "{self.stage}" timed out after {timeout:.0f} s')
            self._finish(failed=True)


def build_parser():
    p = argparse.ArgumentParser(
        prog='demo_flight',
        description='Automated PX4 SITL offboard demo flight for the dashboard.')
    p.add_argument('--shape', choices=['square', 'circle'], default='square',
                   help='flight path shape (default square)')
    p.add_argument('--alt', type=float, default=4.0, help='flight altitude in metres (default 4)')
    p.add_argument('--size', type=float, default=3.0,
                   help='square side length or circle radius in metres (default 3)')
    p.add_argument('--speed', type=float, default=1.0, help='horizontal speed in m/s (default 1)')
    p.add_argument('--no-land', dest='land', action='store_false',
                   help='hover at the end instead of landing (stop with Ctrl+C)')
    return p


def main(argv=None):
    argv = sys.argv if argv is None else argv
    opts, _ros_extra = build_parser().parse_known_args(argv[1:])

    rclpy.init(args=argv)
    node = DemoFlight(opts)
    try:
        while rclpy.ok() and not node.finished:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        print('[demo] interrupted', flush=True)
        if node.armed:
            print('[demo] note: drone is still armed - PX4 will failsafe when setpoints stop; '
                  'run "commander land" in the PX4 shell to land cleanly', flush=True)
    finally:
        try:
            node.destroy_node()
        except Exception:
            pass
        if rclpy.ok():
            rclpy.shutdown()
    return 1 if node.failed else 0


if __name__ == '__main__':
    sys.exit(main())
