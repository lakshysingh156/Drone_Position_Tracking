#!/usr/bin/env python3
"""Live PX4 SITL drone position tracking dashboard.

Data path:
    PX4 SITL (uORB) -> uxrce_dds_client -> MicroXRCEAgent -> ROS 2 topics
        /fmu/out/vehicle_local_position   X, Y, Z (NED, metres) + heading
        /fmu/out/vehicle_status           arming state + flight mode
        /fmu/out/vehicle_global_position  latitude / longitude / altitude AMSL

Renders with Matplotlib: a top-down flight-path map (North vs East, trail
coloured by altitude), an altitude-vs-time strip and a telemetry card showing
live X, Y, Z, altitude, velocity, GPS and ARMED/DISARMED state.
"""

import argparse
import math
import os
import sys
import threading
import time
from collections import deque

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

from px4_msgs.msg import VehicleGlobalPosition, VehicleLocalPosition, VehicleStatus

# PX4 publishes uORB topics with BEST_EFFORT reliability and transient-local
# durability. A BEST_EFFORT + VOLATILE subscriber is compatible with every
# publisher QoS profile PX4 may use, so telemetry always connects.
SUB_QOS = QoSProfile(
    reliability=ReliabilityPolicy.BEST_EFFORT,
    durability=DurabilityPolicy.VOLATILE,
    history=HistoryPolicy.KEEP_LAST,
    depth=1,
)

TOPIC_LOCAL = '/fmu/out/vehicle_local_position'
TOPIC_STATUS = '/fmu/out/vehicle_status'
TOPIC_GLOBAL = '/fmu/out/vehicle_global_position'

LINK_TIMEOUT_S = 2.5

NAV_STATES = {
    VehicleStatus.NAVIGATION_STATE_MANUAL: 'MANUAL',
    VehicleStatus.NAVIGATION_STATE_ALTCTL: 'ALTCTL',
    VehicleStatus.NAVIGATION_STATE_POSCTL: 'POSCTL',
    VehicleStatus.NAVIGATION_STATE_AUTO_MISSION: 'MISSION',
    VehicleStatus.NAVIGATION_STATE_AUTO_LOITER: 'HOLD',
    VehicleStatus.NAVIGATION_STATE_AUTO_RTL: 'RTL',
    VehicleStatus.NAVIGATION_STATE_ACRO: 'ACRO',
    VehicleStatus.NAVIGATION_STATE_DESCEND: 'DESCEND',
    VehicleStatus.NAVIGATION_STATE_TERMINATION: 'TERMINATION',
    VehicleStatus.NAVIGATION_STATE_OFFBOARD: 'OFFBOARD',
    VehicleStatus.NAVIGATION_STATE_STAB: 'STABILIZED',
    VehicleStatus.NAVIGATION_STATE_AUTO_TAKEOFF: 'TAKEOFF',
    VehicleStatus.NAVIGATION_STATE_AUTO_LAND: 'LAND',
    VehicleStatus.NAVIGATION_STATE_AUTO_FOLLOW_TARGET: 'FOLLOW',
    VehicleStatus.NAVIGATION_STATE_AUTO_PRECLAND: 'PRECLAND',
    VehicleStatus.NAVIGATION_STATE_ORBIT: 'ORBIT',
    VehicleStatus.NAVIGATION_STATE_AUTO_VTOL_TAKEOFF: 'VTOL_TAKEOFF',
}

# ---- palette (dark ground-station theme) ---------------------------------
BG = '#070c18'
PANEL = '#0d1424'
CARD = '#0c1322'
BORDER = '#1f2c47'
GRID = '#16223a'
TEXT = '#e6edf7'
MUTED = '#93a7c4'
DIM = '#5d7191'
ACCENT = '#22d3ee'
ACCENT_SOFT = '#7dd3fc'
GOOD = '#34d399'
WARN = '#fbbf24'
ARMED_BG = '#e5484d'
PILL_OFF = '#1b2740'
DASH = '\-'
MINUS = '\u2212'


def sf(value, digits=2):
    """Signed fixed-point string with a typographic minus sign."""
    return f'{value:+.{digits}f}'.replace('-', MINUS)


class Telemetry:
    """Thread-safe store shared between ROS callbacks and the render loop."""

    def __init__(self, trail_window_s=120.0, alt_window_s=60.0):
        self.lock = threading.Lock()
        self.t0 = time.monotonic()
        self.trail_window = trail_window_s
        self.alt_window = alt_window_s

        # /fmu/out/vehicle_local_position (NED: x North, y East, z Down)
        self.has_local = False
        self.local_stamp = -1.0
        self.local_hz = 0.0
        self.x = self.y = self.z = 0.0
        self.vx = self.vy = self.vz = 0.0
        self.heading = 0.0
        self.xy_valid = False
        self.z_valid = False
        self._xy_reset = 0
        self._z_reset = 0
        self._last_trail_pt = None
        # trail entries: (t, east, north, alt_up) or None = pen-up break
        self.trail = deque(maxlen=30000)
        self.alt_hist = deque(maxlen=30000)

        # /fmu/out/vehicle_status
        self.has_status = False
        self.status_stamp = -1.0
        self.armed = False
        self.nav_state = 0

        # /fmu/out/vehicle_global_position
        self.has_global = False
        self.lat = self.lon = self.alt_amsl = 0.0
        self.global_stamp = -1.0

    def snapshot(self):
        with self.lock:
            return {
                'now': time.monotonic(),
                'has_local': self.has_local,
                'local_stamp': self.local_stamp,
                'local_hz': self.local_hz,
                'x': self.x, 'y': self.y, 'z': self.z,
                'vx': self.vx, 'vy': self.vy, 'vz': self.vz,
                'heading': self.heading,
                'xy_valid': self.xy_valid, 'z_valid': self.z_valid,
                'trail': list(self.trail),
                'alt_hist': list(self.alt_hist),
                'has_status': self.has_status,
                'status_stamp': self.status_stamp,
                'armed': self.armed,
                'nav_state': self.nav_state,
                'has_global': self.has_global,
                'lat': self.lat, 'lon': self.lon, 'alt_amsl': self.alt_amsl,
            }


class DashboardNode(Node):
    def __init__(self, telemetry):
        super().__init__('drone_dashboard')
        self.t = telemetry
        self.create_subscription(VehicleLocalPosition, TOPIC_LOCAL, self._on_local, SUB_QOS)
        self.create_subscription(VehicleStatus, TOPIC_STATUS, self._on_status, SUB_QOS)
        self.create_subscription(VehicleGlobalPosition, TOPIC_GLOBAL, self._on_global, SUB_QOS)

    def _on_local(self, msg):
        t = self.t
        now = time.monotonic()
        with t.lock:
            if t.has_local:
                dt = now - t.local_stamp
                if 0.0 < dt < 1.0:
                    inst = 1.0 / dt
                    t.local_hz = inst if t.local_hz == 0.0 else t.local_hz + 0.08 * (inst - t.local_hz)
            t.has_local = True
            t.local_stamp = now
            t.x, t.y, t.z = msg.x, msg.y, msg.z
            t.vx, t.vy, t.vz = msg.vx, msg.vy, msg.vz
            t.heading = msg.heading
            t.xy_valid, t.z_valid = msg.xy_valid, msg.z_valid

            if msg.xy_valid:
                if msg.xy_reset_counter != t._xy_reset or msg.z_reset_counter != t._z_reset:
                    t._xy_reset = msg.xy_reset_counter
                    t._z_reset = msg.z_reset_counter
                    t.trail.append(None)
                    t._last_trail_pt = None

                pt = (now, msg.y, msg.x, -msg.z)  # (t, east, north, altitude up)
                last = t._last_trail_pt
                if last is None or math.hypot(pt[1] - last[1], pt[2] - last[2]) >= 0.02:
                    t.trail.append(pt)
                    t._last_trail_pt = pt
                while t.trail and (t.trail[0] is None or now - t.trail[0][0] > t.trail_window):
                    t.trail.popleft()

            if msg.z_valid:
                t.alt_hist.append((now, -msg.z))
                while t.alt_hist and now - t.alt_hist[0][0] > t.alt_window + 2.0:
                    t.alt_hist.popleft()

    def _on_status(self, msg):
        t = self.t
        now = time.monotonic()
        with t.lock:
            t.has_status = True
            t.status_stamp = now
            t.armed = msg.arming_state == VehicleStatus.ARMING_STATE_ARMED
            t.nav_state = msg.nav_state

    def _on_global(self, msg):
        t = self.t
        now = time.monotonic()
        with t.lock:
            t.has_global = True
            t.global_stamp = now
            t.lat, t.lon, t.alt_amsl = msg.lat, msg.lon, msg.alt


class DashboardView:
    """Owns the Matplotlib figure and refreshes it from Telemetry snapshots."""

    def __init__(self, fig, telemetry, args, plt):
        self.fig = fig
        self.t = telemetry
        self.args = args
        self.plt = plt
        self._span = float(args.min_span)  # metres across the shorter (North) axis
        self._cx = 0.0  # viewport centre, North (m)
        self._cy = 0.0  # viewport centre, East (m)
        self._last_snapshot = None

        self._build_header()
        self._build_map()
        self._build_altitude()
        self._build_hud()

    def _map_aspect(self):
        pos = self.ax_map.get_position()
        fig_w, fig_h = self.fig.get_size_inches()
        return (pos.width * fig_w) / (pos.height * fig_h)

    def _apply_limits(self):
        """Keep the map's data window matched to the axes box aspect ratio."""
        half_y = self._span / 2.0
        half_x = half_y * self._map_aspect()
        self.ax_map.set_xlim(self._cy - half_x, self._cy + half_x)
        self.ax_map.set_ylim(self._cx - half_y, self._cx + half_y)

    # -- construction ------------------------------------------------------
    def _build_header(self):
        fig = self.fig
        fig.text(0.055, 0.958, 'DRONE POSITION TRACKER', fontsize=15.5, weight='bold',
                 color=TEXT, va='center', ha='left')
        fig.text(0.055, 0.926, 'PX4 SITL   \u00b7   ROS 2 Humble   \u00b7   live telemetry via uXRCE-DDS',
                 fontsize=8.5, color=MUTED, va='center', ha='left')
        self.link_txt = fig.text(0.945, 0.951, '', fontsize=8.5, color=WARN,
                                 va='center', ha='right', family='DejaVu Sans Mono')
        fig.text(0.945, 0.926, 'local: /fmu/out/vehicle_local_position   status: /fmu/out/vehicle_status',
                 fontsize=6.8, color=DIM, va='center', ha='right', family='DejaVu Sans Mono')
        fig.text(0.055, 0.012,
                 'Frame: PX4 local NED  \u00b7  X North  \u00b7  Y East  \u00b7  Z Down  \u00b7  Altitude (up) = \u2212Z',
                 fontsize=6.8, color=DIM, va='center', ha='left')

    def _style_panel(self, ax):
        ax.set_facecolor(PANEL)
        for spine in ax.spines.values():
            spine.set_color(BORDER)
            spine.set_linewidth(0.9)
        ax.grid(True, color=GRID, linewidth=0.7)
        ax.set_axisbelow(True)
        ax.tick_params(colors=DIM, labelsize=7.5, length=3, width=0.8)

    def _build_map(self):
        ax = self.fig.add_axes([0.055, 0.345, 0.60, 0.555])
        self.ax_map = ax
        self._style_panel(ax)
        ax.set_aspect('equal', adjustable='datalim')
        ax.set_xlabel('EAST  \u00b7  Y (m)', color=MUTED, fontsize=8.5, labelpad=4)
        ax.set_ylabel('NORTH  \u00b7  X (m)', color=MUTED, fontsize=8.5, labelpad=4)
        self._apply_limits()

        self.map_title = ax.text(0.012, 0.975, 'FLIGHT PATH  \u00b7  TOP-DOWN', transform=ax.transAxes,
                                 fontsize=7.2, color=MUTED, weight='bold', va='top', ha='left', zorder=8)

        self.cross_v = ax.axvline(0.0, color=ACCENT, lw=0.8, alpha=0.28, ls=(0, (4, 4)), zorder=2)
        self.cross_h = ax.axhline(0.0, color=ACCENT, lw=0.8, alpha=0.28, ls=(0, (4, 4)), zorder=2)

        from matplotlib.collections import LineCollection
        from matplotlib.colors import LinearSegmentedColormap

        self._trail_cmap = LinearSegmentedColormap.from_list(
            'altitude', ['#2563eb', '#06b6d4', '#a3e635'])
        self.trail_lc = LineCollection([], cmap=self._trail_cmap, linewidths=2.1,
                                       alpha=0.95, capstyle='round', zorder=3)
        ax.add_collection(self.trail_lc)

        self.start_mk, = ax.plot([], [], ls='none', marker='o', ms=7, mfc='none',
                                 mec=MUTED, mew=1.3, zorder=4)
        self.drone_halo, = ax.plot([], [], ls='none', marker='o', ms=30, mfc=ACCENT,
                                   mec='none', alpha=0.15, zorder=5)
        self.drone_mk, = ax.plot([], [], ls='none', marker=(3, 0, 0), ms=13,
                                 mfc=ACCENT, mec='#04121c', mew=1.4, zorder=6)
        self.pt_tag = ax.annotate('', xy=(0, 0), xytext=(12, 12), textcoords='offset points',
                                  fontsize=8, family='DejaVu Sans Mono', color=TEXT, zorder=7,
                                  bbox=dict(boxstyle='round,pad=0.32', fc='#0b1220',
                                            ec=ACCENT, lw=0.8, alpha=0.8))
        self.hdg_txt = ax.text(0.985, 0.975, '', transform=ax.transAxes, fontsize=8.5,
                               family='DejaVu Sans Mono', color=MUTED, ha='right', va='top',
                               zorder=8)
        self.map_msg = ax.text(0.5, 0.5, '', transform=ax.transAxes, fontsize=10.5,
                               color=WARN, ha='center', va='center', zorder=9,
                               linespacing=1.7,
                               bbox=dict(boxstyle='round,pad=0.65', fc='#0b1220',
                                         ec=BORDER, lw=1.0, alpha=0.94))

    def _build_altitude(self):
        ax = self.fig.add_axes([0.055, 0.085, 0.60, 0.175])
        self.ax_alt = ax
        self._style_panel(ax)
        ax.set_xlabel('TIME (s)', color=MUTED, fontsize=8.5, labelpad=3)
        ax.set_ylabel('ALTITUDE (m)', color=MUTED, fontsize=8.5, labelpad=4)
        ax.set_xlim(0, self.args.alt_window)
        ax.set_ylim(-0.5, 1.5)
        ax.text(0.012, 0.94, 'ALTITUDE PROFILE', transform=ax.transAxes, fontsize=7.2,
                color=MUTED, weight='bold', va='top', ha='left', zorder=8)
        ax.axhline(0.0, color='#2b3b5c', lw=0.8, ls=(0, (2, 3)), zorder=1)
        self.alt_glow, = ax.plot([], [], color=ACCENT, lw=5.0, alpha=0.12,
                                 solid_capstyle='round', zorder=2)
        self.alt_line, = ax.plot([], [], color=ACCENT, lw=1.8,
                                 solid_capstyle='round', zorder=3)
        self.alt_head, = ax.plot([], [], ls='none', marker='o', ms=5, mfc='#f8fafc',
                                 mec=ACCENT, mew=1.4, zorder=4)
        self.alt_val = ax.text(0.985, 0.94, '', transform=ax.transAxes, fontsize=10,
                               family='DejaVu Sans Mono', color=ACCENT_SOFT, ha='right',
                               va='top', zorder=8)

    def _build_hud(self):
        from matplotlib.patches import FancyBboxPatch, Rectangle

        hud = self.fig.add_axes([0.695, 0.065, 0.285, 0.85])
        self.hud = hud
        hud.set_xlim(0, 1)
        hud.set_ylim(0, 1)
        hud.axis('off')
        hud.add_patch(Rectangle((0.02, 0.0), 0.96, 1.0, transform=hud.transAxes,
                                fc=CARD, ec=BORDER, lw=1.0, zorder=0))

        # Section: vehicle status
        self._section(hud, 0.975, 'VEHICLE STATUS')
        self.pill = FancyBboxPatch((0.06, 0.858), 0.88, 0.072,
                                   boxstyle='round,pad=0,rounding_size=0.036',
                                   transform=hud.transAxes, fc=PILL_OFF, ec='none', zorder=1)
        hud.add_patch(self.pill)
        self.pill_dot = hud.text(0.14, 0.893, '\u25cf', fontsize=12, color=DIM,
                                 ha='center', va='center', zorder=2)
        self.pill_txt = hud.text(0.52, 0.893, 'AWAITING LINK', fontsize=15.5, weight='bold',
                                 color='#cbd5e1', ha='center', va='center', zorder=2)
        self.mode_txt = self._row(hud, 0.812, 'MODE', size=11.5)
        self._divider(hud, 0.782)

        # Section: local position (NED)
        self._section(hud, 0.75, 'LOCAL POSITION  \u00b7  NED')
        self.alt_txt = self._row(hud, 0.686, 'ALTITUDE (UP)', size=20, color=ACCENT_SOFT,
                                 weight='bold')
        self.x_txt = self._row(hud, 0.612, 'X  \u00b7  NORTH', size=12.5)
        self.y_txt = self._row(hud, 0.56, 'Y  \u00b7  EAST', size=12.5)
        self.z_txt = self._row(hud, 0.508, 'Z  \u00b7  DOWN (NED)', size=12.5)
        self._divider(hud, 0.476)

        # Section: velocity
        self._section(hud, 0.442, 'VELOCITY')
        self.speed_txt = self._row(hud, 0.382, 'SPEED (3D)', size=13)
        self.vx_txt = self._row(hud, 0.33, 'VX  \u00b7  NORTH', size=10.5)
        self.vy_txt = self._row(hud, 0.284, 'VY  \u00b7  EAST', size=10.5)
        self.vz_txt = self._row(hud, 0.238, 'VZ  \u00b7  DOWN', size=10.5)
        self._divider(hud, 0.206)

        # Section: global position
        self._section(hud, 0.172, 'GLOBAL POSITION')
        self.lat_txt = self._row(hud, 0.122, 'LATITUDE', size=9.5)
        self.lon_txt = self._row(hud, 0.078, 'LONGITUDE', size=9.5)
        self.amsl_txt = self._row(hud, 0.034, 'ALT AMSL', size=9.5)

    @staticmethod
    def _section(hud, y, title):
        hud.text(0.075, y, title, fontsize=7.0, color=DIM, weight='bold',
                 va='center', ha='left', zorder=2)

    @staticmethod
    def _divider(hud, y):
        hud.plot([0.075, 0.925], [y, y], color=BORDER, lw=0.8, zorder=1)

    @staticmethod
    def _row(hud, y, label, size=11.5, color=TEXT, weight='normal', mono=True):
        hud.text(0.075, y, label, fontsize=7.2, color=MUTED, weight='bold',
                 va='center', ha='left', zorder=2)
        return hud.text(0.925, y, DASH, fontsize=size, color=color, weight=weight,
                        va='center', ha='right', zorder=2,
                        family='DejaVu Sans Mono' if mono else 'DejaVu Sans')

    # -- per-frame refresh -------------------------------------------------
    def update(self):
        s = self.t.snapshot()
        self._last_snapshot = s
        now = s['now']
        fresh = s['has_local'] and (now - s['local_stamp']) <= LINK_TIMEOUT_S
        status_fresh = s['has_status'] and (now - s['status_stamp']) <= 5.0

        self._update_link(s, fresh)
        self._update_pill(s, fresh, status_fresh, now)
        self._update_readouts(s, fresh)
        self._update_map(s, fresh)
        self._update_altitude(s, fresh)

    def _update_link(self, s, fresh):
        if fresh:
            self.link_txt.set_text(
                f'\u25cf LIVE   {s["local_hz"]:.1f} Hz   {TOPIC_LOCAL}')
            self.link_txt.set_color(GOOD)
        elif s['has_local']:
            self.link_txt.set_text('\u25cb NO TELEMETRY  \-  link lost, waiting for PX4')
            self.link_txt.set_color(WARN)
        else:
            self.link_txt.set_text('\u25cb WAITING FOR TELEMETRY  \-  is the PX4 bridge up?')
            self.link_txt.set_color(WARN)

    def _update_pill(self, s, fresh, status_fresh, now):
        if not fresh:
            if s['has_local']:
                text, bg, fg, dot = 'NO LINK', '#3d3115', WARN, WARN
            else:
                text, bg, fg, dot = 'AWAITING LINK', PILL_OFF, '#cbd5e1', DIM
            dot_alpha = 1.0
        elif not status_fresh:
            text, bg, fg, dot = 'LINK UP', PILL_OFF, '#cbd5e1', DIM
            dot_alpha = 1.0
        elif s['armed']:
            text, bg, fg, dot = 'ARMED', ARMED_BG, '#ffffff', '#ffffff'
            dot_alpha = 0.35 + 0.65 * (0.5 + 0.5 * math.sin(now * 2.0 * math.pi * 0.8))
        else:
            text, bg, fg, dot = 'DISARMED', PILL_OFF, '#d7e0ee', '#7f93b0'
            dot_alpha = 1.0
        self.pill.set_facecolor(bg)
        self.pill_txt.set_text(text)
        self.pill_txt.set_color(fg)
        self.pill_dot.set_color(dot)
        self.pill_dot.set_alpha(dot_alpha)

    def _update_readouts(self, s, fresh):
        if fresh and s['xy_valid']:
            alt = -s['z']
            self.alt_txt.set_text(f'{sf(alt)} m')
            self.x_txt.set_text(f'{sf(s["x"])} m')
            self.y_txt.set_text(f'{sf(s["y"])} m')
            self.z_txt.set_text(f'{sf(s["z"])} m')
            speed = math.sqrt(s['vx'] ** 2 + s['vy'] ** 2 + s['vz'] ** 2)
            self.speed_txt.set_text(f'{speed:.2f} m/s')
            self.vx_txt.set_text(f'{sf(s["vx"])} m/s')
            self.vy_txt.set_text(f'{sf(s["vy"])} m/s')
            self.vz_txt.set_text(f'{sf(s["vz"])} m/s')
        else:
            for txt in (self.alt_txt, self.x_txt, self.y_txt, self.z_txt,
                        self.speed_txt, self.vx_txt, self.vy_txt, self.vz_txt):
                txt.set_text(DASH)

        self.mode_txt.set_text(
            NAV_STATES.get(s['nav_state'], f'STATE {s["nav_state"]}')
            if (fresh and s['has_status']) else DASH)

        if s['has_global'] and fresh:
            self.lat_txt.set_text(f'{s["lat"]:.7f}\u00b0')
            self.lon_txt.set_text(f'{s["lon"]:.7f}\u00b0')
            self.amsl_txt.set_text(f'{s["alt_amsl"]:.1f} m')
        else:
            for txt in (self.lat_txt, self.lon_txt, self.amsl_txt):
                txt.set_text(DASH)

    def _update_map(self, s, fresh):
        trail = s['trail'] if fresh else []

        # Build trail segments + altitude colouring; remember first/last point.
        segments, alts = [], []
        prev = None
        first = None
        last = None
        for p in trail:
            if p is None:
                prev = None
                continue
            if first is None:
                first = p
            if prev is not None and (p[1] != prev[1] or p[2] != prev[2]):
                segments.append([(prev[1], prev[2]), (p[1], p[2])])
                alts.append(p[3])
            prev = p
            last = p

        self.trail_lc.set_segments(segments)
        if alts:
            top = max(0.8, max(alts))
            self.trail_lc.set_array(alts)
            self.trail_lc.set_clim(0.0, top)
        self.trail_lc.set_visible(bool(segments))

        if first is not None:
            self.start_mk.set_data([first[1]], [first[2]])
            self.start_mk.set_visible(True)
        else:
            self.start_mk.set_visible(False)

        if last is not None:
            east, north, alt = last[1], last[2], last[3]
            x_now, y_now = s['x'], s['y']

            # Pan the viewport only when the drone approaches an edge.
            half_y = self._span / 2.0
            half_x = half_y * self._map_aspect()
            pad = 0.9
            if north > self._cx + half_y - pad:
                self._cx = north - half_y + pad
            elif north < self._cx - half_y + pad:
                self._cx = north + half_y - pad
            if east > self._cy + half_x - pad:
                self._cy = east - half_x + pad
            elif east < self._cy - half_x + pad:
                self._cy = east + half_x - pad
            self._apply_limits()

            self.drone_halo.set_data([east], [north])
            self.drone_mk.set_data([east], [north])
            # PX4 heading: 0 = North, positive clockwise; marker rotates CCW.
            self.drone_mk.set_marker((3, 0, -math.degrees(s['heading'])))
            self.drone_halo.set_visible(True)
            self.drone_mk.set_visible(True)

            self.cross_v.set_xdata([east, east])
            self.cross_h.set_ydata([north, north])
            self.cross_v.set_visible(True)
            self.cross_h.set_visible(True)

            self.pt_tag.xy = (east, north)
            self.pt_tag.set_text(f'X {sf(x_now)}   Y {sf(y_now)}')
            self.pt_tag.set_visible(True)
            hdg = (math.degrees(s['heading']) + 360.0) % 360.0
            self.hdg_txt.set_text(f'HDG {hdg:05.1f}\u00b0   ALT {alt:.2f} m')
        else:
            self.drone_halo.set_visible(False)
            self.drone_mk.set_visible(False)
            self.cross_v.set_visible(False)
            self.cross_h.set_visible(False)
            self.pt_tag.set_visible(False)
            self.hdg_txt.set_text('')

        if fresh and s['xy_valid']:
            self.map_msg.set_text('')
            self.map_msg.set_visible(False)
        elif fresh:
            self.map_msg.set_text('WAITING FOR POSITION\nEKF2 is still converging')
            self.map_msg.set_visible(True)
        elif s['has_local']:
            self.map_msg.set_text('NO TELEMETRY\nwaiting for PX4 bridge \- is MicroXRCEAgent running?')
            self.map_msg.set_visible(True)
        else:
            self.map_msg.set_text('WAITING FOR TELEMETRY\nstart PX4 SITL, then the MicroXRCEAgent bridge')
            self.map_msg.set_visible(True)

    def _update_altitude(self, s, fresh):
        hist = s['alt_hist'] if fresh else []
        if hist:
            t0 = hist[0][0]
            xs = [p[0] - t0 for p in hist]
            ys = [p[1] for p in hist]
            self.alt_line.set_data(xs, ys)
            self.alt_glow.set_data(xs, ys)
            self.alt_head.set_data([xs[-1]], [ys[-1]])
            t_now = xs[-1]
            window = float(self.args.alt_window)
            self.ax_alt.set_xlim(max(0.0, t_now - window), max(window, t_now + 0.2))
            lo, hi = min(ys), max(ys)
            if hi - lo < 1.6:
                mid = (hi + lo) / 2.0
                lo, hi = mid - 0.8, mid + 0.8
            else:
                lo, hi = lo - 0.4, hi + 0.4
            self.ax_alt.set_ylim(lo, hi)
            self.alt_val.set_text(f'{ys[-1]:.2f} m')
        else:
            self.alt_line.set_data([], [])
            self.alt_glow.set_data([], [])
            self.alt_head.set_data([], [])
            self.alt_val.set_text('')


class Runner:
    """Drives DashboardView for a fixed duration and/or saves snapshots."""

    def __init__(self, fig, view, args, plt):
        self.fig = fig
        self.view = view
        self.args = args
        self.plt = plt
        self.start = time.monotonic()
        self.frames = 0
        self.snap_taken = False
        self.done = False

    def _save(self):
        self.fig.savefig(self.args.snapshot, dpi=self.fig.dpi, facecolor=BG)

    def tick(self):
        self.view.update()
        self.frames += 1
        elapsed = time.monotonic() - self.start
        if (self.args.snapshot and self.args.snapshot_at is not None
                and not self.snap_taken and elapsed >= self.args.snapshot_at):
            self.snap_taken = True
            self._save()
        if self.args.duration is not None and elapsed >= self.args.duration:
            self.finish()

    def finish(self):
        if self.done:
            return
        self.done = True
        if self.args.snapshot and not self.snap_taken:
            self.snap_taken = True
            self._save()
        elapsed = max(1e-6, time.monotonic() - self.start)
        print(f'[dashboard] rendered {self.frames} frames in {elapsed:.1f} s '
              f'({self.frames / elapsed:.1f} fps)', flush=True)
        self.plt.close(self.fig)


def _spin(node):
    try:
        rclpy.spin(node)
    except (ExternalShutdownException, KeyboardInterrupt):
        pass


def build_parser():
    p = argparse.ArgumentParser(
        prog='dashboard',
        description='Live PX4 SITL drone position tracking dashboard (Matplotlib).')
    p.add_argument('--headless', action='store_true',
                   help='render without a window (Agg backend); saves --snapshot and exits after --duration')
    p.add_argument('--duration', type=float, default=None,
                   help='exit automatically after N seconds')
    p.add_argument('--snapshot', metavar='PNG', default=None,
                   help='save the rendered dashboard to a PNG file')
    p.add_argument('--snapshot-at', type=float, default=None, metavar='SEC',
                   help='take the snapshot SEC seconds after start instead of at exit')
    p.add_argument('--rate', type=float, default=15.0, help='refresh rate in Hz (default 15)')
    p.add_argument('--alt-window', type=float, default=60.0,
                   help='altitude chart time window in seconds (default 60)')
    p.add_argument('--trail-window', type=float, default=120.0,
                   help='seconds of flight path kept on the map (default 120)')
    p.add_argument('--min-span', type=float, default=10.0,
                   help='initial map size in metres across (default 10)')
    return p


def main(argv=None):
    argv = sys.argv if argv is None else argv
    parser = build_parser()
    args, _ros_extra = parser.parse_known_args(argv[1:])

    if args.headless and args.duration is None:
        args.duration = 15.0

    if args.headless:
        os.environ['MPLBACKEND'] = 'Agg'
    elif not (os.environ.get('DISPLAY') or os.environ.get('WAYLAND_DISPLAY')):
        print('[dashboard] no display found - re-run with --headless (or open the ROS 2 terminal)',
              file=sys.stderr)
        return 1
    else:
        os.environ.setdefault('MPLBACKEND', 'TkAgg')

    import warnings

    # Harmless side-effect of Ubuntu's apt matplotlib coexisting with the newer pip one.
    warnings.filterwarnings('ignore', message='Unable to import Axes3D',
                            category=UserWarning)
    import matplotlib
    matplotlib.use(os.environ['MPLBACKEND'], force=True)
    import matplotlib.pyplot as plt

    rclpy.init(args=argv)
    telemetry = Telemetry(args.trail_window, args.alt_window)
    node = DashboardNode(telemetry)
    spin_thread = threading.Thread(target=_spin, args=(node,), daemon=True)
    spin_thread.start()

    fig = plt.figure(figsize=(12.8, 7.6), dpi=100, facecolor=BG)
    view = DashboardView(fig, telemetry, args, plt)
    runner = Runner(fig, view, args, plt)

    exit_code = 0
    try:
        if args.headless:
            interval = 1.0 / args.rate
            while not runner.done:
                t_frame = time.monotonic()
                runner.tick()
                fig.canvas.draw()
                time.sleep(max(0.0, interval - (time.monotonic() - t_frame)))
        else:
            try:
                fig.canvas.manager.set_window_title('Drone Position Tracker \- PX4 SITL')
            except Exception:
                pass
            from matplotlib.animation import FuncAnimation

            def _anim_tick(_frame):
                runner.tick()
                return []

            interval_ms = int(1000.0 / args.rate)
            anim = FuncAnimation(fig, _anim_tick, interval=interval_ms, cache_frame_data=False)
            plt.show()
            if anim.event_source is not None:
                anim.event_source.stop()
            runner.finish()
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.destroy_node()
        except Exception:
            pass
        if rclpy.ok():
            rclpy.shutdown()
        spin_thread.join(timeout=2.0)
    return exit_code


if __name__ == '__main__':
    sys.exit(main())
