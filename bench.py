#!/usr/bin/env python3
"""Native MuJoCo bench for the 4WD Arduino buggy (skid steer).

Robot: 4WD Arduino buggy converted from its STEP CAD to STL.
World: a market aisle scaled 0.35x to fit the 25.7 cm buggy.

Run with the controller (Filament renderer + pygame window):
    uv run python bench.py

Scripted demo:
    uv run python bench.py --demo

Headless check:
    uv run python bench.py --headless --demo

ESP32-S3 link (optional): --udp HOST[:PORT] sends one seven-byte datagram
for every encoder tick crossed by a wheel. Bytes 0-3 are the global
big-endian uint32 sequence; byte 4 is pack type 0x01; byte 5 is the wheel ID
(0=FL, 1=FR, 2=RL, 3=RR); byte 6 is signed direction (+1 or -1).
The same socket receives 29-byte type-0x03 odometry reports from the ESP32.
The default is 440 counts per wheel revolution.

The same --udp link also sends two simulated sensor streams, each with its
own sequence counter:
  type 0x04  Yahboom 6-axis IMU: raw, quaternion and Euler frames at 25 Hz
  type 0x05  T-mini Plus lidar: 4000 samples/s at 6 Hz, 39-point packets
See sensor_udp.py for the byte layouts and sensor_sim.py for the models.
"""
import argparse
import math
import os
import sys
import threading
import time
import traceback
from dataclasses import dataclass

from encoder_udp import UdpEventSender
from sensor_sim import ImuSimulator, LidarSimulator, emit_sensor_events

os.environ.setdefault("PYGAME_HIDE_SUPPORT_PROMPT", "1")

import mujoco
import numpy as np

# Bench encoder resolution for the kit: 11 PPR * 40:1 gearbox * 1x decode.
COUNTS_PER_WHEEL_REV = 440.0
WHEEL_REV2HZ = COUNTS_PER_WHEEL_REV / (2.0 * math.pi)

# Official CAD dimensions.
WHEEL_RADIUS = 0.0336
TRACK = 0.1252
ROOT_BODY = "chassis"
MAX_WHEEL_RAD_S = 30.0  # rated L-type 520 wheel speed: 300 rpm = 31.4 rad/s
DEFAULT_SPEED_MAX = 0.60
DEFAULT_YAW_MAX = 1.80

# Torque speed-loop gains for the four wheel motors (Nm, Nm per rad/s).
KP_TORQUE = 0.035
TAU_MAX = 0.06

WHEEL_DEFS = [
    # label, hinge joint, motor actuator, wheel body
    ("FL", "front_left_joint", "front_left_motor", "front_left_wheel"),
    ("FR", "front_right_joint", "front_right_motor", "front_right_wheel"),
    ("RL", "rear_left_joint", "rear_left_motor", "rear_left_wheel"),
    ("RR", "rear_right_joint", "rear_right_motor", "rear_right_wheel"),
]


def nid(model, objtype, name):
    i = int(mujoco.mj_name2id(model, objtype, name))
    if i < 0:
        raise ValueError(f"missing {name}")
    return i


@dataclass
class Wheel:
    label: str
    rotate_joint: int
    rotate_dof: int
    rotate_qpos: int
    motor_act: int
    cx: float
    cy: float


def build_wheels(model, data):
    wheels = []
    for label, joint, motor, body in WHEEL_DEFS:
        jid = nid(model, mujoco.mjtObj.mjOBJ_JOINT, joint)
        aid = nid(model, mujoco.mjtObj.mjOBJ_ACTUATOR, motor)
        bid = nid(model, mujoco.mjtObj.mjOBJ_BODY, body)
        p = data.xpos[bid]
        wheels.append(
            Wheel(
                label=label,
                rotate_joint=jid,
                rotate_dof=int(model.jnt_dofadr[jid]),
                rotate_qpos=int(model.jnt_qposadr[jid]),
                motor_act=aid,
                cx=float(p[0]),
                cy=float(p[1]),
            )
        )
    return wheels


class Bank:
    def __init__(self, model, data, wheels):
        self.model = model
        self.data = data
        self.wheels = wheels

    def apply(self, vx, omega):
        """Arcade skid-steer: forward speed vx (m/s), yaw rate omega (rad/s CCW)."""
        m, d = self.model, self.data
        left = (vx - omega * (TRACK / 2.0)) / WHEEL_RADIUS
        right = (vx + omega * (TRACK / 2.0)) / WHEEL_RADIUS
        left = float(np.clip(left, -MAX_WHEEL_RAD_S, MAX_WHEEL_RAD_S))
        right = float(np.clip(right, -MAX_WHEEL_RAD_S, MAX_WHEEL_RAD_S))
        for w in self.wheels:
            target = left if w.label in ("FL", "RL") else right
            qv = float(d.qvel[w.rotate_dof])
            tau = float(np.clip(KP_TORQUE * (target - qv), -TAU_MAX, TAU_MAX))
            d.ctrl[w.motor_act] = tau

    def telemetry(self):
        d = self.data
        rows = []
        for w in self.wheels:
            qv = float(d.qvel[w.rotate_dof])
            freq = abs(qv) * WHEEL_REV2HZ
            direction = 1 if qv > 0.02 else (-1 if qv < -0.02 else 0)
            rows.append((w.label, qv, freq, direction))
        return rows


class Pad:
    """Hot-plugging SDL joystick / Xbox controller reader."""

    def __init__(self, left_axis, right_axis, deadzone):
        self.left_axis = left_axis
        self.right_axis = right_axis
        self.deadzone = deadzone
        self.pg = None
        self.js = None
        self.next_scan = 0.0
        try:
            import pygame

            self.pg = pygame
            pygame.joystick.init()
        except Exception as e:
            print(f"[pad] pygame unavailable: {e}")

    def _scan(self, now):
        if self.pg is None or now < self.next_scan:
            return
        self.next_scan = now + 1.0
        try:
            self.pg.joystick.quit()
            self.pg.joystick.init()
            if self.pg.joystick.get_count() > 0:
                js = self.pg.joystick.Joystick(0)
                js.init()
                self.js = js
                print(
                    f"[pad] connected: {js.get_name()} axes={js.get_numaxes()} buttons={js.get_numbuttons()}",
                    flush=True,
                )
            else:
                self.js = None
        except Exception as e:
            self.js = None
            print(f"[pad] scan failed: {e}")

    def read(self, now):
        if self.pg is None:
            return 0.0, 0.0
        if self.js is None or not self.js.get_init():
            self._scan(now)
        if self.js is None:
            return 0.0, 0.0
        try:
            self.pg.event.pump()
            n = self.js.get_numaxes()
            left_y = self.js.get_axis(self.left_axis) if self.left_axis < n else 0.0
            right_x = self.js.get_axis(self.right_axis) if self.right_axis < n else 0.0
        except Exception:
            self.js = None
            return 0.0, 0.0

        def dz(v):
            if abs(v) < self.deadzone:
                return 0.0
            sign = 1.0 if v > 0 else -1.0
            return sign * (abs(v) - self.deadzone) / (1.0 - self.deadzone)

        return dz(-left_y), dz(right_x)  # forward, turn-right


def limit_demo_command(cmd, speed_max, yaw_max):
    """Scale a demo command while preserving the default demo behavior."""
    if cmd is None:
        return None
    return (
        cmd[0] * speed_max / DEFAULT_SPEED_MAX,
        cmd[1] * yaw_max / DEFAULT_YAW_MAX,
    )


def demo_command(t):
    """Scripted motion schedule (seconds since reset)."""
    if t < 0.6:
        return 0.0, 0.0
    if t < 2.1:
        return 0.40, 0.0              # straight forward
    if t < 3.7:
        return 0.15, 0.90             # left arc
    if t < 5.5:
        return 0.0, -2.00             # spin right in place
    if t < 7.3:
        return 0.22, -0.90            # right arc
    if t < 8.1:
        return 0.0, 0.0
    return None


def yaw_of(data, root_id):
    mat = data.xmat[root_id].reshape(3, 3)
    return math.atan2(mat[1, 0], mat[0, 0])


class FilamentViewer:
    """MuJoCo Filament renderer into an RGB buffer, shown in a pygame window."""

    def __init__(self, model, data, width, height, shadows=True, reflections=True):
        import pygame
        from mujoco import mjrf
        from mujoco.rendering.filament import renderer as fil_renderer
        from mujoco.rendering.filament.model_scene import ModelScene

        self.pg = pygame
        self.mjrf = mjrf
        self.fil_renderer = fil_renderer
        self.model = model
        self.data = data
        self.root = nid(model, mujoco.mjtObj.mjOBJ_BODY, ROOT_BODY)
        self.shadows = shadows
        self.reflections = reflections

        pygame.init()
        pygame.display.set_caption("4WD ARDUINO BUGGY - MuJoCo Filament")
        self.width = max(320, int(width))
        self.height = max(200, int(height))
        self.screen = pygame.display.set_mode(
            (self.width, self.height), pygame.RESIZABLE
        )
        self.font = pygame.font.Font(None, 24)
        self.font_small = pygame.font.Font(None, 21)

        self.ctx = mjrf.Context(
            mjrf.ContextConfig(graphics_api=mjrf.GraphicsApi.GRAPHICS_API_OPENGL)
        )
        self.renderer = fil_renderer.Renderer(self.ctx)
        self.model_scene = ModelScene(self.ctx, model, scene=self.renderer.scene("bench"))

        self.cam = mujoco.MjvCamera()
        self.cam.type = mujoco.mjtCamera.mjCAMERA_FREE
        self._reset_camera()
        self.dragging = False
        self.buf = None
        self.frame_surface = None
        self.top_panel = None
        self.bottom_panel = None
        self.hud_next = 0.0
        self.net_text = ""
        self._resize(self.width, self.height)
        print(
            f"[viewer] Filament {self.width}x{self.height}  shadows={shadows}  reflections={reflections}",
            flush=True,
        )

    def _reset_camera(self):
        self.cam.distance = 0.68
        self.cam.azimuth = 22.0
        self.cam.elevation = -13.0

    def _resize(self, width, height):
        self.width = max(320, int(width))
        self.height = max(200, int(height))
        self.buf = np.empty((self.height, self.width, 3), dtype=np.uint8)
        self.frame_surface = self.pg.image.frombuffer(
            self.buf, (self.width, self.height), "RGB"
        )
        self.top_panel = None
        self.bottom_panel = None
        self.hud_next = 0.0
        self.renderer.target(
            "frame", self.buf, pixel_format=self.mjrf.PixelFormat.PIXEL_FORMAT_RGB8
        )

    def poll(self):
        pg = self.pg
        for e in pg.event.get():
            if e.type == pg.QUIT:
                return False
            if e.type == pg.KEYDOWN:
                if e.key == pg.K_ESCAPE:
                    return False
                if e.key == pg.K_r:
                    self._reset_camera()
            elif e.type == pg.VIDEORESIZE:
                self.screen = pg.display.set_mode(
                    (max(320, e.w), max(200, e.h)), pg.RESIZABLE
                )
                self._resize(e.w, e.h)
            elif e.type == pg.MOUSEBUTTONDOWN:
                if e.button == 1:
                    self.dragging = True
                elif e.button == 4:
                    self.cam.distance = float(np.clip(self.cam.distance * 0.9, 0.22, 4.0))
                elif e.button == 5:
                    self.cam.distance = float(np.clip(self.cam.distance * 1.1, 0.22, 4.0))
            elif e.type == pg.MOUSEBUTTONUP and e.button == 1:
                self.dragging = False
            elif e.type == pg.MOUSEMOTION and self.dragging:
                dx, dy = e.rel
                self.cam.azimuth -= dx * 0.25
                self.cam.elevation = float(np.clip(self.cam.elevation + dy * 0.25, -85.0, 5.0))
            elif e.type == pg.MOUSEWHEEL:
                factor = 0.9 if e.y > 0 else 1.1
                self.cam.distance = float(np.clip(self.cam.distance * factor, 0.22, 4.0))
        return True

    def drive_keys(self):
        """WASD keyboard drive input: returns (forward, turn-right) in [-1, 1]."""
        k = self.pg.key.get_pressed()
        fwd = float(bool(k[self.pg.K_w])) - float(bool(k[self.pg.K_s]))
        turn = float(bool(k[self.pg.K_d])) - float(bool(k[self.pg.K_a]))
        return fwd, turn

    def _panel(self, lines, font):
        pg = self.pg
        rendered = [font.render(t, True, (240, 240, 235)) for t in lines]
        w = max(t.get_width() for t in rendered) + 20
        h = sum(t.get_height() for t in rendered) + 10
        panel = pg.Surface((w, h), pg.SRCALPHA)
        panel.fill((0, 0, 0, 125))
        y = 5
        for t in rendered:
            panel.blit(t, (10, y))
            y += t.get_height()
        return panel

    def _rebuild_hud(self, cmd, physics_pose, odom_pose, fps_text):
        px, py, pyaw = physics_pose
        phys_txt = (
            f"physics map   x={px:+.3f} m  y={py:+.3f} m  "
            f"heading={math.degrees(pyaw):+.1f} deg"
        )
        if odom_pose is None:
            odom_txt = "odom    base  waiting for ESP32 odometry"
        else:
            ox, oy, oyaw = odom_pose
            odom_txt = (
                f"odom    base  x={ox:+.3f} m  y={oy:+.3f} m  "
                f"heading={math.degrees(oyaw):+.1f} deg"
            )
        self.top_panel = self._panel(
            [
                "4WD ARDUINO BUGGY  |  W/S fwd/back, A/D turn  |  L-stick/R-stick",
                f"cmd vx={cmd[0]:+.2f} m/s  yaw={cmd[1]:+.2f} rad/s",
                phys_txt,
                odom_txt,
            ],
            self.font,
        )
        status = f"{fps_text}  |  Filament"
        if self.net_text:
            status += f"  |  {self.net_text}"
        self.bottom_panel = self._panel(
            [f"{status}  |  drag mouse orbit, wheel zoom, R reset, Esc quit"],
            self.font_small,
        )

    def render(self, cmd, physics_pose, odom_pose, fps_text=""):
        p = self.data.xpos[self.root]
        self.cam.lookat[:] = [p[0], p[1], 0.06]
        self.model_scene.update(self.data)
        glcam = mujoco.mjv_camera2GLCamera(self.model, self.data, self.cam)
        view = self.fil_renderer.View(
            scene="bench",
            target="frame",
            camera=glcam,
            shadows=self.shadows,
            reflections=self.reflections,
            skybox=True,
            haze=True,
        )
        self.renderer.render([view])

        now = time.monotonic()
        if self.top_panel is None or now >= self.hud_next:
            self._rebuild_hud(cmd, physics_pose, odom_pose, fps_text)
            self.hud_next = now + 0.08
        self.screen.blit(self.frame_surface, (0, 0))
        self.screen.blit(self.top_panel, (10, 10))
        self.screen.blit(
            self.bottom_panel,
            (10, max(10, self.height - self.bottom_panel.get_height() - 10)),
        )
        self.pg.display.flip()

    def close(self):
        try:
            self.ctx.flush()
        except Exception:
            pass
        self.pg.quit()


def wheel_angles(wheels, data):
    """Return the current absolute hinge angles in FL, FR, RL, RR order."""
    return [float(data.qpos[w.rotate_qpos]) for w in wheels]


def emit_encoder_events(sender, wheels, data):
    """Send every tick crossed during the latest physics step."""
    if sender is not None:
        sender.emit(wheel_angles(wheels, data))


def print_odom_summary(udp_sender):
    odom = udp_sender.odometry
    print(
        f"[odom] received={odom.received} lost={odom.lost} "
        f"duplicates={odom.duplicates} out_of_order={odom.out_of_order} "
        f"invalid={odom.invalid} restarts={odom.restarts}"
    )
    if odom.report is not None:
        r = odom.report
        print(
            f"[odom] last seq={r.sequence} x={r.x_m:+.3f} m "
            f"y={r.y_m:+.3f} m heading={math.degrees(r.heading_rad):+.1f} deg "
            f"esp32_next_seq={r.next_sequence} esp32_lost={r.lost_packets} "
            f"esp32_duplicates={r.duplicate_packets}"
        )


def print_sensor_summary(udp_sender, imu_sim, lidar_sim):
    if imu_sim is not None:
        print(
            f"[udp] imu: cycles={imu_sim.cycles} frames={imu_sim.frames} "
            f"sent={udp_sender.imu_sent} errors={udp_sender.imu_errors} "
            f"next_sequence={udp_sender.imu_sequence}"
        )
    if lidar_sim is not None:
        print(
            f"[udp] lidar: laps={lidar_sim.laps} samples={lidar_sim.samples} "
            f"packets={lidar_sim.packets} sent={udp_sender.lidar_sent} "
            f"errors={udp_sender.lidar_errors} next_sequence={udp_sender.lidar_sequence}"
        )


class CommandState:
    """Thread-safe manual drive command shared with the physics worker."""

    def __init__(self):
        self._lock = threading.Lock()
        self._value = (0.0, 0.0)

    def set(self, value):
        with self._lock:
            self._value = value

    def get(self):
        with self._lock:
            return self._value


@dataclass(frozen=True)
class PhysicsSnapshot:
    data: object
    telemetry: list
    command: tuple[float, float]
    physics_pose: tuple[float, float, float]
    sim_time: float
    max_qv: float
    finished: bool
    error: str | None


class PhysicsWorker:
    """Own MuJoCo physics and UDP while the main thread renders snapshots."""

    def __init__(
        self,
        model,
        data,
        bank,
        wheels,
        udp_sender,
        command_state,
        demo,
        speed_max,
        yaw_max,
        duration=None,
        imu_sim=None,
        lidar_sim=None,
    ):
        self.model = model
        self.data = data
        self.bank = bank
        self.wheels = wheels
        self.udp_sender = udp_sender
        self.imu_sim = imu_sim
        self.lidar_sim = lidar_sim
        self.command_state = command_state
        self.demo = demo
        self.speed_max = speed_max
        self.yaw_max = yaw_max
        self.duration = duration
        self.root = nid(model, mujoco.mjtObj.mjOBJ_BODY, ROOT_BODY)
        self._lock = threading.RLock()
        self._stop = threading.Event()
        self._finished = threading.Event()
        self._command = (0.0, 0.0)
        self._telemetry = bank.telemetry()
        self._physics_pose = self._read_physics_pose()
        self._max_qv = 0.0
        self._error = None
        self._lag_reported = False
        self._thread = threading.Thread(target=self._run, name="mujoco-physics", daemon=True)

    def _read_physics_pose(self):
        p = self.data.xpos[self.root]
        return float(p[0]), float(p[1]), yaw_of(self.data, self.root)

    def start(self):
        self._thread.start()

    def wait(self, timeout=None):
        return self._finished.wait(timeout)

    def stop(self):
        self._stop.set()
        self._thread.join(timeout=3.0)
        if self._thread.is_alive():
            print("[physics] worker did not stop within 3 seconds", flush=True)

    def snapshot(self):
        """Return a privately owned MjData copy for one rendered frame."""
        with self._lock:
            snapshot_data = mujoco.MjData(self.model)
            mujoco.mj_copyData(snapshot_data, self.model, self.data)
            return PhysicsSnapshot(
                data=snapshot_data,
                telemetry=self._telemetry,
                command=self._command,
                physics_pose=self._physics_pose,
                sim_time=float(self.data.time),
                max_qv=self._max_qv,
                finished=self._finished.is_set(),
                error=self._error,
            )

    def _run(self):
        timestep = float(self.model.opt.timestep)
        next_step = time.monotonic()
        try:
            while not self._stop.is_set():
                with self._lock:
                    if self.duration is not None and float(self.data.time) >= self.duration:
                        break
                    if self.demo:
                        command = limit_demo_command(
                            demo_command(float(self.data.time)),
                            self.speed_max,
                            self.yaw_max,
                        )
                    else:
                        command = self.command_state.get()
                    if command is None:
                        break
                    self._command = command
                    self.bank.apply(*command)
                    mujoco.mj_step(self.model, self.data)
                    angles = wheel_angles(self.wheels, self.data)
                    self._telemetry = self.bank.telemetry()
                    for _, qv, _, _ in self._telemetry:
                        self._max_qv = max(self._max_qv, abs(qv))
                    self._physics_pose = self._read_physics_pose()

                # Only this worker touches the UDP sender. The renderer can
                # copy the next snapshot while these nonblocking sends run.
                if self.udp_sender is not None:
                    self.udp_sender.emit(angles)
                    emit_sensor_events(
                        self.udp_sender,
                        self.imu_sim,
                        self.lidar_sim,
                        self.model,
                        self.data,
                        timestep,
                    )

                next_step += timestep
                delay = next_step - time.monotonic()
                if delay > 0:
                    self._stop.wait(delay)
                else:
                    # Do not create a catch-up UDP burst after a slow frame.
                    # Heavy load slows simulated time instead of changing the
                    # per-step demo command history.
                    next_step = time.monotonic()
                    if not self._lag_reported and delay < -0.05:
                        self._lag_reported = True
                        print("[physics] load is behind real time; catch-up bursts disabled", flush=True)
        except BaseException:
            self._error = traceback.format_exc()
        finally:
            self._finished.set()
            if self.udp_sender is not None:
                self.udp_sender.close()


def main(argv=None):
    ap = argparse.ArgumentParser(description="4WD Arduino buggy MuJoCo bench")
    ap.add_argument("--model", default="assets/buggy_4wd/bench.xml")
    ap.add_argument("--demo", action="store_true", help="auto-drive a scripted sequence")
    ap.add_argument("--headless", action="store_true", help="no viewer window")
    ap.add_argument(
        "--real-time",
        action="store_true",
        help="pace headless physics against wall-clock time (useful with UDP)",
    )
    ap.add_argument("--width", type=int, default=1280, help="Filament window width")
    ap.add_argument("--height", type=int, default=720, help="Filament window height")
    ap.add_argument("--no-shadows", action="store_true", help="disable Filament shadows")
    ap.add_argument("--no-reflections", action="store_true", help="disable Filament reflections")
    ap.add_argument(
        "--fps-limit",
        type=float,
        default=0.0,
        help="Filament frame cap (0 = uncapped)",
    )
    ap.add_argument("--duration", type=float, default=None, help="stop after this many seconds")
    ap.add_argument("--speed-max", type=float, default=DEFAULT_SPEED_MAX, help="max linear speed m/s")
    ap.add_argument("--yaw-max", type=float, default=DEFAULT_YAW_MAX, help="max yaw rate rad/s")
    ap.add_argument("--left-axis", type=int, default=1, help="joystick axis for left stick Y")
    ap.add_argument("--right-axis", type=int, default=2, help="joystick axis for right stick X")
    ap.add_argument("--deadzone", type=float, default=0.12)
    ap.add_argument("--flip-left", action="store_true")
    ap.add_argument("--flip-right", action="store_true")
    ap.add_argument(
        "--udp",
        default="",
        metavar="HOST[:PORT]",
        help="send encoder ticks, IMU frames, and lidar packets (default port 5005)",
    )
    ap.add_argument(
        "--counts-per-rev",
        type=float,
        default=COUNTS_PER_WHEEL_REV,
        help="encoder ticks per wheel revolution (default 440)",
    )
    ap.add_argument(
        "--no-imu",
        action="store_true",
        help="do not send the simulated IMU stream over UDP",
    )
    ap.add_argument(
        "--no-lidar",
        action="store_true",
        help="do not send the simulated lidar stream over UDP",
    )
    ap.add_argument(
        "--lidar-dropout",
        type=float,
        default=LidarSimulator.DROPOUT,
        help="probability of a no-return lidar sample (default 0.25)",
    )
    args = ap.parse_args(argv)
    if not 0.0 <= args.lidar_dropout <= 1.0:
        ap.error("--lidar-dropout must be between 0 and 1")

    model = mujoco.MjModel.from_xml_path(args.model)
    data = mujoco.MjData(model)
    mujoco.mj_resetData(model, data)
    mujoco.mj_forward(model, data)

    wheels = build_wheels(model, data)
    bank = Bank(model, data, wheels)
    root = nid(model, mujoco.mjtObj.mjOBJ_BODY, ROOT_BODY)

    print(f"[sim] model={args.model} nq={model.nq} nv={model.nv} nu={model.nu} dt={model.opt.timestep}")
    print("[sim] wheels: " + ", ".join(f"{w.label}({w.cx:+.3f},{w.cy:+.3f})" for w in wheels))
    if args.demo:
        print("[sim] demo: forward -> left arc -> spin right -> right arc")
    else:
        print("[sim] controls: W/S fwd/back, A/D turn, mouse drag orbit, wheel zoom; Xbox: left stick Y / right stick X")

    pad = None
    if not args.headless and not args.demo:
        pad = Pad(args.left_axis, args.right_axis, args.deadzone)

    udp_sender = None
    imu_sim = None
    lidar_sim = None
    if args.udp:
        try:
            udp_sender = UdpEventSender(args.udp, args.counts_per_rev)
            udp_sender.reset(wheel_angles(wheels, data))
        except OSError as error:
            print(f"[udp] disabled: {error}", flush=True)
    if udp_sender is not None:
        if not args.no_imu:
            imu_sim = ImuSimulator(model)
            imu_sim.reset(data)
        if not args.no_lidar:
            lidar_sim = LidarSimulator(model, dropout=args.lidar_dropout)
        print(
            "[sim] sensors: "
            + ("IMU @ imu_site" if imu_sim is not None else "IMU off")
            + " | "
            + (
                f"lidar @ lidar_site (dropout {args.lidar_dropout:.2f})"
                if lidar_sim is not None
                else "lidar off"
            )
        )
    max_qv = 0.0

    if args.headless:
        real_time_start = time.monotonic()
        headless_step = 0
        while True:
            t = float(data.time)
            if args.demo:
                cmd = limit_demo_command(demo_command(t), args.speed_max, args.yaw_max)
                if cmd is None:
                    break
            else:
                cmd = (0.0, 0.0)
            if args.duration is not None and t >= args.duration:
                break
            bank.apply(*cmd)
            mujoco.mj_step(model, data)
            emit_encoder_events(udp_sender, wheels, data)
            emit_sensor_events(
                udp_sender,
                imu_sim,
                lidar_sim,
                model,
                data,
                model.opt.timestep,
            )
            if udp_sender is not None and headless_step % 10 == 0:
                udp_sender.poll_odometry()
            headless_step += 1
            for _, qv, _, _ in bank.telemetry():
                max_qv = max(max_qv, abs(qv))
            if args.real_time:
                delay = real_time_start + float(data.time) - time.monotonic()
                if delay > 0:
                    time.sleep(delay)
        telem = bank.telemetry()
        yaw = yaw_of(data, root)
        p = data.xpos[root]
        print(f"[demo] sim time {data.time:.2f}s  root pos=({p[0]:.3f}, {p[1]:.3f}, {p[2]:.3f})  yaw={yaw:.2f} rad")
        print("[demo] encoder: " + "  ".join(f"{lbl} {freq:.0f}Hz dir{dir:+d}" for lbl, _, freq, dir in telem))
        print(f"[demo] max |wheel rad/s| = {max_qv:.2f}  -> max enc = {max_qv * WHEEL_REV2HZ:.0f} Hz")
        if udp_sender is not None:
            print(
                f"[udp] generated={udp_sender.generated} sent={udp_sender.sent} "
                f"errors={udp_sender.errors} next_sequence={udp_sender.sequence}"
            )
            print_odom_summary(udp_sender)
            print_sensor_summary(udp_sender, imu_sim, lidar_sim)
            udp_sender.close()
        return 0

    # The renderer gets its own MjData. The worker owns the live physics data.
    render_data = mujoco.MjData(model)
    mujoco.mj_resetData(model, render_data)
    mujoco.mj_forward(model, render_data)
    fv = FilamentViewer(
        model,
        render_data,
        args.width,
        args.height,
        shadows=not args.no_shadows,
        reflections=not args.no_reflections,
    )
    if udp_sender is not None and udp_sender.enabled:
        address = udp_sender.address
        fv.net_text = f"UDP ticks+sensors -> {address[0]}:{address[1]}"

    command_state = CommandState()
    worker = PhysicsWorker(
        model,
        data,
        bank,
        wheels,
        udp_sender,
        command_state,
        demo=args.demo,
        speed_max=args.speed_max,
        yaw_max=args.yaw_max,
        duration=args.duration,
        imu_sim=imu_sim,
        lidar_sim=lidar_sim,
    )
    worker.start()
    exit_code = 0
    frames = 0
    fps_t0 = time.monotonic()
    fps_text = ""
    loop_t0 = time.monotonic()
    loop_frames = 0
    limit = args.fps_limit if args.fps_limit > 0 else 0.0
    try:
        while True:
            if not fv.poll():
                break
            now = time.monotonic()
            if not args.demo:
                kf, kt = fv.drive_keys()
                pf, pt = pad.read(now) if pad is not None else (0.0, 0.0)
                fwd = kf if kf != 0.0 else pf
                turn = kt if kt != 0.0 else pt
                if args.flip_left:
                    fwd = -fwd
                if args.flip_right:
                    turn = -turn
                command_state.set((fwd * args.speed_max, -turn * args.yaw_max))

            snapshot = worker.snapshot()
            # Only the main thread reads this private snapshot. The worker
            # never writes a buffer after handing it to the renderer.
            fv.data = snapshot.data
            if snapshot.error is not None:
                print(f"[physics] worker failed:\n{snapshot.error}", file=sys.stderr)
                exit_code = 1
                break
            odom_report = None
            if udp_sender is not None:
                udp_sender.poll_odometry()
                odom_report = udp_sender.odometry.report
            odom_pose = (
                (odom_report.x_m, odom_report.y_m, odom_report.heading_rad)
                if odom_report is not None
                else None
            )
            fv.render(
                snapshot.command,
                snapshot.physics_pose,
                odom_pose,
                fps_text,
            )
            loop_frames += 1
            frames += 1
            fnow = time.monotonic()
            if fnow - fps_t0 > 0.5:
                fps_text = f"{frames / (fnow - fps_t0):.0f} fps"
                frames = 0
                fps_t0 = fnow
            if snapshot.finished:
                break
            if limit > 0:
                elapsed = time.monotonic() - now
                if elapsed < 1.0 / limit:
                    time.sleep(1.0 / limit - elapsed)
    finally:
        worker.stop()
        final = worker.snapshot()
        fv.close()
        p = final.data.xpos[root]
        yaw = yaw_of(final.data, root)
        print(f"[bench] done  sim time {final.sim_time:.2f}s  pos=({p[0]:.3f},{p[1]:.3f})  yaw={yaw:.2f}")
        print(f"[bench] max enc = {final.max_qv * WHEEL_REV2HZ:.0f} Hz")
        if loop_frames:
            avg = loop_frames / max(time.monotonic() - loop_t0, 1e-9)
            print(f"[bench] Filament average = {avg:.1f} fps  ({1000.0 / avg:.1f} ms/frame)")
        if udp_sender is not None:
            print(
                f"[udp] generated={udp_sender.generated} sent={udp_sender.sent} "
                f"errors={udp_sender.errors} next_sequence={udp_sender.sequence}"
            )
            print_odom_summary(udp_sender)
            print_sensor_summary(udp_sender, imu_sim, lidar_sim)
    return exit_code


if __name__ == "__main__":
    sys.exit(main())
