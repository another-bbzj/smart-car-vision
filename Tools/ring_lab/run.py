#!/usr/bin/env python3
"""Closed-loop PVC roundabout simulation runner (Section 1 & Section 6).

Executes the REAL project vision algorithm (via persistent WSL C++17 OpenCV adapter)
and the REAL STM32F407 C99 control stack (Proto_Vision + Track_Fsm + Task_Fsm + Pid)
with strict separation from ground-truth map/pose/gates.
"""
from __future__ import annotations

import argparse
import csv
import ctypes
import json
import math
import os
import struct
import subprocess
import sys
import time
import zlib
from collections import deque
from concurrent.futures import ProcessPoolExecutor
from dataclasses import dataclass, replace
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(Path(__file__).resolve().parent))
import judge

TRACK_RADIUS_M = 0.0325
TRACK_WIDTH_M = 0.173
ENCODER_CPR = 440.0
MPS_PER_RPM = 2.0 * math.pi * TRACK_RADIUS_M / 60.0
RPM_PER_MPS = 1.0 / MPS_PER_RPM
K_METERS_PER_PIXEL = 0.45 / 192.0

RING_STATE_NAMES = {
    0: "RING_NONE",
    1: "LEFT_BEGIN",
    2: "RIGHT_BEGIN",
    3: "LEFT_IN",
    4: "RIGHT_IN",
    5: "LEFT_RUNNING",
    6: "RIGHT_RUNNING",
    7: "LEFT_OUT",
    8: "RIGHT_OUT",
    9: "LEFT_END",
    10: "RIGHT_END",
}

CSV_COLUMNS = [
    "target_rpm", "left_rpm", "right_rpm", "pwm_l", "pwm_r",
    "run_id", "frame_id", "image_us", "rx_us", "seq",
    "phase_before", "phase_after", "reason", "side", "route_source",
    "measured", "memory_ms", "memory_m", "yaw_source", "yaw_deg",
    "odom_m", "speed_mps", "k_pp", "k_final", "wire_k",
    "mask", "element", "omega_ref", "omega_gyro", "pwm_sat",
]


def _win_to_wsl(path: Path) -> str:
    p = path.resolve()
    s = str(p).replace("\\", "/")
    if len(s) >= 2 and s[1] == ":":
        return f"/mnt/{s[0].lower()}{s[2:]}"
    return s


# ---------------------------------------------------------------------------
# Exact camera model derived directly from project UndistInverseMapW/H.txt
# ---------------------------------------------------------------------------
class CalibratedPvcCamera:
    """Renders 640x480 BGR images whose pixels invert identically via UndistInverseMapW/H."""

    def __init__(self, vehicle_x: float = 315.0, vehicle_y: float = 510.0):
        cache_path = ROOT / "build" / "ring" / "lut_cache.npz"
        if cache_path.exists():
            data = np.load(cache_path)
            w_map = data["W"]
            h_map = data["H"]
        else:
            w_map = self._load_lut(ROOT / "vision_inspection" / "vision" / "calibration" / "UndistInverseMapW.txt")
            h_map = self._load_lut(ROOT / "vision_inspection" / "vision" / "calibration" / "UndistInverseMapH.txt")
            cache_path.parent.mkdir(parents=True, exist_ok=True)
            np.savez_compressed(cache_path, W=w_map, H=h_map)

        self.vehicle_x = float(vehicle_x)
        self.vehicle_y = float(vehicle_y)
        self.forward_m = ((self.vehicle_y - h_map) * K_METERS_PER_PIXEL).astype(np.float32)
        self.right_m = ((w_map - self.vehicle_x) * K_METERS_PER_PIXEL).astype(np.float32)
        self.valid_lut = np.isfinite(self.forward_m) & np.isfinite(self.right_m) & (self.forward_m > 0.01) & (self.forward_m < 3.2)
        self.bg_bgr = np.array([142, 74, 25], dtype=np.uint8)
        self.project = None
        if os.getenv("RING_CAMERA_LIB"):
            self.project = ctypes.CDLL(os.environ["RING_CAMERA_LIB"]).project_bgr
            self.project.argtypes = [ctypes.c_void_p]*4 + [ctypes.c_int]*2 + [ctypes.c_float]*5 + [ctypes.c_void_p]
            self.project.restype = None

    @staticmethod
    def _load_lut(path: Path) -> np.ndarray:
        txt = path.read_text(encoding="utf-8", errors="ignore")
        body = txt[txt.find("{") + 1 : txt.rfind("}")]
        vals = np.fromstring(body.replace("{", "").replace("}", ""), sep=",", dtype=np.float32)
        return vals.reshape(480, 640)

    def render_bgr(
        self,
        track_bgr: np.ndarray,
        ppm: float,
        x: float,
        y: float,
        yaw: float,
        brightness: float = 1.0,
        noise_std: float = 0.0,
        rng: Optional[np.random.Generator] = None,
        all_blue: bool = False,
    ) -> np.ndarray:
        if all_blue:
            out = np.empty((480, 640, 3), dtype=np.uint8)
            out[:, :] = self.bg_bgr
            return out

        c = np.float32(math.cos(yaw))
        s = np.float32(math.sin(yaw))
        if self.project and brightness == 1.0 and not noise_std:
            if track_bgr.dtype != np.uint8 or not track_bgr.flags.c_contiguous or track_bgr.shape[2:] != (3,):
                raise ValueError("Expected contiguous uint8 BGR")
            if any(a.shape != (480,640) or not a.flags.c_contiguous
                   for a in (self.forward_m, self.right_m, self.valid_lut)):
                raise ValueError("Unexpected camera LUT")
            out = np.empty((480,640,3), dtype=np.uint8)
            self.project(self.forward_m.ctypes.data, self.right_m.ctypes.data,
                         self.valid_lut.ctypes.data, track_bgr.ctypes.data, track_bgr.shape[1],
                         track_bgr.shape[0], ppm, x, y, c, s, out.ctypes.data)
            return out
        wx = np.float32(x) + c * self.forward_m - s * self.right_m
        wy = np.float32(y) + s * self.forward_m + c * self.right_m
        u = wx * np.float32(ppm)
        v = wy * np.float32(ppm)
        rows, cols = track_bgr.shape[:2]
        valid = self.valid_lut & (u >= 0) & (v >= 0) & (u < cols - 1) & (v < rows - 1)
        iu = np.clip(np.rint(u).astype(np.int32), 0, cols - 1)
        iv = np.clip(np.rint(v).astype(np.int32), 0, rows - 1)
        out = track_bgr[iv, iu].copy()
        out[~valid] = self.bg_bgr
        if brightness != 1.0:
            out = np.clip(out.astype(np.float32) * brightness, 0, 255).astype(np.uint8)
        if noise_std > 0.0 and rng is not None:
            noise = rng.normal(0.0, noise_std, out.shape).astype(np.float32)
            out = np.clip(out.astype(np.float32) + noise, 0, 255).astype(np.uint8)
        return np.ascontiguousarray(out)


# ---------------------------------------------------------------------------
# C99 Controller ctypes bindings (REAL Proto_Vision + Track_Fsm + Task_Fsm)
# ---------------------------------------------------------------------------
class RingCtrlStepOut(ctypes.Structure):
    _fields_ = [
        ("target_rpm", ctypes.c_float),
        ("turn_pwm", ctypes.c_float),
        ("pwm_left", ctypes.c_float),
        ("pwm_right", ctypes.c_float),
        ("omega_ref", ctypes.c_float),
        ("omega_gyro", ctypes.c_float),
        ("speed_cmd", ctypes.c_float),
        ("yaw_rad", ctypes.c_float),
        ("odom_m", ctypes.c_float),
        ("curve_cmd", ctypes.c_float),
        ("v_meas_mps", ctypes.c_float),
        ("accepted_frames", ctypes.c_uint32),
        ("rejected_frames", ctypes.c_uint32),
        ("bad_frames", ctypes.c_uint32),
        ("last_seq", ctypes.c_uint16),
        ("lookahead_px", ctypes.c_uint16),
        ("ring_lookahead_px", ctypes.c_uint16),
        ("phase", ctypes.c_uint8),
        ("ring_active", ctypes.c_uint8),
        ("pwm_sat", ctypes.c_uint8),
        ("curve_estimated", ctypes.c_uint8),
        ("have_obs", ctypes.c_uint8),
        ("obs_element", ctypes.c_uint8),
        ("last_reject", ctypes.c_uint8),
        ("motion_epoch", ctypes.c_uint8),
        ("car_state", ctypes.c_uint8),
        ("fault", ctypes.c_uint8),
        ("ring_failsafe", ctypes.c_uint8),
    ]


class ChassisController:
    def __init__(self, dll_path: Path):
        self.lib = ctypes.CDLL(str(dll_path))
        self.lib.ring_ctrl_reset.argtypes = [
            ctypes.c_float, ctypes.c_float, ctypes.c_uint8,
            ctypes.c_uint16, ctypes.c_uint16, ctypes.c_uint8,
        ]
        self.lib.ring_ctrl_set_curve_slow.argtypes = [ctypes.c_uint8]
        self.lib.ring_ctrl_feed_bytes.argtypes = [
            ctypes.POINTER(ctypes.c_uint8), ctypes.c_uint32, ctypes.c_uint32,
        ]
        self.lib.ring_ctrl_start_race.restype = ctypes.c_int
        self.lib.ring_ctrl_step.argtypes = [
            ctypes.c_float, ctypes.c_float, ctypes.c_int32, ctypes.c_int32,
            ctypes.c_float, ctypes.c_float, ctypes.c_uint8, ctypes.c_uint8,
            ctypes.c_uint32, ctypes.POINTER(RingCtrlStepOut),
        ]
        self.lib.ring_ctrl_encode_status.argtypes = [
            ctypes.c_uint32, ctypes.POINTER(ctypes.c_uint8), ctypes.c_uint16,
        ]
        self.lib.ring_ctrl_encode_status.restype = ctypes.c_uint16
        self._status_buf = (ctypes.c_uint8 * 128)()

    def reset(
        self,
        cruise_rpm: float,
        ring_rpm: float,
        lap: int = 1,
        lookahead_px: int = 130,
        ring_lookahead_px: int = 95,
        pure_stanley: bool = False,
        curve_slow: bool = True,
    ) -> None:
        self.lib.ring_ctrl_reset(
            float(cruise_rpm), float(ring_rpm), int(lap),
            int(lookahead_px), int(ring_lookahead_px), 1 if pure_stanley else 0,
        )
        self.lib.ring_ctrl_set_curve_slow(1 if curve_slow else 0)

    def feed_bytes(self, data: bytes, now_ms: int) -> None:
        if not data:
            return
        arr = (ctypes.c_uint8 * len(data)).from_buffer_copy(data)
        self.lib.ring_ctrl_feed_bytes(arr, len(data), int(now_ms))

    def start_race(self) -> bool:
        return bool(self.lib.ring_ctrl_start_race())

    def step(
        self,
        dl_m: float,
        dr_m: float,
        enc_dl: int,
        enc_dr: int,
        dt_s: float,
        gyro_rad_s: float,
        gyro_ok: bool,
        stationary: bool,
        now_ms: int,
    ) -> RingCtrlStepOut:
        out = RingCtrlStepOut()
        self.lib.ring_ctrl_step(
            float(dl_m), float(dr_m), int(enc_dl), int(enc_dr),
            float(dt_s), float(gyro_rad_s), 1 if gyro_ok else 0,
            1 if stationary else 0, int(now_ms), ctypes.byref(out),
        )
        return out

    def encode_status(self, now_ms: int) -> bytes:
        n = self.lib.ring_ctrl_encode_status(int(now_ms), self._status_buf, 128)
        return bytes(self._status_buf[:n])


# ---------------------------------------------------------------------------
# Persistent WSL C++17 Vision Adapter client
# ---------------------------------------------------------------------------
CMD_RESET = 1
CMD_FRAME = 2
CMD_OPEN_VIDEO = 3
CMD_CLOSE_VIDEO = 4
CMD_SAVE_LAST_PNG = 5
CMD_ENCODE_HELLO = 6
CMD_STATUS = 7
CMD_QUIT = 99

RESET_FMT = "<ffffBBBBBBBBffff"
FRAME_REQ_FMT = "<qfffffIHHBBBB"
FRAME_RESP_FMT = "<BBbBBBBBhhHHfffffI32s16s32s48s"
FRAME_RESP_SIZE = struct.calcsize(FRAME_RESP_FMT)


class VisionAdapterClient:
    def __init__(self, adapter_path: Path):
        if os.name == "nt":
            cmd = ["wsl", _win_to_wsl(adapter_path)]
        else:
            cmd = [str(adapter_path)]
        self.proc = subprocess.Popen(
            cmd,
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            bufsize=0,
        )

    def _read_exact(self, n: int) -> bytes:
        buf = bytearray()
        assert self.proc.stdout is not None
        while len(buf) < n:
            chunk = self.proc.stdout.read(n - len(buf))
            if not chunk:
                err = self.proc.stderr.read().decode("utf-8", errors="ignore") if self.proc.stderr else ""
                raise RuntimeError(f"Vision adapter exited unexpectedly: {err}")
            buf.extend(chunk)
        return bytes(buf)

    def _write_exact(self, data: bytes) -> None:
        assert self.proc.stdin is not None
        pending = memoryview(data)
        while pending:
            n = self.proc.stdin.write(pending)
            if not n:
                raise BrokenPipeError("vision adapter stopped reading")
            pending = pending[n:]
        self.proc.stdin.flush()

    def reset(
        self,
        vehicle_x: float = 315.0,
        vehicle_y: float = 510.0,
        lookahead_px: float = 130.0,
        ring_lookahead_px: float = 95.0,
        enable_mpc: bool = True,
        single_edge_trusted: bool = True,
        single_edge_arc_extend: bool = True,
        publish_curvature: bool = True,
        publish_elements: bool = True,
        publish_pose: bool = True,
        allow_aligned_zero_exit: bool = False,
        render_diagnostics: bool = False,
        entry_lead_ms: float = 65.0,
        bezier_handle_ratio: float = 0.34,
        exit_handoff_m: float = 0.20,
    ) -> None:
        pkt = struct.pack(
            "<I" + RESET_FMT[1:],
            CMD_RESET,
            float(vehicle_x), float(vehicle_y),
            float(lookahead_px), float(ring_lookahead_px),
            int(enable_mpc), int(single_edge_trusted), int(single_edge_arc_extend),
            int(publish_curvature), int(publish_elements), int(publish_pose),
            int(allow_aligned_zero_exit), int(render_diagnostics),
            float(entry_lead_ms), float(bezier_handle_ratio), float(exit_handoff_m), 0.0,
        )
        self._write_exact(pkt)
        ok = struct.unpack("<I", self._read_exact(4))[0]
        assert ok == 1

    def encode_hello(self, session: int) -> bytes:
        self._write_exact(struct.pack("<II", CMD_ENCODE_HELLO, int(session)))
        hlen = struct.unpack("<I", self._read_exact(4))[0]
        return self._read_exact(hlen)

    def push_status(self, rx_us: int, status_bytes: bytes) -> bool:
        if not status_bytes:
            return False
        self._write_exact(struct.pack("<IqI", CMD_STATUS, int(rx_us), len(status_bytes)) + status_bytes)
        ok = struct.unpack("<I", self._read_exact(4))[0]
        return ok == 1

    def open_video(self, fps: float, raw_path: Optional[Path], overlay_path: Optional[Path]) -> None:
        rp = (_win_to_wsl(raw_path) if (os.name == "nt" and raw_path) else (str(raw_path) if raw_path else "")).encode("utf-8")
        op = (_win_to_wsl(overlay_path) if (os.name == "nt" and overlay_path) else (str(overlay_path) if overlay_path else "")).encode("utf-8")
        self._write_exact(struct.pack("<IfII", CMD_OPEN_VIDEO, float(fps), len(rp), len(op)) + rp + op)
        ok = struct.unpack("<I", self._read_exact(4))[0]
        assert ok == 1

    def close_video(self) -> None:
        self._write_exact(struct.pack("<I", CMD_CLOSE_VIDEO))
        ok = struct.unpack("<I", self._read_exact(4))[0]
        assert ok == 1

    def save_last_png(self, raw_path: Optional[Path], overlay_path: Optional[Path]) -> None:
        rp = (_win_to_wsl(raw_path) if (os.name == "nt" and raw_path) else (str(raw_path) if raw_path else "")).encode("utf-8")
        op = (_win_to_wsl(overlay_path) if (os.name == "nt" and overlay_path) else (str(overlay_path) if overlay_path else "")).encode("utf-8")
        self._write_exact(struct.pack("<III", CMD_SAVE_LAST_PNG, len(rp), len(op)) + rp + op)
        ok = struct.unpack("<I", self._read_exact(4))[0]
        assert ok == 1

    def process_frame(
        self,
        bgr: np.ndarray,
        image_us: int,
        dt_sec: float,
        speed_mps: float,
        speed_known: bool,
        gyro_rad_s: float,
        gyro_valid: bool,
        lookahead_px: float,
        ring_lookahead_px: float,
        session: int,
        seq: int,
        proc_age_ms: int,
        record_video: bool = False,
    ) -> Dict[str, Any]:
        hdr = struct.pack(
            "<I" + FRAME_REQ_FMT[1:],
            CMD_FRAME,
            int(image_us),
            float(dt_sec),
            float(speed_mps),
            float(gyro_rad_s),
            float(lookahead_px),
            float(ring_lookahead_px),
            int(session),
            int(seq) & 0xFFFF,
            int(proc_age_ms) & 0xFFFF,
            1 if speed_known else 0,
            1 if gyro_valid else 0,
            1 if record_video else 0,
            int(os.getenv("RING_PACK_FRAMES") == "1"),
        )
        if os.getenv("RING_PACK_FRAMES") == "1":
            packed = zlib.compress(bgr, 1)
            self._write_exact(hdr + struct.pack("<I", len(packed)) + packed)
        else:
            self._write_exact(hdr + bgr.tobytes())
        raw = self._read_exact(FRAME_RESP_SIZE)
        vals = struct.unpack(FRAME_RESP_FMT, raw)
        wire_len = vals[17]
        return {
            "phase_before": vals[0],
            "phase_after": vals[1],
            "ring_side": vals[2],
            "measured": vals[3],
            "seed_found": vals[4],
            "single_edge": vals[5],
            "mpc_active": vals[6],
            "element": vals[7],
            "valid_mask": vals[8],
            "wire_k_milli": vals[9],
            "left_pts": vals[10],
            "right_pts": vals[11],
            "k_pp": vals[12],
            "k_final": vals[13],
            "memory_ms": vals[14],
            "memory_m": vals[15],
            "accum_yaw_deg": vals[16],
            "route_source": vals[18].split(b"\x00", 1)[0].decode("utf-8", errors="ignore"),
            "yaw_source": vals[19].split(b"\x00", 1)[0].decode("utf-8", errors="ignore"),
            "reject_reason": vals[20].split(b"\x00", 1)[0].decode("utf-8", errors="ignore"),
            "wire_bytes": vals[21][:wire_len],
        }

    def close(self) -> None:
        if self.proc.poll() is None:
            try:
                self._write_exact(struct.pack("<I", CMD_QUIT))
                self._read_exact(4)
            except Exception:
                pass
            self.proc.wait(timeout=3)


# ---------------------------------------------------------------------------
# Differential-drive & Kinematic vehicle plants
# ---------------------------------------------------------------------------
class DiffDrivePlant:
    """Differential-drive motor + wheel + encoder + friction plant calibrated to Pid.h."""

    def __init__(
        self,
        x: float,
        y: float,
        yaw: float,
        init_speed_mps: float = 0.0,
        mu: float = 0.85,
        motor_tau_s: float = 0.032,
        act_delay_s: float = 0.008,
        gyro_noise_std: float = 0.015,
    ):
        self.x = float(x)
        self.y = float(y)
        self.yaw = float(yaw)  # world y-down: right-turn positive!
        init_rpm = init_speed_mps * RPM_PER_MPS
        self.rpm_l = init_rpm
        self.rpm_r = init_rpm
        self.mu = float(mu)
        self.motor_tau_s = float(motor_tau_s)
        self.act_delay_s = float(act_delay_s)
        self.gyro_noise_std = float(gyro_noise_std)
        self.time_s = 0.0
        self.pwm_queue: deque = deque()
        self.applied_pwm = (0.0, 0.0)
        self.enc_rem_l = 0.0
        self.enc_rem_r = 0.0
        self.omega_left_pos = 0.0
        self.slipping = False

    @staticmethod
    def _pwm_to_ss_rpm(pwm: float, dead_run: float, kv: float) -> float:
        ap = abs(pwm)
        if ap <= dead_run:
            return 0.0
        rpm = (ap - dead_run) / kv
        return math.copysign(min(rpm, 950.0), pwm)

    def step(
        self,
        pwm_l: float,
        pwm_r: float,
        dt: float,
        rng: np.random.Generator,
    ) -> Tuple[float, float, int, int, float, float]:
        """Advance 5ms plant tick. Returns (dl_m, dr_m, enc_dl, enc_dr, gyro_left_pos, speed_mps)."""
        self.pwm_queue.append((self.time_s + self.act_delay_s, float(pwm_l), float(pwm_r)))
        sub_n = 5
        h = dt / sub_n
        dl_total = 0.0
        dr_total = 0.0
        omega_sum = 0.0
        self.slipping = False

        for _ in range(sub_n):
            while self.pwm_queue and self.pwm_queue[0][0] <= self.time_s + 1e-9:
                _, pl, pr = self.pwm_queue.popleft()
                self.applied_pwm = (pl, pr)

            target_l = self._pwm_to_ss_rpm(self.applied_pwm[0], 200.0, 10.98)
            target_r = self._pwm_to_ss_rpm(self.applied_pwm[1], 247.0, 10.93)
            alpha = 1.0 - math.exp(-h / self.motor_tau_s)
            # Limit wheel longitudinal acceleration to realistic tire grip (~4.5 m/s^2 accel, ~6.0 m/s^2 brake)
            max_drpm_acc = (4.5 * RPM_PER_MPS) * h
            max_drpm_brk = (6.0 * RPM_PER_MPS) * h

            for attr, targ in (("rpm_l", target_l), ("rpm_r", target_r)):
                cur = getattr(self, attr)
                delta = (targ - cur) * alpha
                lim = max_drpm_acc if (delta * cur >= 0 and abs(targ) > abs(cur)) else max_drpm_brk
                delta = max(-lim, min(lim, delta))
                setattr(self, attr, cur + delta)

            vl = self.rpm_l * MPS_PER_RPM
            vr = self.rpm_r * MPS_PER_RPM
            v = 0.5 * (vl + vr)
            omega_lp = (vr - vl) / TRACK_WIDTH_M  # LEFT-POSITIVE (matches F407!)

            # Lateral friction limit (tire slip reduces actual yaw rate vs wheel diff)
            lat_cap = self.mu * 9.81
            if abs(v * omega_lp) > lat_cap and abs(v) > 0.15:
                self.slipping = True
                omega_actual_lp = math.copysign(lat_cap / abs(v), omega_lp)
            else:
                omega_actual_lp = omega_lp

            # World coordinate integration (y-down -> right-turn is +yaw = -omega_lp)
            dyaw_world = -omega_actual_lp * h
            mid_yaw = self.yaw + 0.5 * dyaw_world
            self.x += v * math.cos(mid_yaw) * h
            self.y += v * math.sin(mid_yaw) * h
            self.yaw += dyaw_world

            dl_total += vl * h
            dr_total += vr * h
            omega_sum += omega_actual_lp
            self.time_s += h

        self.omega_left_pos = omega_sum / sub_n
        ticks_per_m = ENCODER_CPR / (2.0 * math.pi * TRACK_RADIUS_M)
        raw_l = dl_total * ticks_per_m + self.enc_rem_l
        raw_r = dr_total * ticks_per_m + self.enc_rem_r
        enc_dl = int(round(raw_l))
        enc_dr = int(round(raw_r))
        self.enc_rem_l = raw_l - enc_dl
        self.enc_rem_r = raw_r - enc_dr
        dl_meas = enc_dl / ticks_per_m
        dr_meas = enc_dr / ticks_per_m

        gyro_meas = self.omega_left_pos + float(rng.normal(0.0, self.gyro_noise_std))
        v_now = 0.5 * (self.rpm_l + self.rpm_r) * MPS_PER_RPM
        return dl_meas, dr_meas, enc_dl, enc_dr, gyro_meas, v_now


class KinematicPlant:
    """Wrapper around vision_track_lab/vehicle_dynamics.py for Section 1 comparison."""

    def __init__(self, lab_dir: Path, x: float, y: float, yaw: float, init_speed_mps: float = 0.0):
        sys.path.insert(0, str(lab_dir))
        from vehicle_dynamics import DynamicsConfig, VehicleDynamics
        cfg = DynamicsConfig(wheelbase=0.1625, steering_delay=0.012, steering_tau=0.032, steering_max=0.62)
        self.dyn = VehicleDynamics(cfg)
        self.dyn.speed = float(init_speed_mps)
        self.x = float(x)
        self.y = float(y)
        self.yaw = float(yaw)
        self.enc_rem_l = 0.0
        self.enc_rem_r = 0.0

    def step(
        self,
        speed_cmd: float,
        omega_ref_left_pos: float,
        dt: float,
        rng: np.random.Generator,
    ) -> Tuple[float, float, int, int, float, float]:
        # VehicleDynamics uses right-positive yaw rate in y-down world
        v_avg, yaw_rate_world, _ = self.dyn.step(max(0.0, speed_cmd), -omega_ref_left_pos, dt)
        dx, dy, dtheta = self.dyn.local_delta
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        self.x += c * dx - s * dy
        self.y += s * dx + c * dy
        self.yaw += dtheta
        omega_lp = -yaw_rate_world
        vl = v_avg - 0.5 * TRACK_WIDTH_M * omega_lp
        vr = v_avg + 0.5 * TRACK_WIDTH_M * omega_lp
        ticks_per_m = ENCODER_CPR / (2.0 * math.pi * TRACK_RADIUS_M)
        raw_l = vl * dt * ticks_per_m + self.enc_rem_l
        raw_r = vr * dt * ticks_per_m + self.enc_rem_r
        enc_dl = int(round(raw_l))
        enc_dr = int(round(raw_r))
        self.enc_rem_l = raw_l - enc_dl
        self.enc_rem_r = raw_r - enc_dr
        return enc_dl / ticks_per_m, enc_dr / ticks_per_m, enc_dl, enc_dr, omega_lp + float(rng.normal(0.0, 0.01)), v_avg


# ---------------------------------------------------------------------------
# Map & scenario loader
# ---------------------------------------------------------------------------
class MapCache:
    def __init__(self, lab_dir: Path):
        self.lab_dir = lab_dir
        sys.path.insert(0, str(lab_dir))
        self._tracks: Dict[str, Tuple[np.ndarray, np.ndarray, float]] = {}

    def get(self, kind: str, name: str, mirror_y: bool = False) -> Tuple[np.ndarray, np.ndarray, float]:
        key = f"{kind}:{name}:{mirror_y}"
        if key in self._tracks:
            return self._tracks[key]
        if kind == "scenario":
            from track_scenarios import Track
            t = Track(name)
            rgb = t.rgb
            mask = t.road_mask
            ppm = float(t.ppm)
        elif kind == "h21":
            from map_world import WorldMap
            m = WorldMap.load(self.lab_dir / "maps" / "h21_imported.json")
            rgb = m.rgb
            mask = m.road_mask
            ppm = float(m.ppm)
        else:
            raise ValueError(f"Unknown map kind: {kind}")

        if mirror_y:
            rgb = np.ascontiguousarray(rgb[::-1, :, :])
            mask = np.ascontiguousarray(mask[::-1, :])
        bgr = np.ascontiguousarray(rgb[:, :, ::-1])
        self._tracks[key] = (bgr, mask, ppm)
        return self._tracks[key]


# ---------------------------------------------------------------------------
# Single closed-loop episode execution
# ---------------------------------------------------------------------------
@dataclass
class CaseSpec:
    run_id: str
    scenario_key: str
    kind: str
    map_name: str
    mirror_y: bool
    is_ring: bool
    side: int
    spawn: Tuple[float, float, float]
    cruise_mps: float
    ring_mps: float
    lat_offset_m: float
    yaw_offset_deg: float
    fps: float
    delay_ms: float
    max_sim_s: float
    dropout_tag: str = "none"
    dropout_time_s: float = -1.0
    dropout_frames: int = 0
    dropout_mode: str = "skip"  # skip | blue | serial_stale
    mu: float = 0.85
    seed: int = 1213


def run_episode(
    case: CaseSpec,
    adapter: VisionAdapterClient,
    ctrl: ChassisController,
    cam: CalibratedPvcCamera,
    maps: MapCache,
    physics_mode: str = "diff",
    ablation: str = "baseline",
    enable_mpc: bool = True,
    profile: Optional[Dict[str, Any]] = None,
    record_dir: Optional[Path] = None,
    write_frame_csv: Optional[Path] = None,
    use_status_v5: bool = True,
) -> Dict[str, Any]:
    rng = np.random.default_rng(case.seed)
    bgr_map, road_mask, ppm = maps.get(case.kind, case.map_name, case.mirror_y)
    gates = judge.build_scenario_gates(case.scenario_key) if case.is_ring else None
    fp = judge.default_footprint(ppm)

    # Apply lateral offset (to vehicle's right in y-down world) & yaw offset
    sx, sy, syaw = case.spawn
    nx_r, ny_r = -math.sin(syaw), math.cos(syaw)
    x0 = sx + nx_r * case.lat_offset_m
    y0 = sy + ny_r * case.lat_offset_m
    yaw0 = syaw + math.radians(case.yaw_offset_deg)

    # Check if start pose is already off-road (important for stress tests)
    dt_map = judge._get_dist_map(road_mask, ppm)
    start_ok, _, _ = judge._check_body_and_clearance(
        x0, y0, yaw0, road_mask, dt_map, ppm, 0.14, 0.105, 0.0865
    )

    p_cfg = profile or {}
    la_px = float(p_cfg.get("lookahead_px", 130.0))
    ring_la_px = float(p_cfg.get("ring_lookahead_px", 95.0))
    entry_lead_ms = float(p_cfg.get("entry_lead_ms", 65.0))
    bezier_ratio = float(p_cfg.get("bezier_handle_ratio", 0.34))
    exit_handoff_m = float(p_cfg.get("exit_handoff_m", 0.20))

    use_ablation_a = ablation in ("A", "AB")
    use_ablation_b = (ablation in ("B", "AB")) or use_status_v5

    adapter.reset(
        vehicle_x=315.0,
        vehicle_y=510.0,
        lookahead_px=la_px,
        ring_lookahead_px=ring_la_px,
        enable_mpc=enable_mpc,
        single_edge_trusted=True,
        single_edge_arc_extend=True,
        publish_curvature=True,
        publish_elements=True,
        publish_pose=True,
        allow_aligned_zero_exit=use_ablation_b,
        render_diagnostics=(record_dir is not None),
        entry_lead_ms=entry_lead_ms,
        bezier_handle_ratio=bezier_ratio,
        exit_handoff_m=exit_handoff_m,
    )

    raw_mp4 = (record_dir / f"{case.run_id}_raw.mp4") if record_dir else None
    ov_mp4 = (record_dir / f"{case.run_id}_overlay.mp4") if record_dir else None
    if record_dir is not None:
        record_dir.mkdir(parents=True, exist_ok=True)
        adapter.open_video(case.fps, raw_mp4, ov_mp4)

    cruise_rpm = p_cfg.get("cruise_rpm", case.cruise_mps * RPM_PER_MPS)
    ring_rpm = p_cfg.get("ring_rpm", case.ring_mps * RPM_PER_MPS)
    ctrl.reset(
        cruise_rpm=cruise_rpm,
        ring_rpm=ring_rpm,
        lap=1,
        lookahead_px=int(round(la_px)),
        ring_lookahead_px=int(round(ring_la_px)),
        pure_stanley=False,
        curve_slow=True,
    )

    gains = p_cfg.get("pid_speed_yaw")
    menu = (ctypes.c_float * 11)()
    if gains is not None:
        if len(gains) != 6:
            raise ValueError("pid_speed_yaw needs speed P/I/D followed by yaw P/I/D")
        menu[:6] = gains
    if hasattr(ctrl.lib, "ring_ctrl_gains"):
        if not ctrl.lib.ring_ctrl_gains(menu, int(gains is not None)):
            raise ValueError("Rejected simulation menu settings")
        if gains is not None and not np.allclose(menu[:9], list(gains)+list(gains[3:]), atol=.0051):
            raise ValueError("PID readback mismatch")
    elif gains is not None:
        raise RuntimeError("Rebuild controller with ring_ctrl_gains before overriding PID")

    # Real HELLO handshake while CAR_STOP
    session = 0x12130001 + (case.seed & 0xFFFF)
    hello_bytes = adapter.encode_hello(session)
    ctrl.feed_bytes(hello_bytes, 0)
    assert ctrl.start_race(), "Car_StartRace failed"

    if physics_mode == "diff":
        plant = DiffDrivePlant(x0, y0, yaw0, init_speed_mps=case.cruise_mps, mu=case.mu)
    else:
        plant = KinematicPlant(maps.lab_dir, x0, y0, yaw0, init_speed_mps=case.cruise_mps)

    dt_ctrl = 0.005  # 5 ms = 200 Hz F407 PIT
    frame_period_s = 1.0 / case.fps
    total_delay_s = case.delay_ms * 0.001
    proc_delay_s = min(0.025, total_delay_s * 0.55)
    uart_delay_s = max(0.004, total_delay_s - proc_delay_s)

    next_cam_s = 0.0
    in_flight_pkts: deque = deque()     # (deliver_s, wire_bytes, frame_log_idx)
    in_flight_status: deque = deque()   # (deliver_s, status_bytes)
    status_transit_s = (62.0 * 10.0) / 115200.0  # exact 115200 8N1 62B transit ≈ 5.382 ms
    status_feedback = {
        "speed_mps": case.cruise_mps,
        "speed_known": True,
        "yaw_rad": 0.0,
        "odom_m": 0.0,
        "lookahead_px": la_px,
        "ring_lookahead_px": ring_la_px,
    }
    prev_cam_yaw_f407: Optional[float] = None

    # Push initial STATUS v5 sample at t=0 so RingMotionBuffer anchors immediately
    if use_status_v5:
        init_st = ctrl.encode_status(0)
        if init_st:
            adapter.push_status(int(round(status_transit_s * 1e6)), init_st)

    poses: List[Tuple[float, float, float]] = [(x0, y0, yaw0)]
    frame_rows: List[Dict[str, Any]] = []
    seq = 1
    frame_id = 0
    dropout_remaining = 0
    dropout_triggered = False

    # Checkpoint speed tracking (Section 5 requirement)
    speeds_approach: List[float] = []
    speeds_entry: List[float] = []
    speeds_ring: List[float] = []
    speeds_exit: List[float] = []
    ring_entered_flag = False
    ring_false_trigger = False
    pwm_sat_ticks = 0
    total_ticks = 0
    first_off_road_frame = -1
    saved_fail_png = False

    last_ctrl_out = RingCtrlStepOut()
    t_s = 0.0
    max_ticks = int(round(case.max_sim_s / dt_ctrl))

    for tick in range(max_ticks):
        now_ms = int(round(t_s * 1000.0))
        total_ticks += 1

        # 1. Deliver any in-flight TYPE=1 UART frames whose transit completed
        while in_flight_pkts and in_flight_pkts[0][0] <= t_s + 1e-9:
            _, wbytes, flog_idx = in_flight_pkts.popleft()
            if case.dropout_mode == "serial_stale" and dropout_remaining > 0:
                pass  # simulate UART stale dropout
            else:
                ctrl.feed_bytes(wbytes, now_ms)
            if 0 <= flog_idx < len(frame_rows):
                frame_rows[flog_idx]["rx_us"] = int(round(t_s * 1e6))

        # 1b. Deliver any in-flight STATUS v5 frames (F407 -> Pi) into RingMotionBuffer
        if use_status_v5:
            while in_flight_status and in_flight_status[0][0] <= t_s + 1e-9:
                deliver_s, sbytes = in_flight_status.popleft()
                if case.dropout_mode == "serial_stale" and dropout_remaining > 0:
                    pass  # simulate F407->Pi UART stall so RingMotionBuffer goes Stale
                else:
                    adapter.push_status(int(round(deliver_s * 1e6)), sbytes)

        # 2. Camera capture & vision processing at configured FPS
        if t_s >= next_cam_s - 1e-9:
            next_cam_s += frame_period_s
            frame_id += 1

            # Trigger scheduled dropout once
            if case.dropout_frames > 0 and not dropout_triggered and case.dropout_time_s >= 0.0 and t_s >= case.dropout_time_s:
                dropout_triggered = True
                dropout_remaining = case.dropout_frames

            do_drop = dropout_remaining > 0
            if do_drop:
                dropout_remaining -= 1

            if do_drop and case.dropout_mode == "skip":
                # Plan rule: on dropped frame, skip vision call completely (NEVER pass empty Mat!)
                pass
            else:
                all_blue = do_drop and case.dropout_mode == "blue"
                bgr = cam.render_bgr(bgr_map, ppm, plant.x, plant.y, plant.yaw, all_blue=all_blue)

                # Compute board-model yaw rate for Group A (using F407 track.yaw delta, NOT ground truth!)
                cur_f407_yaw = status_feedback["yaw_rad"]
                if prev_cam_yaw_f407 is None:
                    board_gyro_rate = 0.0
                else:
                    board_gyro_rate = (cur_f407_yaw - prev_cam_yaw_f407) / frame_period_s
                prev_cam_yaw_f407 = cur_f407_yaw

                proc_age_ms = int(round(proc_delay_s * 1000.0))
                image_us = int(round(t_s * 1e6))
                vis = adapter.process_frame(
                    bgr=bgr,
                    image_us=image_us,
                    dt_sec=frame_period_s,
                    speed_mps=status_feedback["speed_mps"],
                    speed_known=status_feedback["speed_known"],
                    gyro_rad_s=board_gyro_rate if use_ablation_a else 0.0,
                    gyro_valid=use_ablation_a,
                    lookahead_px=status_feedback["lookahead_px"],
                    ring_lookahead_px=status_feedback["ring_lookahead_px"],
                    session=session,
                    seq=seq,
                    proc_age_ms=proc_age_ms,
                    record_video=(record_dir is not None),
                )

                if not case.is_ring and vis["phase_after"] != 0:
                    ring_false_trigger = True

                flog_idx = len(frame_rows)
                frame_rows.append({
                    "target_rpm": round(last_ctrl_out.target_rpm, 2),
                    "left_rpm": round(plant.rpm_l, 2) if physics_mode == "diff" else None,
                    "right_rpm": round(plant.rpm_r, 2) if physics_mode == "diff" else None,
                    "pwm_l": round(last_ctrl_out.pwm_left, 1),
                    "pwm_r": round(last_ctrl_out.pwm_right, 1),
                    "run_id": case.run_id,
                    "frame_id": frame_id,
                    "image_us": image_us,
                    "rx_us": -1,
                    "seq": seq,
                    "phase_before": RING_STATE_NAMES.get(vis["phase_before"], str(vis["phase_before"])),
                    "phase_after": RING_STATE_NAMES.get(vis["phase_after"], str(vis["phase_after"])),
                    "reason": vis["reject_reason"] or "ok",
                    "side": vis["ring_side"],
                    "route_source": vis["route_source"],
                    "measured": vis["measured"],
                    "memory_ms": round(vis["memory_ms"], 2),
                    "memory_m": round(vis["memory_m"], 4),
                    "yaw_source": vis["yaw_source"],
                    "yaw_deg": round(vis["accum_yaw_deg"], 2),
                    "odom_m": round(status_feedback["odom_m"], 4),
                    "speed_mps": round(status_feedback["speed_mps"], 3),
                    "k_pp": round(vis["k_pp"], 4),
                    "k_final": round(vis["k_final"], 4),
                    "wire_k": round(vis["wire_k_milli"] * 0.001, 4),
                    "mask": vis["valid_mask"],
                    "element": vis["element"],
                    "omega_ref": round(last_ctrl_out.omega_ref, 3),
                    "omega_gyro": round(last_ctrl_out.omega_gyro, 3),
                    "pwm_sat": last_ctrl_out.pwm_sat,
                })
                in_flight_pkts.append((t_s + proc_delay_s + uart_delay_s, vis["wire_bytes"], flog_idx))
                seq = (seq + 1) & 0xFFFF
                if seq == 0:
                    seq = 1

        # 3. Advance physics plant & 5 ms F407 control tick
        if tick == 0:
            dl_m, dr_m, enc_dl, enc_dr, gyro_meas, v_now = 0.0, 0.0, 0, 0, 0.0, case.cruise_mps
        else:
            if physics_mode == "diff":
                dl_m, dr_m, enc_dl, enc_dr, gyro_meas, v_now = plant.step(
                    last_ctrl_out.pwm_left, last_ctrl_out.pwm_right, dt_ctrl, rng
                )
            else:
                dl_m, dr_m, enc_dl, enc_dr, gyro_meas, v_now = plant.step(
                    last_ctrl_out.speed_cmd, last_ctrl_out.omega_ref, dt_ctrl, rng
                )

        last_ctrl_out = ctrl.step(
            dl_m=dl_m,
            dr_m=dr_m,
            enc_dl=enc_dl,
            enc_dr=enc_dr,
            dt_s=dt_ctrl,
            gyro_rad_s=gyro_meas,
            gyro_ok=True,
            stationary=(abs(v_now) < 0.02),
            now_ms=now_ms,
        )
        if last_ctrl_out.pwm_sat:
            pwm_sat_ticks += 1

        # Update STATUS feedback every 20 ms (real 62B STATUS v5 frame over UART transit delay)
        status_period_ticks = 4 if (use_status_v5 or use_ablation_a) else 20  # 20 ms vs 100 ms
        if tick % status_period_ticks == 0:
            status_feedback["speed_mps"] = last_ctrl_out.v_meas_mps if last_ctrl_out.v_meas_mps > 0.01 else v_now
            status_feedback["speed_known"] = True
            status_feedback["yaw_rad"] = last_ctrl_out.yaw_rad
            status_feedback["odom_m"] = last_ctrl_out.odom_m
            status_feedback["lookahead_px"] = float(last_ctrl_out.lookahead_px)
            status_feedback["ring_lookahead_px"] = float(last_ctrl_out.ring_lookahead_px)
            if use_status_v5:
                st_bytes = ctrl.encode_status(now_ms)
                if st_bytes:
                    in_flight_status.append((t_s + status_transit_s, st_bytes))

        poses.append((plant.x, plant.y, plant.yaw))

        # Speed checkpoint logging
        if case.is_ring and gates is not None:
            icx, icy = gates["island_center"]
            d_ic = math.hypot(plant.x - icx, plant.y - icy)
            if d_ic <= gates["ring_zone_m"]:
                ring_entered_flag = True
                speeds_ring.append(v_now)
                if len(speeds_entry) < 10:
                    speeds_entry.append(v_now)
            elif not ring_entered_flag:
                speeds_approach.append(v_now)
            else:
                speeds_exit.append(v_now)

        # Early termination checks (purely observer-side, never fed into control!)
        if tick % 4 == 0:
            ok_now, _, _ = judge._check_body_and_clearance(
                plant.x, plant.y, plant.yaw, road_mask, dt_map, ppm, 0.14, 0.105, 0.0865
            )
            if not ok_now and start_ok:
                if first_off_road_frame < 0:
                    first_off_road_frame = frame_id
                if record_dir is not None and not saved_fail_png:
                    adapter.save_last_png(
                        record_dir / f"{case.run_id}_fail_raw.png",
                        record_dir / f"{case.run_id}_fail_overlay.png",
                    )
                    saved_fail_png = True
                # Keep running 0.25s after first off-road for failure diagnostics, then stop
                if frame_id >= first_off_road_frame + max(3, int(0.25 * case.fps)):
                    break

            # Stop early once clearly past downstream rejoin gate (after completing ring!)
            if case.is_ring and gates is not None and ring_entered_flag and len(poses) > 100:
                rj = gates["sequence"][-1]
                gx, gy = rj["point"]
                gyaw = rj["yaw"]
                along_rj = (plant.x - gx) * math.cos(gyaw) + (plant.y - gy) * math.sin(gyaw)
                lat_rj = abs(-(plant.x - gx) * math.sin(gyaw) + (plant.y - gy) * math.cos(gyaw))
                if along_rj > 0.35 and lat_rj < 0.35:
                    break
            elif not case.is_ring and case.scenario_key == "cross" and plant.x > 6.6:
                break

        t_s += dt_ctrl

    if record_dir is not None:
        adapter.close_video()

    if write_frame_csv is not None:
        write_frame_csv.parent.mkdir(parents=True, exist_ok=True)
        with write_frame_csv.open("w", newline="", encoding="utf-8") as f:
            w = csv.DictWriter(f, fieldnames=CSV_COLUMNS)
            w.writeheader()
            w.writerows(frame_rows)

    if case.is_ring and gates is not None:
        sc = judge.score(poses, fp, gates, road_mask)
        passed = sc["passed"]
        reason = sc["reason"]
    else:
        # Negative non-ring test: must stay on road AND never falsely enter ring state
        dt_m = judge._get_dist_map(road_mask, ppm)
        all_on = True
        min_clr = float("inf")
        for px, py, pyaw in poses[::4]:
            ok, clr, _ = judge._check_body_and_clearance(px, py, pyaw, road_mask, dt_m, ppm, 0.14, 0.105, 0.0865)
            min_clr = min(min_clr, clr)
            if not ok:
                all_on = False
                break
        passed = all_on and not ring_false_trigger
        reason = "ok" if passed else ("false_ring_entry" if ring_false_trigger else "off_road")
        sc = {
            "passed": passed,
            "reason": reason,
            "gates_passed": [],
            "missing_gates": [],
            "winding_deg": 0.0,
            "entry_count": 0,
            "min_clearance_m": round(min_clr if math.isfinite(min_clr) else 0.0, 4),
            "rejoin_heading_err_deg": 0.0,
            "hit_island": False,
            "off_road": not all_on,
            "near_mouth": False,
            "reverse_exit": False,
            "double_lap": False,
            "first_violation_idx": -1,
        }

    # Find first failing frame in frame_rows corresponding to first_violation_idx
    first_fail_frame = first_off_road_frame
    if not passed and first_fail_frame < 0:
        first_fail_frame = frame_id

    return {
        "run_id": case.run_id,
        "scenario": case.scenario_key,
        "menu_speed_yaw_ring": list(menu[:9]) if menu[9] else None,
        "cruise_rpm": int(menu[9] or cruise_rpm),
        "ring_rpm": int(menu[10] or ring_rpm),
        "side": case.side,
        "is_ring": case.is_ring,
        "cruise_mps": round(case.cruise_mps, 3),
        "ring_cmd_mps": round(case.ring_mps, 3),
        "lat_offset_m": case.lat_offset_m,
        "yaw_offset_deg": case.yaw_offset_deg,
        "fps": case.fps,
        "delay_ms": case.delay_ms,
        "dropout_tag": case.dropout_tag,
        "start_valid": start_ok,
        "passed": passed,
        "reason": reason,
        "false_ring_trigger": ring_false_trigger,
        "winding_deg": sc["winding_deg"],
        "entry_count": sc["entry_count"],
        "min_clearance_m": sc["min_clearance_m"],
        "rejoin_heading_err_deg": sc["rejoin_heading_err_deg"],
        "gates_passed": "|".join(sc["gates_passed"]),
        "missing_gates": "|".join(sc["missing_gates"]),
        "first_fail_frame": first_fail_frame,
        "sim_time_s": round(t_s, 3),
        "pwm_sat_ratio": round(pwm_sat_ticks / max(1, total_ticks), 4),
        "approach_speed_mps": round(float(np.mean(speeds_approach)), 3) if speeds_approach else 0.0,
        "entry_speed_mps": round(float(np.mean(speeds_entry)), 3) if speeds_entry else 0.0,
        "ring_min_speed_mps": round(float(np.min(speeds_ring)), 3) if speeds_ring else 0.0,
        "ring_avg_speed_mps": round(float(np.mean(speeds_ring)), 3) if speeds_ring else 0.0,
        "exit_speed_mps": round(float(np.mean(speeds_exit)), 3) if speeds_exit else 0.0,
        "ring_failsafe": int(last_ctrl_out.ring_failsafe),
        "last_phase": frame_rows[-1]["phase_after"] if frame_rows else "RING_NONE",
        "last_route": frame_rows[-1]["route_source"] if frame_rows else "",
    }


def verify_camera_projection(adapter: VisionAdapterClient, cam: CalibratedPvcCamera, maps: MapCache) -> Dict[str, Any]:
    """Verify straight-road camera projection matches UndistInverseMapW/H scale & left/right polarity."""
    bgr_map, _, ppm = maps.get("scenario", "ring_right", False)
    adapter.reset(vehicle_x=315.0, vehicle_y=510.0, lookahead_px=130.0, ring_lookahead_px=95.0, enable_mpc=False)
    checks = {}
    for tag, dy in (("center", 0.0), ("right_4cm", +0.04), ("left_4cm", -0.04)):
        adapter.reset(vehicle_x=315.0, vehicle_y=510.0, lookahead_px=130.0, ring_lookahead_px=95.0, enable_mpc=False)
        bgr = cam.render_bgr(bgr_map, ppm, 2.2, 2.2 + dy, 0.0)
        res = adapter.process_frame(bgr, 100000, 1.0 / 30.0, 1.0, True, 0.0, False, 130.0, 95.0, 1, 1, 10)
        checks[tag] = {
            "seed_found": res["seed_found"],
            "left_pts": res["left_pts"],
            "right_pts": res["right_pts"],
            "k_pp": round(res["k_pp"], 4),
            "wire_k_milli": res["wire_k_milli"],
        }
    assert checks["center"]["seed_found"] == 1, f"Camera check failed: no seed on straight road: {checks}"
    assert checks["center"]["left_pts"] >= 40 and checks["center"]["right_pts"] >= 40, f"Short edges: {checks}"
    assert abs(checks["center"]["k_pp"]) < 0.08, f"Centered straight road nonzero curvature: {checks}"
    # Car shifted +4cm right -> must steer LEFT (k_pp < 0, wire_k_milli > 0)
    assert checks["right_4cm"]["k_pp"] < -0.10 and checks["right_4cm"]["wire_k_milli"] > 100, f"Right shift polarity wrong: {checks}"
    # Car shifted -4cm left -> must steer RIGHT (k_pp > 0, wire_k_milli < 0)
    assert checks["left_4cm"]["k_pp"] > 0.10 and checks["left_4cm"]["wire_k_milli"] < -100, f"Left shift polarity wrong: {checks}"
    return checks


def _case_seed(base_seed: int, run_id: str) -> int:
    return (int(base_seed) ^ (zlib.crc32(run_id.encode("utf-8")) & 0xFFFFFFFF)) & 0x7FFFFFFF


def build_cases(
    suite: str,
    cfg: Dict[str, Any],
    seed: int,
    ring_rpm_mode: str = "f407_default",
    per_side: int = 100,
    include_dropouts: bool = True,
) -> List[CaseSpec]:
    rng = np.random.default_rng(seed)
    cases: List[CaseSpec] = []
    f407_ring_mps = cfg["vehicle_defaults"]["f407_ring_rpm_default"] * MPS_PER_RPM

    def _ring_v(cruise_v: float) -> float:
        if ring_rpm_mode == "match":
            return cruise_v
        return min(cruise_v, f407_ring_mps)

    if suite in ("smoke", "ablation"):
        grid = cfg["smoke_grid"]
        idx = 0
        # 27 clean combos per side on ring_left and ring_right
        for sc_key in ("ring_right", "ring_left"):
            sc = cfg["scenarios"][sc_key]
            for v in grid["speeds_mps"]:
                for lat in grid["lat_offsets_m"]:
                    for yaw_deg in grid["yaw_offsets_deg"]:
                        idx += 1
                        rid = f"{sc_key}_v{int(v*10)}_l{int(lat*100):+d}_y{int(yaw_deg):+d}_clean"
                        cases.append(CaseSpec(
                            run_id=rid,
                            scenario_key=sc_key,
                            kind=sc["kind"],
                            map_name=sc.get("scenario_name", sc_key),
                            mirror_y=sc.get("mirror_y", False),
                            is_ring=True,
                            side=sc["side"],
                            spawn=tuple(sc["spawn"]),
                            cruise_mps=v,
                            ring_mps=_ring_v(v),
                            lat_offset_m=lat,
                            yaw_offset_deg=yaw_deg,
                            fps=grid["fps"],
                            delay_ms=grid["delay_ms"],
                            max_sim_s=sc["max_sim_s"],
                            dropout_tag="none",
                            seed=_case_seed(seed, rid),
                        ))
                        if include_dropouts and suite == "smoke":
                            for d_phase in ("entry", "inside", "exit"):
                                idx += 1
                                t_drop = sc["dropout_s"][d_phase] * (1.2 / max(0.6, v))
                                drid = f"{sc_key}_v{int(v*10)}_l{int(lat*100):+d}_y{int(yaw_deg):+d}_drop_{d_phase}"
                                cases.append(CaseSpec(
                                    run_id=drid,
                                    scenario_key=sc_key,
                                    kind=sc["kind"],
                                    map_name=sc.get("scenario_name", sc_key),
                                    mirror_y=sc.get("mirror_y", False),
                                    is_ring=True,
                                    side=sc["side"],
                                    spawn=tuple(sc["spawn"]),
                                    cruise_mps=v,
                                    ring_mps=_ring_v(v),
                                    lat_offset_m=lat,
                                    yaw_offset_deg=yaw_deg,
                                    fps=grid["fps"],
                                    delay_ms=grid["delay_ms"],
                                    max_sim_s=sc["max_sim_s"],
                                    dropout_tag=d_phase,
                                    dropout_time_s=t_drop,
                                    dropout_frames=1,
                                    dropout_mode="skip",
                                    seed=_case_seed(seed, drid),
                                ))
        # Also include H21 upper & lower rings (both original right & mirrored left) at 3 speeds
        for sc_key in ("h21_upper_ring", "h21_upper_ring_left", "h21_lower_ring", "h21_lower_ring_left"):
            sc = cfg["scenarios"][sc_key]
            for v in grid["speeds_mps"]:
                idx += 1
                hrid = f"{sc_key}_v{int(v*10)}_clean"
                cases.append(CaseSpec(
                    run_id=hrid,
                    scenario_key=sc_key,
                    kind=sc["kind"],
                    map_name=sc.get("scenario_name", sc_key),
                    mirror_y=sc.get("mirror_y", False),
                    is_ring=True,
                    side=sc["side"],
                    spawn=tuple(sc["spawn"]),
                    cruise_mps=v,
                    ring_mps=_ring_v(v),
                    lat_offset_m=0.0,
                    yaw_offset_deg=0.0,
                    fps=grid["fps"],
                    delay_ms=grid["delay_ms"],
                    max_sim_s=sc["max_sim_s"],
                    dropout_tag="none",
                    seed=_case_seed(seed, hrid),
                ))
    elif suite == "dev":
        # Compact balanced dev set for parameter tuning (24 cases covering L/R x large/med/small x speeds/poses)
        idx = 0
        dev_keys = ["ring_right", "ring_left", "h21_upper_ring", "h21_upper_ring_left", "h21_lower_ring", "h21_lower_ring_left"]
        combos = [(0.8, 0.0, 0.0, 18.0, 45.0), (1.2, -0.04, 10.0, 18.0, 50.0), (1.6, 0.04, -10.0, 30.0, 45.0), (1.4, 0.0, 0.0, 20.0, 60.0)]
        for sc_key in dev_keys:
            sc = cfg["scenarios"][sc_key]
            for v, lat, yaw_deg, fps, delay in combos:
                idx += 1
                cases.append(CaseSpec(
                    run_id=f"dev_{sc_key}_{idx:03d}",
                    scenario_key=sc_key,
                    kind=sc["kind"],
                    map_name=sc.get("scenario_name", sc_key),
                    mirror_y=sc.get("mirror_y", False),
                    is_ring=True,
                    side=sc["side"],
                    spawn=tuple(sc["spawn"]),
                    cruise_mps=v,
                    ring_mps=_ring_v(v),
                    lat_offset_m=lat,
                    yaw_offset_deg=yaw_deg,
                    fps=fps,
                    delay_ms=delay,
                    max_sim_s=sc["max_sim_s"],
                    dropout_tag="entry" if idx % 3 == 0 else "none",
                    dropout_time_s=sc["dropout_s"]["entry"] if idx % 3 == 0 else -1.0,
                    dropout_frames=1 if idx % 3 == 0 else 0,
                    seed=seed + idx,
                ))
    elif suite == "holdout":
        # Balanced holdout blind test: per_side left + per_side right + negative non-ring tests
        right_keys = ["ring_right", "h21_upper_ring", "h21_lower_ring"]
        left_keys = ["ring_left", "h21_upper_ring_left", "h21_lower_ring_left"]
        idx = 0
        for side_keys in (right_keys, left_keys):
            for k in range(per_side):
                idx += 1
                sc_key = side_keys[k % len(side_keys)]
                sc = cfg["scenarios"][sc_key]
                v = float(rng.uniform(0.8, 1.6))
                lat = float(rng.uniform(-0.04, 0.04))
                yaw_deg = float(rng.uniform(-10.0, 10.0))
                fps = float(rng.choice([18.0, 24.0, 30.0, 45.0, 60.0]))
                delay = float(rng.uniform(30.0, 80.0))
                has_drop = bool(rng.random() < 0.35)
                d_phase = str(rng.choice(["entry", "inside", "exit"])) if has_drop else "none"
                cases.append(CaseSpec(
                    run_id=f"ho_{sc_key}_{k:04d}",
                    scenario_key=sc_key,
                    kind=sc["kind"],
                    map_name=sc.get("scenario_name", sc_key),
                    mirror_y=sc.get("mirror_y", False),
                    is_ring=True,
                    side=sc["side"],
                    spawn=tuple(sc["spawn"]),
                    cruise_mps=v,
                    ring_mps=_ring_v(v),
                    lat_offset_m=lat,
                    yaw_offset_deg=yaw_deg,
                    fps=fps,
                    delay_ms=delay,
                    max_sim_s=sc["max_sim_s"],
                    dropout_tag=d_phase,
                    dropout_time_s=sc["dropout_s"][d_phase] * (1.2 / max(0.6, v)) if has_drop else -1.0,
                    dropout_frames=1 if has_drop else 0,
                    seed=seed + idx,
                ))
        neg_keys = list(cfg["negatives"].keys())
        neg_count = max(30, min(500, per_side // 2))
        for k in range(neg_count):
            idx += 1
            nk = neg_keys[k % len(neg_keys)]
            nc = cfg["negatives"][nk]
            v = float(rng.uniform(0.8, 1.6))
            lat = float(rng.uniform(-0.04, 0.04))
            yaw_deg = float(rng.uniform(-8.0, 8.0))
            cases.append(CaseSpec(
                run_id=f"neg_{nk}_{k:04d}",
                scenario_key=nk,
                kind=nc["kind"],
                map_name=nc["scenario_name"],
                mirror_y=False,
                is_ring=False,
                side=0,
                spawn=tuple(nc["spawn"]),
                cruise_mps=v,
                ring_mps=v,
                lat_offset_m=lat,
                yaw_offset_deg=yaw_deg,
                fps=float(rng.choice([18.0, 30.0, 60.0])),
                delay_ms=float(rng.uniform(30.0, 80.0)),
                max_sim_s=nc["max_sim_s"],
                seed=seed + idx,
            ))
    elif suite == "stress":
        all_keys = ["ring_right", "ring_left", "h21_upper_ring", "h21_upper_ring_left", "h21_lower_ring", "h21_lower_ring_left"]
        idx = 0
        for k in range(per_side * 2):
            idx += 1
            sc_key = all_keys[k % len(all_keys)]
            sc = cfg["scenarios"][sc_key]
            v = float(rng.uniform(0.6, 2.0))
            lat = float(rng.uniform(-0.15, 0.15))
            yaw_deg = float(rng.uniform(-25.0, 25.0))
            fps = float(rng.choice([15.0, 18.0, 30.0, 60.0]))
            delay = float(rng.uniform(20.0, 120.0))
            d_frames = int(rng.integers(1, 9))
            d_mode = str(rng.choice(["skip", "blue", "serial_stale"]))
            d_phase = str(rng.choice(["entry", "inside", "exit"]))
            mu = float(rng.choice([0.55, 0.70, 0.85]))
            cases.append(CaseSpec(
                run_id=f"stress_{sc_key}_{k:04d}",
                scenario_key=sc_key,
                kind=sc["kind"],
                map_name=sc.get("scenario_name", sc_key),
                mirror_y=sc.get("mirror_y", False),
                is_ring=True,
                side=sc["side"],
                spawn=tuple(sc["spawn"]),
                cruise_mps=v,
                ring_mps=_ring_v(v),
                lat_offset_m=lat,
                yaw_offset_deg=yaw_deg,
                fps=fps,
                delay_ms=delay,
                max_sim_s=sc["max_sim_s"],
                dropout_tag=f"{d_phase}_{d_mode}_{d_frames}f",
                dropout_time_s=sc["dropout_s"][d_phase] * (1.2 / max(0.6, v)),
                dropout_frames=d_frames,
                dropout_mode=d_mode,
                mu=mu,
                seed=seed + idx,
            ))
    elif suite == "negatives":
        neg_keys = list(cfg["negatives"].keys())
        idx = 0
        for k in range(per_side):
            idx += 1
            nk = neg_keys[k % len(neg_keys)]
            nc = cfg["negatives"][nk]
            cases.append(CaseSpec(
                run_id=f"neg_{nk}_{k:04d}",
                scenario_key=nk,
                kind=nc["kind"],
                map_name=nc["scenario_name"],
                mirror_y=False,
                is_ring=False,
                side=0,
                spawn=tuple(nc["spawn"]),
                cruise_mps=float(rng.uniform(0.8, 1.6)),
                ring_mps=float(rng.uniform(0.8, 1.6)),
                lat_offset_m=float(rng.uniform(-0.04, 0.04)),
                yaw_offset_deg=float(rng.uniform(-10.0, 10.0)),
                fps=float(rng.choice([18.0, 30.0, 60.0])),
                delay_ms=float(rng.uniform(30.0, 80.0)),
                max_sim_s=nc["max_sim_s"],
                seed=seed + idx,
            ))
    else:
        raise ValueError(f"Unknown suite: {suite}")
    return cases


def summarize_results(rows: List[Dict[str, Any]], meta: Dict[str, Any]) -> Dict[str, Any]:
    ring_rows = [r for r in rows if r["is_ring"] and r["start_valid"]]
    invalid_start = [r for r in rows if not r["start_valid"]]
    neg_rows = [r for r in rows if not r["is_ring"]]

    def _agg(sub: List[Dict[str, Any]]) -> Dict[str, Any]:
        n = len(sub)
        p = sum(1 for r in sub if r["passed"])
        reasons: Dict[str, int] = {}
        for r in sub:
            reasons[r["reason"]] = reasons.get(r["reason"], 0) + 1
        safe_fs = sum(
            1 for r in sub
            if (not r["passed"]) and r.get("ring_failsafe", 0) == 2 and r["reason"] not in ("hit_island", "off_road", "reverse_exit", "near_mouth")
        )
        return {
            "passed": p,
            "total": n,
            "pass_rate": round(p / n, 4) if n else 0.0,
            "reasons": reasons,
            "safe_failsafe_stops": safe_fs,
            "avg_min_clearance_m": round(float(np.mean([r["min_clearance_m"] for r in sub])), 4) if n else 0.0,
            "avg_pwm_sat": round(float(np.mean([r["pwm_sat_ratio"] for r in sub])), 4) if n else 0.0,
            "avg_approach_mps": round(float(np.mean([r["approach_speed_mps"] for r in sub])), 3) if n else 0.0,
            "avg_ring_mps": round(float(np.mean([r["ring_avg_speed_mps"] for r in sub])), 3) if n else 0.0,
        }

    by_scenario: Dict[str, Any] = {}
    for sc in sorted(set(r["scenario"] for r in ring_rows)):
        by_scenario[sc] = _agg([r for r in ring_rows if r["scenario"] == sc])

    by_dropout: Dict[str, Any] = {}
    for dt in sorted(set(r["dropout_tag"] for r in ring_rows)):
        by_dropout[dt] = _agg([r for r in ring_rows if r["dropout_tag"] == dt])

    by_speed: Dict[str, Any] = {}
    for sp in sorted(set(r["cruise_mps"] for r in ring_rows)):
        by_speed[str(sp)] = _agg([r for r in ring_rows if r["cruise_mps"] == sp])

    first_failures = [
        {
            "run_id": r["run_id"],
            "scenario": r["scenario"],
            "reason": r["reason"],
            "first_fail_frame": r["first_fail_frame"],
            "winding_deg": r["winding_deg"],
            "last_phase": r["last_phase"],
            "last_route": r["last_route"],
        }
        for r in ring_rows if not r["passed"]
    ][:12]

    return {
        "meta": meta,
        "overall_ring": _agg(ring_rows),
        "left_ring": _agg([r for r in ring_rows if r["side"] == -1]),
        "right_ring": _agg([r for r in ring_rows if r["side"] == +1]),
        "clean_ring": _agg([r for r in ring_rows if r["dropout_tag"] == "none"]),
        "dropout_ring": _agg([r for r in ring_rows if r["dropout_tag"] != "none"]),
        "negatives": {
            "total": len(neg_rows),
            "passed": sum(1 for r in neg_rows if r["passed"]),
            "false_ring_triggers": sum(1 for r in neg_rows if r["false_ring_trigger"]),
        },
        "invalid_start_excluded": len(invalid_start),
        "by_scenario": by_scenario,
        "by_dropout": by_dropout,
        "by_speed": by_speed,
        "sample_failures": first_failures,
    }


def _run_chunk_worker(payload: Dict[str, Any]) -> List[Dict[str, Any]]:
    """Worker process owning one persistent C++ adapter + F407 controller."""
    cases: List[CaseSpec] = payload["cases"]
    lab_dir = Path(payload["lab_dir"])
    adapter_path = Path(payload["adapter_path"])
    ctrl_path = Path(payload["ctrl_path"])
    physics_mode = payload["physics_mode"]
    ablation = payload["ablation"]
    enable_mpc = payload["enable_mpc"]
    profile = payload["profile"]
    use_status_v5 = payload["use_status_v5"]
    out_dir = Path(payload["out_dir"])
    vid_ids = set(payload["vid_ids"])
    csv_ids = set(payload["csv_ids"])

    cam = CalibratedPvcCamera(315.0, 510.0)
    maps = MapCache(lab_dir)
    ctrl = ChassisController(ctrl_path)
    adapter = VisionAdapterClient(adapter_path)
    results: List[Dict[str, Any]] = []
    try:
        for c in cases:
            rec_dir = (out_dir / "videos") if c.run_id in vid_ids else None
            csv_path = (out_dir / "frames" / f"{c.run_id}.csv") if (c.run_id in csv_ids or c.run_id in vid_ids) else None
            res = run_episode(
                c, adapter, ctrl, cam, maps,
                physics_mode=physics_mode,
                ablation=ablation,
                enable_mpc=enable_mpc,
                profile=profile,
                record_dir=rec_dir,
                write_frame_csv=csv_path,
                use_status_v5=use_status_v5,
            )
            results.append(res)
        return results
    finally:
        adapter.close()


def main() -> int:
    ap = argparse.ArgumentParser(description="Closed-loop PVC roundabout simulator")
    ap.add_argument("--lab", default="build/pvc-check/vision_track_lab", help="Path to PVC vision_track_lab")
    ap.add_argument("--suite", default="smoke", choices=["smoke", "ablation", "dev", "holdout", "stress", "negatives"])
    ap.add_argument("--seed", type=int, default=1213)
    ap.add_argument("--out", required=True, help="Output directory")
    ap.add_argument("--adapter", default="build/ring/bin/adapter", help="Path to vision adapter binary")
    ap.add_argument("--controller", default="build/ring/bin/controller.dll", help="Path to controller shared lib")
    ap.add_argument("--ablation", default="baseline", choices=["baseline", "A", "B", "AB"])
    ap.add_argument("--physics", default="diff", choices=["diff", "kinematic"])
    ap.add_argument("--no-mpc", action="store_true")
    ap.add_argument("--no-status-v5", action="store_true", help="Disable STATUS v5 push (for legacy baseline binary)")
    ap.add_argument("--ring-rpm-mode", default="f407_default", choices=["f407_default", "match"])
    ap.add_argument("--profile", default="", help="Optional JSON parameter profile")
    ap.add_argument("--per-side", type=int, default=100)
    ap.add_argument("--no-dropouts", action="store_true")
    ap.add_argument("--workers", type=int, default=1, help="Parallel worker processes (each owns 1 adapter+controller)")
    ap.add_argument("--record-videos", type=int, default=4, help="Max cases to save raw+overlay MP4 replays")
    ap.add_argument("--save-csv-limit", type=int, default=12, help="Max cases to write full per-frame CSV")
    ap.add_argument("--verify-camera", action="store_true", help="Run camera projection verification only")
    args = ap.parse_args()

    lab_dir = (ROOT / args.lab).resolve() if not Path(args.lab).is_absolute() else Path(args.lab)
    out_dir = (ROOT / args.out).resolve() if not Path(args.out).is_absolute() else Path(args.out)
    out_dir.mkdir(parents=True, exist_ok=True)
    adapter_path = (ROOT / args.adapter).resolve() if not Path(args.adapter).is_absolute() else Path(args.adapter)
    ctrl_path = (ROOT / args.controller).resolve() if not Path(args.controller).is_absolute() else Path(args.controller)
    use_status_v5 = (not args.no_status_v5) and ("baseline" not in adapter_path.name)

    cfg = json.loads((Path(__file__).resolve().parent / "cases.json").read_text(encoding="utf-8"))
    profile = json.loads(Path(args.profile).read_text(encoding="utf-8")) if args.profile else None

    cam = CalibratedPvcCamera(315.0, 510.0)
    maps = MapCache(lab_dir)
    ctrl = ChassisController(ctrl_path)
    adapter = VisionAdapterClient(adapter_path)

    t0 = time.time()
    try:
        cam_checks = verify_camera_projection(adapter, cam, maps)
        print("[camera_check] PASS:", json.dumps(cam_checks))
        if args.verify_camera:
            (out_dir / "camera_check.json").write_text(json.dumps(cam_checks, indent=2), encoding="utf-8")
            return 0

        cases = build_cases(
            args.suite, cfg, args.seed,
            ring_rpm_mode=args.ring_rpm_mode,
            per_side=args.per_side,
            include_dropouts=not args.no_dropouts,
        )
        if profile and ("cruise_rpm" in profile or "ring_rpm" in profile):
            for key in ("cruise_rpm", "ring_rpm"):
                if type(profile.get(key)) is not int or not 20 <= profile[key] <= 900:
                    raise ValueError("Specify both cruise_rpm and ring_rpm as integers in 20..900")
            # Fixed RPM replaces the speed sweep. Keep one copy of each pose for paired comparisons.
            if args.suite in ("smoke", "ablation"):
                cases = [c for c in cases if c.cruise_mps == cfg["smoke_grid"]["speeds_mps"][0]]
            cases = [replace(c, cruise_mps=profile["cruise_rpm"]*MPS_PER_RPM,
                             ring_mps=profile["ring_rpm"]*MPS_PER_RPM,
                             run_id=c.run_id.replace("_v8_", f"_rpm{profile['cruise_rpm']}_"))
                     for c in cases]
        print(f"[ring_lab] suite={args.suite} ablation={args.ablation} physics={args.physics} mpc={not args.no_mpc} v5={use_status_v5} ring_rpm={args.ring_rpm_mode} workers={args.workers} cases={len(cases)}")

        rows: List[Dict[str, Any]] = []
        recorded = 0
        csv_written = 0
        seen_fail_reasons = set()

        if args.workers > 1 and len(cases) >= args.workers:
            vid_ids: List[str] = []
            csv_ids: List[str] = []
            for c in cases:
                if len(vid_ids) < args.record_videos and (
                    c.dropout_tag == "none" and c.lat_offset_m == 0.0 and c.yaw_offset_deg == 0.0 and c.cruise_mps in (1.2, 1.6)
                ):
                    vid_ids.append(c.run_id)
                if len(csv_ids) < args.save_csv_limit:
                    csv_ids.append(c.run_id)
            adapter.close()
            n_w = min(args.workers, len(cases))
            chunks: List[List[CaseSpec]] = [[] for _ in range(n_w)]
            for idx_c, c in enumerate(cases):
                chunks[idx_c % n_w].append(c)
            payloads = [
                {
                    "cases": ch,
                    "lab_dir": str(lab_dir),
                    "adapter_path": str(adapter_path),
                    "ctrl_path": str(ctrl_path),
                    "physics_mode": args.physics,
                    "ablation": args.ablation,
                    "enable_mpc": not args.no_mpc,
                    "profile": profile,
                    "use_status_v5": use_status_v5,
                    "out_dir": str(out_dir),
                    "vid_ids": vid_ids,
                    "csv_ids": csv_ids,
                }
                for ch in chunks if ch
            ]
            by_id: Dict[str, Dict[str, Any]] = {}
            with ProcessPoolExecutor(max_workers=len(payloads)) as ex:
                for chunk_res in ex.map(_run_chunk_worker, payloads):
                    for r in chunk_res:
                        by_id[r["run_id"]] = r
            rows = [by_id[c.run_id] for c in cases]
            # Replay up to 4 unique failure reasons with video + CSV using one fresh adapter
            fail_to_record = []
            for c, r in zip(cases, rows):
                if not r["passed"] and r["reason"] not in seen_fail_reasons and c.run_id not in vid_ids and len(fail_to_record) < 4:
                    seen_fail_reasons.add(r["reason"])
                    fail_to_record.append(c)
            if fail_to_record and args.record_videos > 0:
                adapter = VisionAdapterClient(adapter_path)
                for c in fail_to_record:
                    run_episode(
                        c, adapter, ctrl, cam, maps,
                        physics_mode=args.physics,
                        ablation=args.ablation,
                        enable_mpc=not args.no_mpc,
                        profile=profile,
                        record_dir=out_dir / "videos",
                        write_frame_csv=out_dir / "frames" / f"{c.run_id}.csv",
                        use_status_v5=use_status_v5,
                    )
        else:
            for i, c in enumerate(cases):
                want_vid = (recorded < args.record_videos) and (
                    c.dropout_tag == "none" and c.lat_offset_m == 0.0 and c.yaw_offset_deg == 0.0 and c.cruise_mps in (1.2, 1.6)
                )
                rec_dir = (out_dir / "videos") if want_vid else None
                csv_path = (out_dir / "frames" / f"{c.run_id}.csv") if (csv_written < args.save_csv_limit or want_vid) else None

                res = run_episode(
                    c, adapter, ctrl, cam, maps,
                    physics_mode=args.physics,
                    ablation=args.ablation,
                    enable_mpc=not args.no_mpc,
                    profile=profile,
                    record_dir=rec_dir,
                    write_frame_csv=csv_path,
                    use_status_v5=use_status_v5,
                )
                if want_vid:
                    recorded += 1
                if csv_path is not None:
                    csv_written += 1

                # If a brand-new failure reason occurred and we didn't record it yet, replay once with video + CSV!
                if not res["passed"] and res["reason"] not in seen_fail_reasons and recorded < args.record_videos + 4:
                    seen_fail_reasons.add(res["reason"])
                    if not want_vid:
                        run_episode(
                            c, adapter, ctrl, cam, maps,
                            physics_mode=args.physics,
                            ablation=args.ablation,
                            enable_mpc=not args.no_mpc,
                            profile=profile,
                            record_dir=out_dir / "videos",
                            write_frame_csv=out_dir / "frames" / f"{c.run_id}.csv",
                            use_status_v5=use_status_v5,
                        )
                        recorded += 1

                rows.append(res)
                if (i + 1) % 20 == 0 or (i + 1) == len(cases):
                    done_ring = [r for r in rows if r["is_ring"] and r["start_valid"]]
                    p_cnt = sum(1 for r in done_ring if r["passed"])
                    print(f"  [{i+1}/{len(cases)}] elapsed={time.time()-t0:.1f}s ring_pass={p_cnt}/{len(done_ring)}")

        # Write cases.csv
        if rows:
            with (out_dir / "cases.csv").open("w", newline="", encoding="utf-8") as f:
                w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
                w.writeheader()
                w.writerows(rows)

        meta = {
            "suite": args.suite,
            "seed": args.seed,
            "ablation": args.ablation,
            "physics": args.physics,
            "enable_mpc": not args.no_mpc,
            "ring_rpm_mode": args.ring_rpm_mode,
            "adapter": str(adapter_path),
            "controller": str(ctrl_path),
            "profile": profile,
            "camera_check": cam_checks,
            "elapsed_s": round(time.time() - t0, 2),
        }
        summary = summarize_results(rows, meta)
        (out_dir / "summary.json").write_text(json.dumps(summary, indent=2, ensure_ascii=False), encoding="utf-8")

        ov = summary["overall_ring"]
        lf = summary["left_ring"]
        rf = summary["right_ring"]
        print(f"[DONE] overall={ov['passed']}/{ov['total']} ({ov['pass_rate']*100:.1f}%) | "
              f"left={lf['passed']}/{lf['total']} ({lf['pass_rate']*100:.1f}%) | "
              f"right={rf['passed']}/{rf['total']} ({rf['pass_rate']*100:.1f}%) | "
              f"reasons={ov['reasons']}")
        return 0
    finally:
        adapter.close()


if __name__ == "__main__":
    raise SystemExit(main())
