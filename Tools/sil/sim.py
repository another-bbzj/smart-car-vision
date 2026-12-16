#!/usr/bin/env python3
"""Closed-loop SIL for the real STM32 Track_Fsm code.

The DLL is built by build.py; this script synthesizes a sharp-corner course,
generates latency-compensated vision-like observations and drives the real
control code at 5 ms. Standard library only.
"""
import ctypes
import math
import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
DLL = os.path.join(ROOT, 'Tools', 'sil', 'libtrack.dll')
RPM2MPS = (2 * math.pi * 0.0325) / 60.0
WHEELBASE = 0.173
HALF_TRACK = 0.225          # road half width, m
HALF_CAR = 0.100            # body half width, m
GRIP = 1.80                 # lateral grip, m/s^2


def build_track(r_scale=1.0):
    """Straight + 90 deg + hairpin + S; returns arrays sampled at 5 mm."""
    r = lambda base: base * r_scale
    segs = [(2.0, 0.0), (math.pi / 2, 1 / r(0.35)), (1.2, 0.0),
            (-math.pi / 2, -1 / r(0.30)), (0.8, 0.0), (math.pi, 1 / r(0.26)),
            (1.5, 0.0), (math.pi / 4, 1 / r(0.40)), (-math.pi / 4, -1 / r(0.40)),
            (2.0, 0.0)]
    ds = 0.005
    x = y = yaw = 0.0
    xs, ys, yaws, ks = [], [], [], []
    for length, k in segs:
        n = max(1, int(round(length / ds)))
        for _ in range(n):
            xs.append(x)
            ys.append(y)
            yaws.append(yaw)
            ks.append(k)
            x += math.cos(yaw) * ds
            y += math.sin(yaw) * ds
            yaw += k * ds
    xs.append(x)
    ys.append(y)
    yaws.append(yaw)
    ks.append(0.0)
    return xs, ys, yaws, ks, len(xs) * ds


def wrap(a):
    while a > math.pi:
        a -= 2 * math.pi
    while a < -math.pi:
        a += 2 * math.pi
    return a


class Sil:
    def __init__(self, dll=DLL):
        self.lib = ctypes.CDLL(dll)
        f = self.lib
        f.sil_start.argtypes = [ctypes.c_float]
        f.sil_config.argtypes = [ctypes.c_float] * 16
        f.sil_step.argtypes = [ctypes.c_float] * 5 + [ctypes.c_int] * 2 + \
                              [ctypes.c_float] * 4 + [ctypes.c_uint] + \
                              [ctypes.POINTER(ctypes.c_float)] * 6

    def run(self, cfg, track, vision_hz=50.0, delay_ms=40.0, dt=0.005,
            max_time=60.0, trace=False, start_lat=0.0, start_yaw=0.0,
            fixed_vision=False, set_pose_mode=None):
        xs, ys, yaws, ks, total = track
        n = len(xs)
        lib = self.lib
        if set_pose_mode is not None and hasattr(lib, 'sil_set_pose_mode'):
            lib.sil_set_pose_mode.argtypes = [ctypes.c_int]
            lib.sil_set_pose_mode(1 if set_pose_mode else 0)
        lib.sil_start(cfg['rpm'])
        lib.sil_config(cfg['rpm'], cfg['lookahead'], cfg['ay'], cfg['decel'],
                       cfg['accel'], cfg['min_v'], cfg['k_psi'], cfg['k_y'],
                       cfg['ff'], cfg['heading_kp'], cfg['curve_lim'],
                       cfg['omega_lim'], cfg['yaw_kp'], cfg['yaw_ki'],
                       cfg['yaw_kd'], cfg.get('corner_max', 2.21))
        if hasattr(lib, 'sil_set_bands') and any(
                k in cfg for k in ('gentle_speed', 'sharp_speed', 'gentle_thresh', 'sharp_thresh')):
            lib.sil_set_bands.argtypes = [ctypes.c_float] * 4
            lib.sil_set_bands(cfg.get('gentle_speed', 0.0), cfg.get('sharp_speed', 0.0),
                              cfg.get('gentle_thresh', 0.0), cfg.get('sharp_thresh', 0.0))
        if 'lat_accel' in cfg and hasattr(lib, 'sil_set_lat_accel'):
            lib.sil_set_lat_accel.argtypes = [ctypes.c_float]
            lib.sil_set_lat_accel(cfg['lat_accel'])
        out = [ctypes.c_float() for _ in range(6)]
        x = xs[0] - math.sin(yaws[0]) * start_lat
        y = ys[0] + math.cos(yaws[0]) * start_lat
        yaw = yaws[0] + start_yaw
        v = 0.0
        omega_act = 0.0
        omega_delay = []
        hist = []
        nearest = 0
        last_e = 0.0
        obs = (0.0, 0.0, 0.0, 0.0, 0.0, False, 0.0)
        last_speed_cmd = 0.0
        max_corner_cmd = 0.0
        max_corner_accel = 0.0
        min_speed_cmd = 1e9
        min_speed_cmd_after_start = 1e9
        grip = cfg.get('grip', GRIP)
        steps = int(round(max_time / dt))
        vision_every = max(1, int(round(1.0 / (vision_hz * dt))))
        delay_frames = int(round(delay_ms / 1000.0 * vision_hz))
        sum_e2 = 0.0
        count_e = 0
        max_e = 0.0
        off = slip = 0
        speeds = []
        t = 0.0

        for i in range(steps):
            # nearest path point (local search)
            best = None
            lo = max(0, nearest - 80)
            hi = min(n, nearest + 120)
            for j in range(lo, hi):
                dx = x - xs[j]
                dy = y - ys[j]
                d = dx * dx + dy * dy
                if best is None or d < best[0]:
                    best = (d, j)
            nearest = best[1]
            tx, ty, th = xs[nearest], ys[nearest], yaws[nearest]
            e = -(x - tx) * math.sin(th) + (y - ty) * math.cos(th)
            psi = wrap(yaw - th)
            last_e = e
            sum_e2 += e * e
            count_e += 1
            max_e = max(max_e, abs(e))
            if abs(e) > HALF_TRACK - HALF_CAR:
                off += 1

            if i % vision_every == 0:
                old = hist[max(0, len(hist) - 1 - delay_frames)] if hist else (x, y, yaw, v)
                px, py, pyaw, pv = old
                # nearest for delayed pose
                dbest = None
                for j in range(max(0, nearest - 100), min(n, nearest + 140)):
                    dx = px - xs[j]
                    dy = py - ys[j]
                    d = dx * dx + dy * dy
                    if dbest is None or d < dbest[0]:
                        dbest = (d, j)
                j0 = dbest[1]
                th0 = yaws[j0]
                e0 = -(px - xs[j0]) * math.sin(th0) + (py - ys[j0]) * math.cos(th0)
                psi0 = wrap(pyaw - th0)
                # 视觉近预瞄与 Pi 同步：菜单预瞄 + 速度自适应 extra_px。
                extra_px = min(max((v - 1.10) * 85.0, 0.0), 115.0) if v > 1.10 else 0.0
                look_px = cfg['lookahead'] + extra_px
                k_track = ks[j0]
                if fixed_vision:
                    # 2026-12-14: bit5 改为“近端预瞄点处的中线几何曲率”，
                    # 这里按同一 lookahead+速度自适应像素取赛道曲率。
                    a_near = min(n - 1, j0 + int(round(look_px * 0.00234375 / 0.005)))
                    k_track = ks[a_near]

                def pp_at(dist):
                    a = j0 + int(round(dist / 0.005))
                    if a >= n:
                        return None
                    dx = xs[a] - px
                    dy = ys[a] - py
                    lx = math.cos(pyaw) * dx + math.sin(pyaw) * dy
                    ly = -math.sin(pyaw) * dx + math.cos(pyaw) * dy
                    den = lx * lx + ly * ly
                    if lx <= 0.02 or den < 1e-6:
                        return None
                    return 2.0 * ly / den

                k_near = pp_at(look_px * 0.00234375)
                if k_near is None:
                    k_near = k_track
                # adaptive far samples, mirroring the Pi logic (max of actual/planned)
                vref = max(pv, last_speed_cmd)
                need = 0.45 if vref <= 0.6 else (vref * vref - 0.36) / 8.0 + 0.10
                need = min(1.35, max(0.45, need))
                if fixed_vision:
                    # 2026-12-14 vision fix: far curvature from centerline geometry
                    # (track ks ahead), not vehicle->far pure pursuit (which contains
                    # lateral-offset correction and falsely bends straight lines).
                    normal_look_m = max(0.20, look_px * 0.00234375)
                    far_start_m = max(need * 0.75, normal_look_m + 0.08)
                    far_end_m = max(need * 1.15, far_start_m + 0.12)
                    a1 = min(n - 1, j0 + int(round(far_start_m / 0.005)))
                    a2 = min(n - 1, j0 + int(round(far_end_m / 0.005)))
                    k1 = ks[a1]
                    k2 = ks[a2]
                    k_far = 0.0
                    if k1 != 0.0 and k2 != 0.0 and k1 * k2 > 0:
                        k_far = k2 if abs(k2) > abs(k1) else k1
                    elif k1 != 0.0:
                        k_far = k1
                    elif k2 != 0.0:
                        k_far = k2
                    far_ok = (cfg.get('use_far', True) and
                              abs(k_far) > abs(k_track) + 0.25 and abs(k_far) > 0.50)
                else:
                    k1 = pp_at(need * 0.75)
                    k2 = pp_at(need * 1.15)
                    k_far = 0.0
                    if k1 is not None and k2 is not None and k1 * k2 > 0:
                        k_far = k2 if abs(k2) > abs(k1) else k1
                    elif k1 is not None:
                        k_far = k1
                    elif k2 is not None:
                        k_far = k2
                    far_ok = (cfg.get('use_far', True) and
                              abs(k_far) > abs(k_near) + 0.25 and abs(k_far) > 0.50)
                if trace and 1.4 < t < 2.0:
                    print(f"  [vision t={t:.2f}] j0={j0} need={need:.2f} "
                          f"k1={k1} k2={k2} kn={k_near:.3f} kf={k_far:.3f} ok={far_ok}")
                obs = (e0, psi0, k_near, k_far if far_ok else 0.0, k_track,
                       far_ok, math.atan2(math.sin(pyaw), math.cos(pyaw)))
                hist.append((x, y, yaw, v))
                if len(hist) > 400:
                    hist.pop(0)

            e_obs, psi_obs, k_near, k_far, k_track, far_ok, _ = obs
            # wheel travel from the true motion
            dl = (v - 0.5 * WHEELBASE * omega_act) * dt
            dr = (v + 0.5 * WHEELBASE * omega_act) * dt
            lib.sil_step(e_obs, psi_obs, k_near, k_far, k_track,
                         1 if far_ok else 0, 1 if (i % vision_every == 0) else 0,
                         omega_act, dt, dl, dr, int(t * 1000.0), *out)
            target_rpm, omega_cmd, speed_cmd, curve_cmd, curve_track, turn = [o.value for o in out]
            if abs(k_track) > 0.35:
                max_corner_cmd = max(max_corner_cmd, speed_cmd)
            if abs(k_track) > 0.05 and speed_cmd > last_speed_cmd:
                max_corner_accel = max(max_corner_accel, (speed_cmd - last_speed_cmd) / dt)
            if speed_cmd < min_speed_cmd:
                min_speed_cmd = speed_cmd
            if t > 0.05 and speed_cmd < min_speed_cmd_after_start:
                min_speed_cmd_after_start = speed_cmd
            last_speed_cmd = speed_cmd

            # yaw actuator: 20 ms delay + 40 ms first-order
            omega_delay.append((t + 0.02, omega_cmd))
            while omega_delay and omega_delay[0][0] <= t:
                omega_act += (omega_delay.pop(0)[1] - omega_act) * (1 - math.exp(-dt / 0.04))
            a_lat = v * omega_act
            if abs(a_lat) > grip:
                omega_act = math.copysign(grip / max(v, 0.1), omega_act)
                slip += 1

            # longitudinal actuator
            v_target = target_rpm * RPM2MPS
            dv = (v_target - v) / 0.05
            dv = max(-cfg['car_brake'], min(cfg['car_accel'], dv))
            v = max(0.0, v + dv * dt)
            speeds.append(v)

            yaw += omega_act * dt
            x += v * math.cos(yaw) * dt
            y += v * math.sin(yaw) * dt
            t += dt
            if trace and i % 100 == 0:
                print(f"t={t:5.2f} v={v:4.2f} tgt={target_rpm/293.83:4.2f} "
                      f"e={last_e:+.3f} psi={psi:+.3f} "
                      f"kn={k_near:+.2f} kf={k_far:+.2f} kt={k_track:+.2f} "
                      f"cmd={omega_cmd:+.2f} act={omega_act:+.2f}")
            if nearest >= n - 3:
                break

        return dict(finish=round(t, 2), max_e=round(max_e, 4),
                    rms_e=round(math.sqrt(sum_e2 / max(1, count_e)), 4),
                    off=off, slip=slip, max_v=round(max(speeds), 2),
                    avg_v=round(sum(speeds) / max(1, len(speeds)), 2),
                    last_e=round(last_e, 4),
                    corner_cmd=round(max_corner_cmd, 3),
                    corner_acc=round(max_corner_accel, 3),
                    min_speed_cmd=round(min_speed_cmd, 3),
                    min_speed_cmd_after_start=round(min_speed_cmd_after_start, 3))


def base_cfg():
    return dict(rpm=800.0, lookahead=170.0, ay=1.30, decel=6.5, accel=2.0,
                min_v=0.20, k_psi=3.2, k_y=2.8, ff=1.0, heading_kp=5.5,
                curve_lim=15.0, omega_lim=10.0, yaw_kp=6.0, yaw_ki=2.5,
                yaw_kd=10.0, car_accel=1.5, car_brake=4.5,
                corner_max=2.21)


def main():
    track = build_track()
    lib = Sil()
    cfg = base_cfg()
    print(lib.run(cfg, track))


if __name__ == '__main__':
    main()
