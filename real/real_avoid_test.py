#!/usr/bin/env python3
import argparse
import ctypes
import json
import math
import os
import signal
import struct
import time
from datetime import datetime

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import PointCloud2
from unitree_api.msg import Request, Response
from unitree_go.msg import LowCmd, LowState

SIM_TO_HW = [3, 4, 5, 0, 1, 2, 9, 10, 11, 6, 7, 8]
HW_TO_SIM = SIM_TO_HW
STATUS_NAMES = ["Ready", "Walk", "Left", "Right", "Blocked", "Stale", "Manual", "Done"]

Q_MIN_HW = [
    -0.95, -1.40, -2.90,
    -0.95, -1.40, -2.90,
    -0.95, -0.45, -2.90,
    -0.95, -0.45, -2.90,
]
Q_MAX_HW = [
    0.95, 3.30, -0.85,
    0.95, 3.30, -0.85,
    0.95, 4.30, -0.85,
    0.95, 4.30, -0.85,
]


def load_avoid_lib(repo_dir: str):
    lib = ctypes.CDLL(os.path.join(repo_dir, "out", "libavoid_long.so"))
    dptr = ctypes.POINTER(ctypes.c_double)
    fptr = ctypes.POINTER(ctypes.c_float)
    iptr = ctypes.POINTER(ctypes.c_int)
    lib.avoid_init.argtypes = [dptr, ctypes.c_double, ctypes.c_int]
    lib.avoid_reset_yaw.argtypes = [dptr]
    lib.avoid_scan_raw_cloud.argtypes = [
        ctypes.c_double, dptr, fptr, ctypes.c_int,
        ctypes.c_double, ctypes.c_double, ctypes.c_double, ctypes.c_double,
        ctypes.c_double, ctypes.c_double,
        ctypes.c_int, ctypes.c_int,
        dptr, dptr, iptr, dptr,
    ]
    lib.avoid_scan_raw_cloud.restype = ctypes.c_int
    lib.avoid_step_control.argtypes = [
        ctypes.c_double, ctypes.c_double, dptr, dptr, dptr, dptr, dptr, iptr
    ]
    lib.avoid_step_stand.argtypes = [ctypes.c_double, dptr, dptr, dptr]
    lib.unitree_crc32_core.argtypes = [ctypes.c_void_p, ctypes.c_uint32]
    lib.unitree_crc32_core.restype = ctypes.c_uint32
    return lib


def extract_xyz_float32(msg: PointCloud2) -> np.ndarray:
    n_pts = int(msg.width) * int(msg.height)
    if n_pts == 0 or len(msg.data) == 0:
        return np.empty((0, 3), dtype=np.float32)
    offsets = {f.name: f.offset for f in msg.fields}
    ox, oy, oz = offsets.get("x", 0), offsets.get("y", 4), offsets.get("z", 8)
    step = int(msg.point_step)
    buf = np.frombuffer(msg.data, dtype=np.uint8)
    n_pts = min(n_pts, len(buf) // step)
    if n_pts == 0:
        return np.empty((0, 3), dtype=np.float32)
    rows = buf[: n_pts * step].reshape(n_pts, step)
    xyz = np.empty((n_pts, 3), dtype=np.float32)
    xyz[:, 0] = rows[:, ox : ox + 4].view(np.float32).ravel()
    xyz[:, 1] = rows[:, oy : oy + 4].view(np.float32).ravel()
    xyz[:, 2] = rows[:, oz : oz + 4].view(np.float32).ravel()
    return np.ascontiguousarray(xyz, dtype=np.float32)


def pack_and_crc(lib, m: LowCmd) -> int:
    parts = [struct.pack(
        "<2BBB2I2IH2x",
        m.head[0], m.head[1], m.level_flag, m.frame_reserve,
        m.sn[0], m.sn[1], m.version[0], m.version[1], m.bandwidth,
    )]
    for i in range(20):
        c = m.motor_cmd[i]
        parts.append(struct.pack(
            "<B3x5f3I", c.mode, c.q, c.dq, c.tau, c.kp, c.kd,
            c.reserve[0], c.reserve[1], c.reserve[2],
        ))
    parts.append(struct.pack("<B3B", m.bms_cmd.off, *m.bms_cmd.reserve))
    parts.append(bytes(m.wireless_remote))
    parts.append(bytes(m.led))
    parts.append(bytes(m.fan))
    parts.append(struct.pack("<B1xI", m.gpio, m.reserve))
    raw = b"".join(parts)
    assert len(raw) == 808
    buf = ctypes.create_string_buffer(raw, 808)
    return int(lib.unitree_crc32_core(buf, 202))


def make_lowcmd_template() -> LowCmd:
    cmd = LowCmd()
    cmd.head = [0xFE, 0xEF]
    cmd.level_flag = 0xFF
    cmd.frame_reserve = 0
    cmd.sn = [0, 0]
    cmd.version = [0, 0]
    cmd.bandwidth = 0
    cmd.gpio = 0
    cmd.reserve = 0
    for i in range(20):
        c = cmd.motor_cmd[i]
        c.mode = 0x01 if i < 12 else 0x00
        c.q = 0.0; c.dq = 0.0; c.tau = 0.0; c.kp = 0.0; c.kd = 0.0
        c.reserve = [0, 0, 0]
    return cmd


class Go2AvoidRunner(Node):
    def __init__(self, args, lib, params15):
        super().__init__("go2_avoid_runner")
        self.args = args
        self.lib = lib
        self.params15 = params15
        self.kp_target = float(params15[6]) * args.kp_scale
        self.kd_target = float(params15[7]) * args.kd_scale
        self.readonly = args.dry_run or args.lidar_check

        qos_be = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST, depth=10)
        qos_rel = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST, depth=10)

        self.latest_state = None
        self.latest_state_t = 0.0
        self.latest_cloud = None
        self.latest_cloud_t = 0.0
        self.cloud_seq = 0
        self.ms_resp = None
        self.stop_reason = None

        self.create_subscription(LowState, "/lowstate", self._on_state, qos_be)
        self.create_subscription(PointCloud2, args.cloud_topic, self._on_cloud, qos_be)
        self.create_subscription(Response, "/api/motion_switcher/response", self._on_ms_resp, qos_be)
        self.ms_pub = self.create_publisher(Request, "/api/motion_switcher/request", qos_rel)
        self.cmd_pub = None if self.readonly else self.create_publisher(LowCmd, "/lowcmd", qos_rel)

        self.cmd_msg = make_lowcmd_template()
        self.base_remote_keys = None

    def _on_state(self, msg: LowState):
        self.latest_state = msg
        self.latest_state_t = time.monotonic()

    def _on_cloud(self, msg: PointCloud2):
        self.latest_cloud = msg
        self.latest_cloud_t = time.monotonic()
        self.cloud_seq += 1

    def _on_ms_resp(self, msg: Response):
        self.ms_resp = msg

    def request_stop(self, reason: str):
        if self.stop_reason is None:
            self.stop_reason = reason
            print(f"\n[E-STOP] {reason}", flush=True)

    def _ms_call(self, api_id: int, parameter: str = "{}", timeout: float = 2.0):
        self.ms_resp = None
        req = Request()
        req.header.identity.id = int(time.time() * 1e6) & 0x7FFFFFFF
        req.header.identity.api_id = api_id
        req.parameter = parameter
        self.ms_pub.publish(req)
        t0 = time.monotonic()
        while self.ms_resp is None and time.monotonic() - t0 < timeout:
            rclpy.spin_once(self, timeout_sec=0.02)
        return self.ms_resp

    def check_mode(self):
        r = self._ms_call(1001, "{}")
        return (r.header.status.code, r.data) if r else (None, None)

    def release_mode(self):
        r = self._ms_call(1003, "{}")
        return (r.header.status.code, r.data) if r else (None, None)

    def publish_cmd(self, q_hw, kp_list, kd_list):
        for i in range(12):
            c = self.cmd_msg.motor_cmd[i]
            c.mode = 0x01
            c.q = float(max(Q_MIN_HW[i], min(Q_MAX_HW[i], q_hw[i])))
            c.dq = 0.0; c.tau = 0.0
            c.kp = float(kp_list[i]); c.kd = float(kd_list[i])
        self.cmd_msg.crc = pack_and_crc(self.lib, self.cmd_msg)
        if self.cmd_pub is not None:
            self.cmd_pub.publish(self.cmd_msg)

    def damp_for(self, duration: float, kd: float = 4.0):
        if self.cmd_pub is None:
            return
        t0 = time.monotonic()
        zeros = [0.0] * 12; kps = [0.0] * 12; kds = [kd] * 12
        while time.monotonic() - t0 < duration:
            self.publish_cmd(zeros, kps, kds)
            time.sleep(0.002)

    def scan_cloud(self, t_nav: float, quat4, msg: PointCloud2):
        xyz = extract_xyz_float32(msg)
        cq = (ctypes.c_double * 4)(*quat4)
        nearest = ctypes.c_double()
        delta = ctypes.c_double()
        state = ctypes.c_int()
        zfloor = ctypes.c_double()
        ptr = xyz.ctypes.data_as(ctypes.POINTER(ctypes.c_float)) if len(xyz) > 0 else ctypes.POINTER(ctypes.c_float)()
        nhits = self.lib.avoid_scan_raw_cloud(
            t_nav, cq, ptr, int(len(xyz)),
            self.args.lidar_pitch, self.args.lidar_x_off, self.args.lidar_y_off, self.args.lidar_z_off,
            self.args.floor_margin, self.args.z_max_obs,
            0 if self.args.no_steer else 1, self.args.min_bin_pts,
            ctypes.byref(nearest), ctypes.byref(delta), ctypes.byref(state), ctypes.byref(zfloor),
        )
        return nhits, nearest.value, delta.value, state.value, zfloor.value

    def run_lidar_check(self):
        print(f"[LIDAR-CHECK] Read-only monitor on {self.args.cloud_topic} for {self.args.check_sec:.1f}s (Ctrl+C to quit)", flush=True)
        self.lib.avoid_init((ctypes.c_double * 15)(*self.params15), 999.0, 0)
        t0 = time.monotonic()
        last_print = t0
        last_seq = -1
        yaw_init = False
        while self.stop_reason is None and time.monotonic() - t0 < self.args.check_sec:
            rclpy.spin_once(self, timeout_sec=0.02)
            now = time.monotonic()
            if self.latest_state is not None and not yaw_init:
                q0 = [float(x) for x in self.latest_state.imu_state.quaternion]
                self.lib.avoid_reset_yaw((ctypes.c_double * 4)(*q0))
                yaw_init = True
            if self.cloud_seq != last_seq and self.latest_cloud is not None and self.latest_state is not None:
                last_seq = self.cloud_seq
                quat = [float(x) for x in self.latest_state.imu_state.quaternion]
                t_s = time.monotonic()
                nhits, nearest, delta, st, zf = self.scan_cloud(1.5, quat, self.latest_cloud)
                dt_ms = (time.monotonic() - t_s) * 1000.0
                if now - last_print >= 0.25:
                    last_print = now
                    print(
                        f"  cloud#{self.cloud_seq:4d} pts={self.latest_cloud.width*self.latest_cloud.height:5d} "
                        f"zfloor={zf:+.2f}m obs_bins={nhits:3d} nearest={nearest:4.2f}m "
                        f"steer={math.degrees(delta):+5.1f}deg decision={STATUS_NAMES[st]:7s} ({dt_ms:.1f}ms)",
                        flush=True,
                    )
            elif now - last_print >= 1.0:
                last_print = now
                print(f"  [WAITING] clouds={self.cloud_seq} on {self.args.cloud_topic}", flush=True)
        print(f"[LIDAR-CHECK] Done. Total clouds received: {self.cloud_seq}", flush=True)

    def run(self):
        if self.args.lidar_check:
            self.run_lidar_check()
            return

        t0 = time.monotonic()
        while self.latest_state is None and time.monotonic() - t0 < 3.0:
            rclpy.spin_once(self, timeout_sec=0.01)
        if self.latest_state is None:
            raise RuntimeError("No /lowstate received within 3s")

        t_wait = time.monotonic()
        while self.cloud_seq < 2 and time.monotonic() - t_wait < 2.5:
            rclpy.spin_once(self, timeout_sec=0.05)
        if self.cloud_seq < 2:
            raise RuntimeError(
                f"LiDAR topic {self.args.cloud_topic} is NOT publishing (received {self.cloud_seq} frames). "
                f"Make sure livox_ros_driver2 is running!"
            )

        s0 = self.latest_state
        q_start = [float(s0.motor_state[i].q) for i in range(12)]
        temps0 = [int(s0.motor_state[i].temperature) for i in range(12)]
        self.base_remote_keys = int(s0.wireless_remote[2]) | (int(s0.wireless_remote[3]) << 8)
        quat0 = [float(x) for x in s0.imu_state.quaternion]
        gyro0 = [float(x) for x in s0.imu_state.gyroscope]

        max_t_nav = 1.0 + self.args.walk_sec
        self.lib.avoid_init(
            (ctypes.c_double * 15)(*self.params15),
            max_t_nav,
            0 if self.args.no_latch_blocked else 1,
        )
        self.lib.avoid_reset_yaw((ctypes.c_double * 4)(*quat0))

        out_sim = (ctypes.c_double * 12)()
        self.lib.avoid_step_stand(0.6, (ctypes.c_double * 4)(*quat0), (ctypes.c_double * 3)(*gyro0), out_sim)
        q_stand = [out_sim[HW_TO_SIM[i]] for i in range(12)]
        max_delta = max(abs(q_stand[i] - q_start[i]) for i in range(12))
        stand_dur = max(self.args.stand_sec, (math.pi / 2.0) * max_delta / 0.48)

        mode_str = "DRY-RUN (shadow, NO /lowcmd)" if self.args.dry_run else "LIVE AVOID /lowcmd"
        print(f"Mode: {mode_str}  topic={self.args.cloud_topic}", flush=True)
        print(f"Params: kp={self.kp_target:.2f} kd={self.kd_target:.2f} walk_sec={self.args.walk_sec:.1f}s steer={not self.args.no_steer} latch={not self.args.no_latch_blocked}", flush=True)
        print(f"Initial temps: {temps0} (max={max(temps0)}C)  clouds_seen={self.cloud_seq}", flush=True)

        if not self.args.dry_run:
            code, data = self.check_mode()
            print(f"MotionSwitcher before release: code={code} data={data}", flush=True)
            if data and json.loads(data).get("name", ""):
                code, rdata = self.release_mode()
                print(f"ReleaseMode: code={code} data={rdata}", flush=True)
                time.sleep(0.5)
                code2, data2 = self.check_mode()
                print(f"MotionSwitcher after release: code={code2} data={data2}", flush=True)
                if code2 != 0 or json.loads(data2 or "{}").get("name", ""):
                    raise RuntimeError(f"Failed to release stock motion service: {data2}")
            for _ in range(10):
                rclpy.spin_once(self, timeout_sec=0.005)
            q_start = [float(self.latest_state.motor_state[i].q) for i in range(12)]
            quat0 = [float(x) for x in self.latest_state.imu_state.quaternion]
            self.lib.avoid_reset_yaw((ctypes.c_double * 4)(*quat0))

        ts_str = datetime.now().strftime("%Y%m%d_%H%M%S")
        tag = "dry" if self.args.dry_run else "live"
        log_path = os.path.join(self.args.repo_dir, "out", f"real_avoid_{tag}_{ts_str}.jsonl")
        log_f = open(log_path, "w")
        print(f"Logging to: {log_path}", flush=True)

        dt = 0.002
        t_start = time.monotonic()
        next_tick = t_start
        settle_sec = 0.5
        post_sec = 0.8
        sit_sec = stand_dur

        phase = "STAND_UP"
        phase_t0 = t_start
        q_sit_from = None
        last_cloud_seq = -1
        nav_state = 0; nav_drive = 0.0; nav_heading = 0.0
        nav_nearest = 6.0; nav_delta = 0.0; nav_hits = 0; nav_zf = -0.35
        tick_count = 0; max_loop_ms = 0.0; max_tilt_deg = 0.0
        last_status_print = t_start

        try:
            while self.stop_reason is None:
                loop_t0 = time.monotonic()
                for _ in range(4):
                    rclpy.spin_once(self, timeout_sec=0.0)

                now = time.monotonic()
                st = self.latest_state
                state_age = now - self.latest_state_t
                if state_age > 0.06:
                    self.request_stop(f"/lowstate timeout ({state_age*1000:.1f} ms)")
                    break

                q_meas = [float(st.motor_state[i].q) for i in range(12)]
                tau_est = [float(st.motor_state[i].tau_est) for i in range(12)]
                temps = [int(st.motor_state[i].temperature) for i in range(12)]
                quat = [float(x) for x in st.imu_state.quaternion]
                gyro = [float(x) for x in st.imu_state.gyroscope]
                rpy = [float(x) for x in st.imu_state.rpy]
                remote_keys = int(st.wireless_remote[2]) | (int(st.wireless_remote[3]) << 8)

                tilt_deg = max(abs(rpy[0]), abs(rpy[1])) * 180.0 / math.pi
                max_tilt_deg = max(max_tilt_deg, tilt_deg)

                if remote_keys != self.base_remote_keys and remote_keys != 0:
                    self.request_stop(f"Remote controller button pressed (keys=0x{remote_keys:04x})")
                    break
                if tilt_deg > self.args.max_tilt_deg:
                    self.request_stop(f"Excessive tilt {tilt_deg:.1f} deg > {self.args.max_tilt_deg:.1f} deg")
                    break
                if max(temps) >= self.args.max_temp:
                    self.request_stop(f"Motor over-temp {max(temps)}C >= {self.args.max_temp}C")
                    break

                el = now - phase_t0
                cq = (ctypes.c_double * 4)(*quat)
                cg = (ctypes.c_double * 3)(*gyro)

                if phase == "STAND_UP":
                    u = min(1.0, el / stand_dur)
                    s = 0.5 * (1.0 - math.cos(math.pi * u))
                    self.lib.avoid_step_stand(0.6, cq, cg, out_sim)
                    q_stand_now = [out_sim[HW_TO_SIM[i]] for i in range(12)]
                    q_cmd = [q_start[i] + s * (q_stand_now[i] - q_start[i]) for i in range(12)]
                    kp_now = 15.0 + s * (self.kp_target - 15.0)
                    kd_now = 3.0 + s * (self.kd_target - 3.0)
                    if u >= 1.0:
                        phase = "SETTLE"
                        phase_t0 = now
                        print(f"[PHASE] SETTLE ({settle_sec:.2f}s) temps={temps}", flush=True)
                elif phase == "SETTLE":
                    self.lib.avoid_step_stand(0.6 + el, cq, cg, out_sim)
                    q_cmd = [out_sim[HW_TO_SIM[i]] for i in range(12)]
                    kp_now = self.kp_target
                    kd_now = self.kd_target
                    if el >= settle_sec:
                        phase = "AVOID_WALK"
                        phase_t0 = now
                        self.lib.avoid_init(
                            (ctypes.c_double * 15)(*self.params15),
                            max_t_nav,
                            0 if self.args.no_latch_blocked else 1,
                        )
                        self.lib.avoid_reset_yaw(cq)
                        if self.latest_cloud is not None:
                            nav_hits, nav_nearest, nav_delta, nav_state, nav_zf = self.scan_cloud(1.0, quat, self.latest_cloud)
                            last_cloud_seq = self.cloud_seq
                        print(f"[PHASE] AVOID_WALK (up to {self.args.walk_sec:.1f}s) zfloor={nav_zf:+.2f}m nearest={nav_nearest:.2f}m", flush=True)
                elif phase == "AVOID_WALK":
                    t_nav = 1.0 + el
                    if self.cloud_seq != last_cloud_seq and self.latest_cloud is not None:
                        last_cloud_seq = self.cloud_seq
                        nav_hits, nav_nearest, nav_delta, nav_state, nav_zf = self.scan_cloud(t_nav, quat, self.latest_cloud)
                    c_drv = ctypes.c_double(); c_hdg = ctypes.c_double(); c_st = ctypes.c_int()
                    self.lib.avoid_step_control(
                        t_nav, max_t_nav + 5.0, cq, cg, out_sim,
                        ctypes.byref(c_drv), ctypes.byref(c_hdg), ctypes.byref(c_st)
                    )
                    q_cmd = [out_sim[HW_TO_SIM[i]] for i in range(12)]
                    nav_drive = c_drv.value; nav_heading = c_hdg.value; nav_state = c_st.value
                    kp_now = self.kp_target; kd_now = self.kd_target

                    err = max(abs(q_cmd[i] - q_meas[i]) for i in range(12))
                    if (not self.args.dry_run) and err > 0.85:
                        self.request_stop(f"Joint tracking error {err:.3f} rad > 0.85 rad")
                        break

                    if now - last_status_print >= 0.4:
                        last_status_print = now
                        print(
                            f"  t={el:5.2f}s state={STATUS_NAMES[nav_state]:7s} drive={nav_drive:.2f} "
                            f"hdg={math.degrees(nav_heading):+5.1f}deg nearest={nav_nearest:4.2f}m "
                            f"zf={nav_zf:+.2f}m hits={nav_hits:3d} tilt={tilt_deg:4.1f}deg",
                            flush=True,
                        )

                    if nav_state in (4, 5, 6, 7) and nav_drive <= 0.001 and el > 0.3:
                        phase = "POST_HOLD"
                        phase_t0 = now
                        print(f"[PHASE] POST_HOLD reason={STATUS_NAMES[nav_state]} max_tilt={max_tilt_deg:.1f}deg", flush=True)
                elif phase == "POST_HOLD":
                    self.lib.avoid_step_stand(2.0 + el, cq, cg, out_sim)
                    q_cmd = [out_sim[HW_TO_SIM[i]] for i in range(12)]
                    kp_now = self.kp_target; kd_now = self.kd_target
                    if el >= post_sec:
                        phase = "SIT_DOWN"
                        phase_t0 = now
                        q_sit_from = list(q_meas)
                        print(f"[PHASE] SIT_DOWN ({sit_sec:.2f}s) temps={temps}", flush=True)
                elif phase == "SIT_DOWN":
                    u = min(1.0, el / sit_sec)
                    s = 0.5 * (1.0 - math.cos(math.pi * u))
                    q_cmd = [q_sit_from[i] + s * (q_start[i] - q_sit_from[i]) for i in range(12)]
                    kp_now = self.kp_target * (1.0 - 0.75 * s)
                    kd_now = self.kd_target
                    if u >= 1.0:
                        print(f"[PHASE] DONE -> DAMPING temps={temps}", flush=True)
                        break

                self.publish_cmd(q_cmd, [kp_now] * 12, [kd_now] * 12)
                tick_count += 1
                loop_ms = (time.monotonic() - loop_t0) * 1000.0
                if loop_ms > max_loop_ms:
                    max_loop_ms = loop_ms

                if tick_count % 5 == 0:
                    log_f.write(json.dumps({
                        "t": round(now - t_start, 4),
                        "phase": phase,
                        "nav_state": STATUS_NAMES[nav_state],
                        "drive": round(nav_drive, 3),
                        "heading": round(nav_heading, 4),
                        "nearest": round(nav_nearest, 3),
                        "zfloor": round(nav_zf, 3),
                        "hits": nav_hits,
                        "rpy": [round(x, 4) for x in rpy],
                        "q_meas": [round(x, 4) for x in q_meas],
                        "q_cmd": [round(x, 4) for x in q_cmd],
                        "tau": [round(x, 2) for x in tau_est],
                        "temps": temps,
                        "ff": [int(x) for x in st.foot_force],
                    }) + "\n")

                if self.args.dry_run and (now - t_start) >= 1.0 and phase == "STAND_UP":
                    phase = "SETTLE"; phase_t0 = now
                elif self.args.dry_run and phase == "AVOID_WALK" and (now - phase_t0) >= 2.0:
                    print("[DRY-RUN] 2s live-cloud shadow walk verified!", flush=True)
                    break

                next_tick += dt
                sleep_s = next_tick - time.monotonic()
                if sleep_s > 0:
                    time.sleep(sleep_s)
                else:
                    next_tick = time.monotonic()
        finally:
            if not self.args.dry_run:
                print("[SAFE TEARDOWN] Applying soft damping (kp=0, kd=4.0) for 1.5s...", flush=True)
                self.damp_for(1.5, kd=4.0)
            log_f.close()
            total_s = time.monotonic() - t_start
            print(
                f"Summary: ticks={tick_count} ({tick_count/max(total_s,1e-3):.1f} Hz), "
                f"max_loop_ms={max_loop_ms:.2f}, max_tilt={max_tilt_deg:.1f}deg, "
                f"stop_reason={self.stop_reason}",
                flush=True,
            )


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--lidar-check", action="store_true", help="Read-only live LiDAR obstacle detector check")
    ap.add_argument("--check-sec", type=float, default=15.0)
    ap.add_argument("--dry-run", action="store_true", help="Shadow run without /lowcmd")
    ap.add_argument("--walk-sec", type=float, default=10.0, help="Max obstacle-avoidance walking duration (s)")
    ap.add_argument("--stand-sec", type=float, default=3.5)
    ap.add_argument("--kp-scale", type=float, default=1.0)
    ap.add_argument("--kd-scale", type=float, default=1.0)
    ap.add_argument("--no-steer", action="store_true", help="Stop-only mode")
    ap.add_argument("--no-latch-blocked", action="store_true", help="Pause when blocked and resume when clear")
    ap.add_argument("--cloud-topic", default="/livox/lidar")
    ap.add_argument("--lidar-pitch", type=float, default=0.480, help="Mid-360s calibrated pitch (+27.5 deg)")
    ap.add_argument("--lidar-x-off", type=float, default=0.2718)
    ap.add_argument("--lidar-y-off", type=float, default=0.0273)
    ap.add_argument("--lidar-z-off", type=float, default=0.0436)
    ap.add_argument("--floor-margin", type=float, default=0.12, help="Keep obstacle points >= z_floor + margin (m)")
    ap.add_argument("--z-max-obs", type=float, default=0.65)
    ap.add_argument("--min-bin-pts", type=int, default=3)
    ap.add_argument("--max-tilt-deg", type=float, default=35.0)
    ap.add_argument("--max-temp", type=int, default=78)
    ap.add_argument("--repo-dir", default=os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
    args = ap.parse_args()

    with open(os.path.join(args.repo_dir, "configs", "reflex.json")) as f:
        params15 = json.load(f)
    lib = load_avoid_lib(args.repo_dir)

    rclpy.init()
    runner = Go2AvoidRunner(args, lib, params15)

    def _sig(signum, _frame):
        runner.request_stop(f"Signal {signum} (Ctrl+C / SIGTERM)")

    signal.signal(signal.SIGINT, _sig)
    signal.signal(signal.SIGTERM, _sig)

    try:
        runner.run()
    finally:
        runner.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
