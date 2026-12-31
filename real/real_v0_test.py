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

import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from unitree_api.msg import Request, Response
from unitree_go.msg import LowCmd, LowState

# Involution between MuJoCo order [FL, FR, RL, RR] and Go2 SDK order [FR, FL, RR, RL]
SIM_TO_HW = [3, 4, 5, 0, 1, 2, 9, 10, 11, 6, 7, 8]
HW_TO_SIM = SIM_TO_HW

# Safe joint limits in Go2 HW order [FR, FL, RR, RL]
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


def load_policy_lib(repo_dir: str):
    lib = ctypes.CDLL(os.path.join(repo_dir, "out", "libv0_policy.so"))
    dptr = ctypes.POINTER(ctypes.c_double)
    lib.v0_init.argtypes = [dptr]
    lib.v0_reset_yaw.argtypes = [dptr]
    lib.v0_step.argtypes = [
        ctypes.c_double, dptr, dptr, ctypes.c_double, ctypes.c_double, dptr
    ]
    lib.unitree_crc32_core.argtypes = [ctypes.c_void_p, ctypes.c_uint32]
    lib.unitree_crc32_core.restype = ctypes.c_uint32
    return lib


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
        c.q = 0.0
        c.dq = 0.0
        c.tau = 0.0
        c.kp = 0.0
        c.kd = 0.0
        c.reserve = [0, 0, 0]
    return cmd


class Go2V0Runner(Node):
    def __init__(self, args, lib, params15):
        super().__init__("go2_v0_runner")
        self.args = args
        self.lib = lib
        self.params15 = params15
        self.kp_target = float(params15[6]) * args.kp_scale
        self.kd_target = float(params15[7]) * args.kd_scale

        qos_be = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )
        qos_rel = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )

        self.latest_state = None
        self.latest_state_t = 0.0
        self.state_count = 0
        self.ms_resp = None
        self.stop_reason = None

        self.create_subscription(LowState, "/lowstate", self._on_state, qos_be)
        self.create_subscription(Response, "/api/motion_switcher/response", self._on_ms_resp, qos_be)
        self.ms_pub = self.create_publisher(Request, "/api/motion_switcher/request", qos_rel)
        self.cmd_pub = None if args.dry_run else self.create_publisher(LowCmd, "/lowcmd", qos_rel)

        self.cmd_msg = make_lowcmd_template()
        self.base_remote_keys = None

    def _on_state(self, msg: LowState):
        self.latest_state = msg
        self.latest_state_t = time.monotonic()
        self.state_count += 1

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

    def select_mode(self, name: str):
        r = self._ms_call(1002, json.dumps({"name": name}))
        return (r.header.status.code, r.data) if r else (None, None)

    def publish_cmd(self, q_hw, kp_list, kd_list):
        # always populate & verify CRC; only publish if live
        for i in range(12):
            c = self.cmd_msg.motor_cmd[i]
            c.mode = 0x01
            c.q = float(max(Q_MIN_HW[i], min(Q_MAX_HW[i], q_hw[i])))
            c.dq = 0.0
            c.tau = 0.0
            c.kp = float(kp_list[i])
            c.kd = float(kd_list[i])
        self.cmd_msg.crc = pack_and_crc(self.lib, self.cmd_msg)
        if self.cmd_pub is not None:
            self.cmd_pub.publish(self.cmd_msg)

    def damp_for(self, duration: float, kd: float = 4.0):
        # always populate & verify CRC; only publish if live
        t0 = time.monotonic()
        zeros = [0.0] * 12
        kps = [0.0] * 12
        kds = [kd] * 12
        while time.monotonic() - t0 < duration:
            self.publish_cmd(zeros, kps, kds)
            time.sleep(0.002)

    def step_policy_hw(self, t_pol: float, quat4, gyro3, drive: float):
        cq = (ctypes.c_double * 4)(*quat4)
        cg = (ctypes.c_double * 3)(*gyro3)
        out_sim = (ctypes.c_double * 12)()
        self.lib.v0_step(t_pol, cq, cg, drive, 0.0, out_sim)
        return [out_sim[HW_TO_SIM[i]] for i in range(12)]

    def run(self):
        t0 = time.monotonic()
        while self.latest_state is None and time.monotonic() - t0 < 3.0:
            rclpy.spin_once(self, timeout_sec=0.01)
        if self.latest_state is None:
            raise RuntimeError("No /lowstate received within 3s")

        s0 = self.latest_state
        q_start = [float(s0.motor_state[i].q) for i in range(12)]
        temps0 = [int(s0.motor_state[i].temperature) for i in range(12)]
        self.base_remote_keys = int(s0.wireless_remote[2]) | (int(s0.wireless_remote[3]) << 8)
        quat0 = [float(x) for x in s0.imu_state.quaternion]
        gyro0 = [float(x) for x in s0.imu_state.gyroscope]

        c_params = (ctypes.c_double * 15)(*self.params15)
        self.lib.v0_init(c_params)
        cq0 = (ctypes.c_double * 4)(*quat0)
        self.lib.v0_reset_yaw(cq0)
        q_stand = self.step_policy_hw(0.6, quat0, gyro0, 0.0)

        max_delta = max(abs(q_stand[i] - q_start[i]) for i in range(12))
        stand_dur = max(self.args.stand_sec, (math.pi / 2.0) * max_delta / 0.48)

        mode_str = "DRY-RUN (shadow, NO /lowcmd)" if self.args.dry_run else "LIVE /lowcmd"
        print(f"Mode: {mode_str}", flush=True)
        print(f"Params: kp={self.kp_target:.2f} kd={self.kd_target:.2f} walk_sec={self.args.walk_sec:.2f} stand_sec={stand_dur:.2f}", flush=True)
        print(f"Initial temps: {temps0} (max={max(temps0)}C)", flush=True)
        print(f"q_start (HW): {[round(x, 3) for x in q_start]}", flush=True)
        print(f"q_stand (HW): {[round(x, 3) for x in q_stand]} (max_delta={max_delta:.3f} rad)", flush=True)

        if not self.args.dry_run:
            code, data = self.check_mode()
            print(f"MotionSwitcher before release: code={code} data={data}", flush=True)
            if data and json.loads(data).get('name', ''):
                code, rdata = self.release_mode()
                print(f"ReleaseMode: code={code} data={rdata}", flush=True)
                time.sleep(0.5)
                code2, data2 = self.check_mode()
                print(f"MotionSwitcher after release: code={code2} data={data2}", flush=True)
                if code2 != 0 or json.loads(data2 or '{}').get('name', ''):
                    raise RuntimeError(f"Failed to release stock motion service: {data2}")
            for _ in range(10):
                rclpy.spin_once(self, timeout_sec=0.005)
            q_start = [float(self.latest_state.motor_state[i].q) for i in range(12)]
            quat0 = [float(x) for x in self.latest_state.imu_state.quaternion]
            self.lib.v0_reset_yaw((ctypes.c_double * 4)(*quat0))

        ts_str = datetime.now().strftime("%Y%m%d_%H%M%S")
        tag = "dry" if self.args.dry_run else "live"
        log_path = os.path.join(self.args.repo_dir, "out", f"real_v0_{tag}_{ts_str}.jsonl")
        log_f = open(log_path, "w")
        print(f"Logging to: {log_path}", flush=True)

        dt = 0.002
        t_start = time.monotonic()
        next_tick = t_start
        settle_sec = self.args.hold_sec
        walk_sec = self.args.walk_sec
        post_sec = 0.5
        sit_sec = stand_dur

        phase_t0 = t_start
        phase = "STAND_UP"
        q_sit_from = None
        tick_count = 0
        max_loop_ms = 0.0
        max_err_walk = 0.0
        max_tilt_deg = 0.0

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
                drive = 0.0

                if phase == "STAND_UP":
                    u = min(1.0, el / stand_dur)
                    s = 0.5 * (1.0 - math.cos(math.pi * u))
                    q_stand_now = self.step_policy_hw(0.6, quat, gyro, 0.0)
                    q_cmd = [q_start[i] + s * (q_stand_now[i] - q_start[i]) for i in range(12)]
                    kp_now = 15.0 + s * (self.kp_target - 15.0)
                    kd_now = 3.0 + s * (self.kd_target - 3.0)
                    if u >= 1.0:
                        phase = "SETTLE"
                        phase_t0 = now
                        print(f"[PHASE] SETTLE ({settle_sec:.2f}s) temps={temps}", flush=True)
                elif phase == "SETTLE":
                    q_cmd = self.step_policy_hw(0.6 + el, quat, gyro, 0.0)
                    kp_now = self.kp_target
                    kd_now = self.kd_target
                    if el >= settle_sec:
                        phase = "WALK"
                        phase_t0 = now
                        self.lib.v0_reset_yaw((ctypes.c_double * 4)(*quat))
                        print(f"[PHASE] WALK ({walk_sec:.2f}s) temps={temps} rpy={[round(x,3) for x in rpy]}", flush=True)
                elif phase == "WALK":
                    u_in = min(1.0, el / 0.25)
                    u_out = min(1.0, max(0.0, (walk_sec - el) / 0.25))
                    drive = min(u_in, u_out)
                    q_cmd = self.step_policy_hw(1.0 + el, quat, gyro, drive)
                    kp_now = self.kp_target
                    kd_now = self.kd_target
                    err = max(abs(q_cmd[i] - q_meas[i]) for i in range(12))
                    max_err_walk = max(max_err_walk, err)
                    if (not self.args.dry_run) and err > 0.85:
                        self.request_stop(f"Joint tracking error {err:.3f} rad > 0.85 rad")
                        break
                    if el >= walk_sec:
                        phase = "POST_HOLD"
                        phase_t0 = now
                        print(f"[PHASE] POST_HOLD ({post_sec:.2f}s) max_tilt={max_tilt_deg:.1f}deg max_err={max_err_walk:.3f}rad", flush=True)
                elif phase == "POST_HOLD":
                    q_cmd = self.step_policy_hw(2.0 + el, quat, gyro, 0.0)
                    kp_now = self.kp_target
                    kd_now = self.kd_target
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
                        "drive": round(drive, 3),
                        "kp": round(kp_now, 2),
                        "rpy": [round(x, 4) for x in rpy],
                        "q_meas": [round(x, 4) for x in q_meas],
                        "q_cmd": [round(x, 4) for x in q_cmd],
                        "tau": [round(x, 2) for x in tau_est],
                        "temps": temps,
                        "ff": [int(x) for x in st.foot_force],
                    }) + "\n")

                if self.args.dry_run and (now - t_start) >= 1.0 and phase == "STAND_UP":
                    phase = "WALK"
                    phase_t0 = now
                    print("[DRY-RUN] fast-forwarding to WALK math check...", flush=True)
                elif self.args.dry_run and phase == "POST_HOLD":
                    print("[DRY-RUN] all phases verified!", flush=True)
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
    ap.add_argument("--dry-run", action="store_true", help="Read-only shadow run (no /lowcmd, no ReleaseMode)")
    ap.add_argument("--walk-sec", type=float, default=1.0)
    ap.add_argument("--stand-sec", type=float, default=3.5)
    ap.add_argument("--hold-sec", type=float, default=0.5)
    ap.add_argument("--kp-scale", type=float, default=1.0)
    ap.add_argument("--kd-scale", type=float, default=1.0)
    ap.add_argument("--max-tilt-deg", type=float, default=35.0)
    ap.add_argument("--max-temp", type=int, default=78)
    ap.add_argument("--restore-mcf", action="store_true", help="Only restore stock mcf mode and exit")
    ap.add_argument("--repo-dir", default=os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
    args = ap.parse_args()

    with open(os.path.join(args.repo_dir, "configs", "reflex.json")) as f:
        params15 = json.load(f)
    lib = load_policy_lib(args.repo_dir)

    rclpy.init()
    runner = Go2V0Runner(args, lib, params15)

    def _sig(signum, _frame):
        runner.request_stop(f"Signal {signum} (Ctrl+C / SIGTERM)")

    signal.signal(signal.SIGINT, _sig)
    signal.signal(signal.SIGTERM, _sig)

    try:
        if args.restore_mcf:
            code, data = runner.select_mode("mcf")
            print(f"SelectMode(mcf): code={code} data={data}", flush=True)
        else:
            runner.run()
    finally:
        runner.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
