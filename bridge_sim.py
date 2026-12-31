"""Offline v0 WALK timing check. Uses the C++ bridge directly, without ROS."""
import ast
import ctypes as ct
import json
import math
from pathlib import Path

import mujoco as mj
import numpy as np


def walk_schedule(el, walk_sec):
    u_in = min(1.0, el / 0.25)
    u_out = min(1.0, max(0.0, (walk_sec - el) / 0.25))
    drive = min(u_in, u_out)
    return 1.0 + el, drive


def runner_contract():
    # Read syntax and constants only. Never import or execute the hardware runner.
    tree = ast.parse(Path('real/real_v0_test.py').read_text())
    constants = {n.targets[0].id: ast.literal_eval(n.value) for n in tree.body
                 if isinstance(n, ast.Assign) and isinstance(n.value, ast.List)}
    walk = next(n for n in ast.walk(tree) if isinstance(n, ast.If)
                and ast.unparse(n.test) == "phase == 'WALK'")
    here = ast.parse(Path(__file__).read_text())
    fn = next(n for n in here.body if isinstance(n, ast.FunctionDef) and n.name == 'walk_schedule')
    expected = ast.parse('q_cmd = self.step_policy_hw(1.0 + el, quat, gyro, drive)').body[0]
    if [ast.dump(n) for n in walk.body[:4]] != [ast.dump(n) for n in fn.body[:3]+[expected]]:
        raise ValueError('Runner timing changed, review WALK schedule')
    order = np.array(constants['SIM_TO_HW'])
    if sorted(order) != list(range(12)) or not np.array_equal(order[order], np.arange(12)):
        raise ValueError('Review joint mapping')
    return order, constants['Q_MIN_HW'], constants['Q_MAX_HW']


def run(seconds):
    order, lo, hi = runner_contract()
    p = json.loads(Path('configs/reflex.json').read_text())
    lib = ct.CDLL(str(Path('out/offline/libv0_policy.so').resolve()))
    ptr = ct.POINTER(ct.c_double)
    lib.v0_init.argtypes = [ptr]
    lib.v0_reset_yaw.argtypes = [ptr]
    lib.v0_step.argtypes = [ct.c_double, ptr, ptr, ct.c_double, ct.c_double, ptr]
    lib.v0_init.restype = lib.v0_reset_yaw.restype = lib.v0_step.restype = None
    lib.v0_init((ct.c_double*15)(*p))
    m = mj.MjModel.from_xml_path('model/scene_flat.xml')
    d = mj.MjData(m)
    mj.mj_resetDataKeyframe(m, d, m.key('home').id)
    mj.mj_forward(m, d)
    dt = m.opt.timestep
    if dt != .002 or m.nu != 12:
        raise ValueError('Unexpected model')
    q = (ct.c_double*12)()
    peak = lateral = 0.
    settle = round(.5/dt)
    end = settle + round(seconds/dt)
    for i in range(end + settle + 1):
        quat = (ct.c_double*4)(*d.sensor('imu_quat').data)
        gyro = (ct.c_double*3)(*d.sensor('imu_gyro').data)
        if i in (0, settle):
            lib.v0_reset_yaw(quat)
        if i <= settle:
            t, drive = .6 + i*dt, 0.
            start = d.qpos[:2].copy()
        elif i <= end:
            t, drive = walk_schedule((i-settle)*dt, seconds)
        else:
            t, drive = 2. + (i-end)*dt, 0.
        lib.v0_step(t, quat, gyro, drive, 0., q)
        goal = np.clip(np.asarray(q)[order], lo, hi)[order]
        d.ctrl[:] = np.clip(p[6]*(goal-d.qpos[7:])-p[7]*d.qvel[6:],
                            *m.actuator_ctrlrange.T)
        mj.mj_step(m, d)
        if i >= settle:
            peak = max(peak, math.degrees(math.acos(np.clip(
                1-2*(d.qpos[4]**2+d.qpos[5]**2), -1., 1.))))
            lateral = max(lateral, abs(d.qpos[1]-start[1]))
    x = d.qpos[0]-start[0]
    speed = np.linalg.norm(d.qvel[:2])
    print(f'{seconds}s WALK, x={x:.4f} m, max lateral={lateral:.4f} m, '
          f'peak tilt={peak:.3f} deg, end speed={speed:.4f} m/s')
    if not (x >= (.2 if seconds == 1 else 2.) and lateral <= .45 and peak <= 35 and speed < .1):
        raise ValueError('Offline bridge regression failed')


if __name__ == '__main__':
    for duration in (1, 5):
        run(duration)
