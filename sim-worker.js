import load_mujoco from './mujoco_wasm.js';

const SELECTED_VERSION = 10453;
const Rule = {
  Accelerate: 1, SmoothPitch: 2, ShortenRear: 4, Damper: 8,
  Uphill: 16, WideArc: 32, LateSet: 64, ForwardPlant: 128,
  InhibitRoll: 256, DampedYaw: 512, SplitLegs: 1024, Downhill: 2048,
  ToeMemory: 4096, InertialLead: 8192, Retract: 16384, Boost: 32768,
};

const clamp = (x, a, b) => (x < a ? a : x > b ? b : x);
const rem = (a, b) => a - Math.round(a / b) * b;
const smooth = s => { s = clamp(s, 0, 1); return s * s * (3 - 2 * s); };

function makeRng(seed) {
  let a = (seed >>> 0) || 1;
  const next = () => {
    a = (a + 0x6D2B79F5) >>> 0;
    let t = Math.imul(a ^ (a >>> 15), 1 | a);
    t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t;
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
  let spare = null;
  const gauss = (sigma) => {
    if (spare !== null) { const v = spare; spare = null; return v * sigma; }
    let u = 0, v = 0;
    while (u === 0) u = next();
    while (v === 0) v = next();
    const r = Math.sqrt(-2 * Math.log(u));
    spare = r * Math.sin(2 * Math.PI * v);
    return r * Math.cos(2 * Math.PI * v) * sigma;
  };
  return { next, gauss };
}

class Policy {
  constructor(arr15) {
    this.hz = arr15[0]; this.duty = arr15[1]; this.height = arr15[2];
    this.lift = arr15[3]; this.reach = arr15[4]; this.trim = arr15[5];
    this.kp = arr15[6]; this.kd = arr15[7]; this.spread = arr15[8];
    this.turn = arr15[9]; this.rollgain = arr15[10]; this.phaseShift = arr15[11];
    this.catchGain = arr15[12]; this.widen = arr15[13]; this.crouch = arr15[14];
    this.yaw0 = 0;
    this.alert = 0;
  }
  step(t, sens, iq, ig, drive = -1, heading = 0, out = new Float64Array(12)) {
    const w = sens[iq], x = sens[iq + 1], y = sens[iq + 2], z = sens[iq + 3];
    const yaw = Math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z));
    if (t === 0) this.yaw0 = yaw;
    const yawError = rem(yaw - this.yaw0 - heading, 2 * Math.PI);
    const roll = Math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y));
    const amp = drive >= 0 ? clamp(drive, 0, 1) : clamp(Math.min((t - 1) * 4, (6.5 - t) * 4), 0, 1);
    const lean = roll + 0.085 * sens[ig];
    this.alert = Math.max(0.993 * this.alert, clamp((Math.abs(lean) - 0.06) * 4, 0, 1));
    for (let leg = 0; leg < 4; leg++) {
      const side = leg % 2 ? -1 : 1;
      let u = (t - 1) * this.hz + (leg === 0 || leg === 3 ? 0 : 0.5);
      u -= Math.floor(u);
      const stance = u < this.duty;
      const s = stance ? u / this.duty : (u - this.duty) / (1 - this.duty);
      let v = u + this.phaseShift; v -= Math.floor(v);
      const arc = v < this.duty ? 0 : Math.pow(Math.sin(Math.PI * (v - this.duty) / (1 - this.duty)), 2);
      const step = this.reach + side * clamp(this.turn * (yawError + 0.065 * sens[ig + 2]), -0.048, 0.048);
      const dx = this.trim + amp * step * (stance ? 1 - 2 * s : -Math.cos(Math.PI * s));
      const h = this.height - this.crouch * this.alert - amp * this.lift * arc
        - side * this.rollgain * clamp(roll + 0.04 * sens[ig], -0.3, 0.3);
      const knee = -2 * Math.acos(clamp(Math.hypot(h, dx) / 0.426, 0.2, 0.995));
      out[3 * leg] = side * (this.spread + this.alert * this.widen)
        - clamp(lean * this.catchGain, -0.38, 0.38) * (0.15 + 0.85 * arc);
      out[3 * leg + 1] = -Math.atan2(dx, h) - 0.5 * knee;
      out[3 * leg + 2] = knee;
    }
    const a = clamp(t / 0.55, 0, 1);
    for (let j = 0; j < 12; j++) {
      out[j] = a * out[j] + (1 - a) * (j % 3 === 0 ? 0 : j % 3 === 1 ? 0.9 : -1.8);
    }
    return out;
  }
}

class TerrainPolicy extends Policy {
  constructor(arr15) {
    super(arr15);
    this.filteredPitch = 0;
    this.previous = new Float64Array(12);
    this.snag = 0;
  }
  actReflex(mask, t, amp, cmd, pitch, sens, ig, qpos, oldLift) {
    const descent = clamp(pitch * 6, 0, 1);
    const climb = clamp(-pitch * 6, 0, 1);
    let block = 0;
    for (let leg = 0; leg < 4; leg++) {
      const j = leg * 3;
      const front = leg < 2;
      let u = (t - 1) * this.hz + ((leg === 0 || leg === 3) ? 0 : 0.5);
      u -= Math.floor(u);
      const a = cmd[j + 1], b = cmd[j + 2];
      let dx = -0.213 * (Math.sin(a) + Math.sin(a + b));
      let h = 0.213 * (Math.cos(a) + Math.cos(a + b));
      let v = u + this.phaseShift; v -= Math.floor(v);
      const arc = v >= this.duty ? Math.pow(Math.sin(Math.PI * (v - this.duty) / (1 - this.duty)), 2) : 0;
      const stride = u < this.duty ? 1 - 2 * u / this.duty : -Math.cos(Math.PI * (u - this.duty) / (1 - this.duty));
      const s = (u - this.duty) / (1 - this.duty);
      const actual = -0.213 * (Math.sin(qpos[7 + j + 1]) + Math.sin(qpos[7 + j + 1] + qpos[7 + j + 2]));
      if (s > 0.68 && s < 0.98) block = Math.max(block, dx - actual);
      const reach = dx - this.trim - amp * this.reach * stride;
      if (mask & Rule.DampedYaw) dx -= 0.55 * reach;
      if (mask & Rule.InhibitRoll) cmd[j] = 0.3 * cmd[j] + 0.7 * (leg % 2 ? -1 : 1) * this.spread;
      if (mask & Rule.Accelerate) dx += amp * 0.027 * stride;
      if (mask & Rule.Boost) dx += amp * 0.019 * stride * (1 - descent);
      if (mask & Rule.SmoothPitch) dx += amp * clamp(0.26 * pitch, -0.045, 0.086);
      if (mask & Rule.Damper) dx += amp * clamp(0.019 * sens[ig + 1], -0.045, 0.045);
      if (mask & Rule.Uphill) dx += amp * climb * (0.022 * stride - 0.018);
      if (mask & Rule.Downhill) dx += amp * descent * (0.036 - 0.025 * stride);
      if (mask & Rule.ForwardPlant) dx += amp * 0.038;
      if (mask & Rule.ShortenRear) h += amp * 0.024 * descent * (front ? 1 : -1);
      let active = oldLift ? 0 : 1;
      if (mask & Rule.SplitLegs) active *= 1 - 0.85 * descent;
      if (mask & Rule.ToeMemory) active *= clamp(this.snag + climb, 0, 1);
      const rise = (mask & Rule.LateSet) ? 0.51 : 0.42;
      const end = (mask & Rule.LateSet) ? 0.99 : 0.84;
      const clearance = smooth((s + 0.10) / rise) * smooth((end - s) / 0.32);
      if (mask & Rule.Retract) dx -= active * amp * 0.04 * clearance * (1 - 2 * s);
      h += amp * active * (this.lift * arc - ((mask & Rule.WideArc) ? 0.129 : 0.085) * clearance);
      const knee = -2 * Math.acos(clamp(Math.hypot(h, dx) / 0.426, 0.24, 0.99));
      cmd[j + 1] = -Math.atan2(dx, h) - knee * 0.5;
      cmd[j + 2] = knee;
      if (mask & Rule.InertialLead) {
        for (let k = j + 1; k <= j + 2; k++) {
          const target = cmd[k];
          if (t > 0) cmd[k] += amp * clamp(0.014 * (target - this.previous[k]) / 0.002, -0.22, 0.22);
          this.previous[k] = target;
        }
      }
      cmd[j + 1] = clamp(cmd[j + 1], -0.48, 2.5);
      cmd[j + 2] = clamp(cmd[j + 2], -2.70, -0.85);
    }
    this.snag = Math.max(0.998 * this.snag, clamp((block - 0.060) * 22, 0, 1));
    return cmd;
  }
  control(version, t, sens, iq, ig, qpos, out = new Float64Array(12)) {
    this.step(t, sens, iq, ig, -1, 0, out);
    if (version === 0) return out;
    const pitch = Math.asin(clamp(2 * (sens[iq] * sens[iq + 2] - sens[iq + 3] * sens[iq + 1]), -1, 1));
    this.filteredPitch += 0.045 * (pitch - this.filteredPitch);
    const ahead = this.filteredPitch + 0.07 * sens[ig + 1];
    const amp = clamp(Math.min((t - 1) * 4, (6.5 - t) * 4), 0, 1);
    if (version === 4 || version === 5) {
      return this.actReflex(SELECTED_VERSION - 100, t, amp, out, this.filteredPitch, sens, ig, qpos, version === 4);
    }
    for (let leg = 0; leg < 4; leg++) {
      const j = 3 * leg;
      const a = out[j + 1], b = out[j + 2];
      let dx = -0.213 * (Math.sin(a) + Math.sin(a + b));
      let h = 0.213 * (Math.cos(a) + Math.cos(a + b));
      let phase = (t - 1) * this.hz + ((leg === 0 || leg === 3) ? 0 : 0.5);
      phase -= Math.floor(phase);
      dx += amp * clamp(0.30 * ahead, -0.055, 0.105);
      if (version >= 2) {
        const s = (phase - this.duty) / (1 - this.duty);
        const lift = smooth((s + 0.16) / 0.38) * smooth((1.08 - s) / 0.33);
        let old = phase + this.phaseShift; old -= Math.floor(old);
        if (old >= this.duty) h += amp * this.lift * Math.pow(Math.sin(Math.PI * (old - this.duty) / (1 - this.duty)), 2);
        h -= amp * 0.111 * lift;
      }
      const knee = -2 * Math.acos(clamp(Math.hypot(h, dx) / 0.426, 0.235, 0.99));
      out[j + 1] = -Math.atan2(dx, h) - knee * 0.5;
      out[j + 2] = knee;
      if (version >= 3) {
        for (let k = j + 1; k <= j + 2; k++) {
          const target = out[k];
          if (t > 0) out[k] += amp * clamp(0.022 * (target - this.previous[k]) / 0.002, -0.29, 0.29);
          this.previous[k] = target;
        }
      }
    }
    return out;
  }
}

class Avoid {
  constructor() {
    this.state = 0; // Ready
    this.side = 0; this.clearFrames = 0;
    this.desired = 0; this.heading = 0; this.drive = 0;
    this.lastScan = -10; this.nearest = 6; this.latched = false;
  }
  stop(reason) {
    if (!this.latched) { this.latched = true; this.state = reason; }
  }
  scan(t, pts, steering) {
    this.lastScan = t;
    if (this.latched) return;
    this.nearest = 6;
    let lo = 10, hi = -10;
    for (let i = 0; i < pts.length; i += 2) {
      const x = pts[i], y = pts[i + 1];
      if (x > 0.12 && Math.abs(y) < 0.40) this.nearest = Math.min(x, this.nearest);
      if (x > 0.12 && x < 2.65 && Math.abs(y) < 1.5) {
        if (y < lo) lo = y;
        if (y > hi) hi = y;
      }
    }
    if (this.nearest < 0.80) { this.stop(4); return; }
    if (this.nearest < 2.25) {
      if (!steering || (lo < -0.82 && hi > 0.82)) { this.stop(4); return; }
      if (!this.side) {
        const clearance = (dir) => {
          let margin = 1;
          for (let i = 0; i < pts.length; i += 2) {
            const x = pts[i], y = pts[i + 1];
            if (x > 0.4 && x < 3.95) margin = Math.min(margin, Math.abs(y - dir * Math.min(0.92, 0.52 * x)));
          }
          return margin;
        };
        this.side = clearance(1) > clearance(-1) ? 1 : -1;
      }
      this.clearFrames = 0;
    } else if (++this.clearFrames >= 3) {
      this.side = 0;
    }
    this.desired = 0.66 * this.side;
    if (t >= 1) this.state = this.side > 0 ? 2 : this.side < 0 ? 3 : 1;
  }
  update(t, manual) {
    if (t >= manual) this.stop(6);
    if (t >= 10) this.stop(7);
    if (t - this.lastScan > 0.25) this.stop(5);
    this.heading += clamp(this.desired - this.heading, -0.003, 0.003);
    this.drive = clamp(this.drive + ((t >= 1 && !this.latched) ? 0.008 : -0.014), 0, 1);
  }
}

let mj = null;
let baseXml = null;
let configs = null;
let flatModel = null;
let flatData = null;

async function ensureInit() {
  if (mj) return;
  const [mod, xmlRes, cfgRes] = await Promise.all([
    load_mujoco(),
    fetch('./data/go2_base.xml').then(r => r.text()),
    fetch('./data/configs.json').then(r => r.json()),
  ]);
  mj = mod;
  baseXml = xmlRes;
  configs = cfgRes;
  try { mj.FS.mkdir('/work'); } catch {}
}

function buildXml(spans, boxes = []) {
  let extras = '';
  spans.forEach(([a, b, h, k], i) => {
    const angle = Math.atan2(k - h, b - a);
    const len = Math.hypot(b - a, k - h);
    const cx = (a + b) / 2 + 0.35 * Math.sin(angle);
    const cz = (h + k) / 2 - 0.35 * Math.cos(angle);
    const grp = boxes.length || spans.length === 1 ? ' group="5"' : '';
    extras += `<geom name="slab${i}" type="box"${grp} size="${len / 2} 4 0.35" pos="${cx} 0 ${cz}" euler="0 ${-angle} 0"/>`;
  });
  for (const [x, y, a, b, h] of boxes) {
    extras += `<geom type="box" group="4" size="${a / 2} ${b / 2} ${h / 2}" pos="${x} ${y} ${h / 2}"/>`;
  }
  return baseXml.replace('<worldbody>', '<worldbody>' + extras);
}

function getFlatModel() {
  if (!flatModel) {
    mj.FS.writeFile('/work/flat.xml', buildXml([[-6, 12, 0, 0]]));
    flatModel = mj.MjModel.loadFromXML('/work/flat.xml');
    flatData = new mj.MjData(flatModel);
  }
  return [flatModel, flatData];
}

function okFlat(a) {
  const [x, y, t, h, z, , dr, , end, speed] = a;
  return x >= 2 && y <= 0.45 && t <= 35 && h <= 30 && z >= 0.17 && dr <= 0.18 && end >= 0.21 && Math.abs(speed) < 0.1;
}

function runSim(m, d, params15, env, version = 0, spans = null) {
  const [friction, fx, fy, pushT, delay, r0, p0] = env;
  const key = mj.mj_name2id(m, mj.mjtObj.mjOBJ_KEY.value, 'home');
  const iq = m.sensor_adr[mj.mj_name2id(m, mj.mjtObj.mjOBJ_SENSOR.value, 'imu_quat')];
  const ig = m.sensor_adr[mj.mj_name2id(m, mj.mjtObj.mjOBJ_SENSOR.value, 'imu_gyro')];
  const body = 1;
  for (let i = 0; i < m.ngeom; i++) {
    m.geom_friction[3 * i] = m.geom_bodyid[i] === 0 ? friction : Math.min(0.6, friction);
  }
  mj.mj_resetDataKeyframe(m, d, key);
  // mju_euler2Quat([r0, p0, 0], "xyz")
  const cr = Math.cos(r0 * 0.5), sr = Math.sin(r0 * 0.5);
  const cp = Math.cos(p0 * 0.5), sp = Math.sin(p0 * 0.5);
  d.qpos[3] = cr * cp; d.qpos[4] = sr * cp; d.qpos[5] = cr * sp; d.qpos[6] = sr * sp;
  mj.mj_forward(m, d);

  const heightAt = (x) => {
    if (!spans || !spans.length) return 0;
    for (const [a, b, h, k] of spans) {
      if (x < b) return h + (k - h) * clamp((x - a) / (b - a), 0, 1);
    }
    return spans[spans.length - 1][3];
  };

  const pol = new TerrainPolicy(params15);
  const history = Array.from({ length: 50 }, () => new Float64Array(12));
  const nbody = m.nbody;
  const stride = 4 + 7 * nbody;
  const frames = new Float32Array(375 * stride);
  const pushStart = Math.round(500 * pushT);
  const pushEnd = pushStart + 50;

  let x0 = 0, y0 = 0, tilt = 0, minZ = 1, lat = 0, yaw = 0, after = 0, work = 0, delta = 0;
  for (let i = 0; i < 3750; i++) {
    const t = 0.002 * i;
    pol.control(version, t, d.sensordata, iq, ig, d.qpos, history[i % 50]);
    const u = history[Math.max(i - delay, 0) % 50];
    for (let j = 0; j < 12; j++) {
      const ctrl = clamp(pol.kp * (u[j] - d.qpos[7 + j]) - pol.kd * d.qvel[6 + j],
        m.actuator_ctrlrange[2 * j], m.actuator_ctrlrange[2 * j + 1]);
      d.ctrl[j] = ctrl;
      work += 0.002 * Math.abs(ctrl * d.qvel[6 + j]);
    }
    const push = i >= pushStart && i < pushEnd;
    d.xfrc_applied[6 * body] = push ? fx : 0;
    d.xfrc_applied[6 * body + 1] = push ? fy : 0;
    const q = d.qpos;
    const angle = Math.acos(clamp(1 - 2 * (q[4] * q[4] + q[5] * q[5]), -1, 1)) * 180 / Math.PI;
    if (i % 10 === 0) {
      const fi = (i / 10) * stride;
      frames[fi] = t;
      frames[fi + 1] = angle;
      frames[fi + 2] = push ? fx : 0;
      frames[fi + 3] = push ? fy : 0;
      frames.set(d.xpos, fi + 4);
      frames.set(d.xquat, fi + 4 + 3 * nbody);
    }
    if (i === 500) { x0 = q[0]; y0 = q[1]; }
    if (i === 3250) after = q[0];
    if (angle > tilt) tilt = angle;
    const relZ = q[2] - heightAt(q[0]);
    if (relZ < minZ) minZ = relZ;
    if (i >= 500) {
      lat = Math.max(lat, Math.abs(q[1] - y0));
      yaw = Math.max(yaw, Math.abs(Math.atan2(2 * (q[3] * q[6] + q[4] * q[5]), 1 - 2 * (q[5] * q[5] + q[6] * q[6]))) * 180 / Math.PI);
    }
    if (i % 25 === 0 && i >= 750 && i < 3250) delta += Math.abs(d.qvel[0] - 0.5) * 0.05;
    mj.mj_step(m, d);
  }
  const metrics = [
    d.qpos[0] - x0, lat, tilt, yaw, minZ, work, Math.abs(d.qpos[0] - after),
    delta, d.qpos[2] - heightAt(d.qpos[0]), d.qvel[0],
  ];
  if (spans) {
    mj.mj_forward(m, d);
    let tail = 10;
    for (const name of ['FL', 'FR', 'RL', 'RR']) {
      const id = mj.mj_name2id(m, mj.mjtObj.mjOBJ_GEOM.value, name);
      if (id >= 0) tail = Math.min(tail, d.geom_xpos[3 * id]);
    }
    metrics.push(tail, d.time);
  }
  return { metrics, frames };
}

function runTrial({ policy, mu, fx, fy, time, delay }) {
  const [m, d] = getFlatModel();
  const env = [mu, fx, fy, time, delay, 0, 0];
  const { metrics, frames } = runSim(m, d, configs[policy], env, 0, null);
  return {
    meta: { policy, env, metrics, ok: okFlat(metrics) },
    buffer: frames.buffer,
  };
}

function runCourse({ caseData, version }) {
  const xml = buildXml(caseData.spans);
  mj.FS.writeFile('/work/course.xml', xml);
  const m = mj.MjModel.loadFromXML('/work/course.xml');
  const d = new mj.MjData(m);
  try {
    const { metrics, frames } = runSim(m, d, configs.reflex, caseData.env, version, caseData.spans);
    const tail = metrics[10];
    const ok = okFlat(metrics) && tail >= caseData.spans[caseData.spans.length - 1][0];
    return {
      meta: { env: caseData.env, spans: caseData.spans, ok, metrics },
      buffer: frames.buffer,
    };
  } finally {
    d.delete();
    m.delete();
  }
}

const DZ_LAYERS = [-.43, -.28, -.20, -.17, -.15, -.14, -.13, -.12, -.11, -.10, -.09, -.08, -.04, 0, .09, .20];
const RAY_GROUPS = [0, 0, 0, 0, 1, 1];
const DOWN_VEC = [0, 0, -1];

function runAvoid({ caseData, steer, stop }) {
  const xml = buildXml([[-7, 16, 0, 0]], caseData.boxes);
  mj.FS.writeFile('/work/avoid.xml', xml);
  const m = mj.MjModel.loadFromXML('/work/avoid.xml');
  const d = new mj.MjData(m);
  try {
    const key = mj.mj_name2id(m, mj.mjtObj.mjOBJ_KEY.value, 'home');
    const iq = m.sensor_adr[mj.mj_name2id(m, mj.mjtObj.mjOBJ_SENSOR.value, 'imu_quat')];
    const ig = m.sensor_adr[mj.mj_name2id(m, mj.mjtObj.mjOBJ_SENSOR.value, 'imu_gyro')];
    const friction = caseData.mu;
    for (let j = 0; j < m.ngeom; j++) {
      m.geom_friction[3 * j] = m.geom_bodyid[j] ? Math.min(0.6, friction) : friction;
    }
    mj.mj_resetDataKeyframe(m, d, key);
    mj.mj_forward(m, d);

    const gait = new Policy(configs.reflex);
    const nav = new Avoid();
    const rng = makeRng(caseData.seed);
    const stopAt = stop >= 0 ? Math.min(caseData.manual, stop * 0.02) : caseData.manual;
    const blindAt = caseData.blind;
    const loss = caseData.loss;
    const delay = caseData.delay;
    const nbody = m.nbody;
    const stride = 4 + 7 * nbody;
    const totalFloats = 550 * stride + 110 * 214;
    const out = new Float32Array(totalFloats);
    const scansOffset = 550 * stride;
    out.fill(NaN, scansOffset);

    const history = Array.from({ length: 16 }, () => new Float64Array(12));
    const geomid = new Int32Array(1);
    let contact = false, peak = 0, lateral = 0, halt = -1, haltX = 0, haltY = 0, overshoot = 0;

    for (let i = 0; i < 5500; i++) {
      const t = i * 0.002;
      const s = d.sensordata;
      const yaw = Math.atan2(2 * (s[iq] * s[iq + 3] + s[iq + 1] * s[iq + 2]), 1 - 2 * (s[iq + 2] * s[iq + 2] + s[iq + 3] * s[iq + 3]));
      if (i % 50 === 0 && t < blindAt) {
        const ox = 0.30 * Math.cos(yaw), oy = 0.30 * Math.sin(yaw);
        const origin = [d.qpos[0] + ox, d.qpos[1] + oy, d.qpos[2]];
        const ground = mj.mj_ray(m, d, origin, DOWN_VEC, RAY_GROUPS, 1, 1, geomid) + 0.16 * rng.gauss(0.009);
        const hits = [];
        const scanIdx = (i / 50) * 214;
        let ptr = 0;
        for (let deg = -106; deg <= 106; deg += 2) {
          const a = yaw + deg * Math.PI / 180;
          const ca = Math.cos(a), sa = Math.sin(a);
          let best = 5;
          for (let li = 0; li < DZ_LAYERS.length; li++) {
            const dz = DZ_LAYERS[li];
            const len = Math.sqrt(1 + dz * dz);
            const rRaw = mj.mj_ray(m, d, origin, [ca / len, sa / len, dz / len], RAY_GROUPS, 1, 1, geomid);
            if (rRaw <= 0) continue;
            const r = rRaw / len + rng.gauss(0.009);
            if (ground + r * dz < Math.max(0.015, 0.003 + 0.052 * Math.abs(dz))) continue;
            if (geomid[0] >= 0 && r > 0 && r < best && rng.next() > loss) best = r;
          }
          if (best < 5) {
            const hx = ox + best * ca, hy = oy + best * sa;
            hits.push(hx, hy);
            if (ptr < 214) {
              out[scansOffset + scanIdx + ptr++] = hx + d.qpos[0];
              out[scansOffset + scanIdx + ptr++] = hy + d.qpos[1];
            }
          }
        }
        nav.scan(t, hits, !!steer);
      }
      nav.update(t, stopAt);
      if (nav.latched && halt < 0) { halt = t; haltX = d.qpos[0]; haltY = d.qpos[1]; }
      if (halt >= 0) overshoot = Math.max(overshoot, Math.hypot(d.qpos[0] - haltX, d.qpos[1] - haltY));
      gait.step(t, s, iq, ig, nav.drive, nav.heading, history[i % 16]);
      const goal = history[Math.max(0, i - delay) % 16];
      for (let j = 0; j < 12; j++) {
        d.ctrl[j] = clamp(gait.kp * (goal[j] - d.qpos[7 + j]) - gait.kd * d.qvel[6 + j],
          m.actuator_ctrlrange[2 * j], m.actuator_ctrlrange[2 * j + 1]);
      }
      for (let j = 0; j < d.ncon; j++) {
        const c = d.contact.get(j);
        const g1 = c.geom1, g2 = c.geom2;
        c.delete();
        if ((g1 >= 0 && m.geom_group[g1] === 4) || (g2 >= 0 && m.geom_group[g2] === 4)) contact = true;
      }
      const angle = Math.acos(clamp(1 - 2 * (s[iq + 1] * s[iq + 1] + s[iq + 2] * s[iq + 2]), -1, 1)) * 180 / Math.PI;
      if (angle > peak) peak = angle;
      const latNow = Math.abs(d.qpos[1]);
      if (latNow > lateral) lateral = latNow;
      if (i % 10 === 0) {
        const fi = (i / 10) * stride;
        out[fi] = t;
        out[fi + 1] = angle;
        out[fi + 2] = nav.state;
        out[fi + 3] = nav.nearest;
        out.set(d.xpos, fi + 4);
        out.set(d.xquat, fi + 4 + 3 * nbody);
      }
      mj.mj_step(m, d);
    }

    const metrics = [
      d.qpos[0], d.qpos[1], peak, lateral, contact ? 1 : 0,
      nav.state, halt, overshoot, Math.hypot(d.qvel[0], d.qvel[1]),
    ];
    let ok = true;
    const [x, , pt, lat, hit, st, ht, dr, spd] = metrics;
    if (hit || pt > 35 || spd > 0.1 || dr > 0.22) ok = false;
    else if (stopAt < 10 && stopAt < blindAt) ok = (st === 6);
    else if (caseData.kind === 'loss') ok = (st === 5 && ht - blindAt <= 0.26);
    else if (caseData.kind === 'wall') ok = (st === 4 && x + 0.35 < caseData.boxes[0][0] - 0.1);
    else {
      let finish = 3.5;
      for (const b of caseData.boxes) finish = Math.max(finish, b[0] + b[2] / 2 + 0.34);
      ok = (st === 7 && x >= finish && lat < 1.65);
    }
    return {
      meta: { boxes: caseData.boxes, ok, metrics, kind: caseData.kind },
      buffer: out.buffer,
    };
  } finally {
    d.delete();
    m.delete();
  }
}

self.onmessage = async (ev) => {
  const { id, type, payload } = ev.data;
  try {
    const first = !mj;
    if (first) self.postMessage({ id, status: 'loading_wasm' });
    await ensureInit();
    if (first) self.postMessage({ id, status: 'running' });
    let result;
    if (type === 'trial') result = runTrial(payload);
    else if (type === 'course') result = runCourse(payload);
    else if (type === 'avoid') result = runAvoid(payload);
    else throw new Error('Unknown sim type: ' + type);
    self.postMessage({ id, ok: true, meta: result.meta, buffer: result.buffer }, [result.buffer]);
  } catch (err) {
    self.postMessage({ id, ok: false, error: String(err && err.stack || err) });
  }
};
