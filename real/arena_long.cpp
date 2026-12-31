#include "avoid_long.hpp"
#include <mujoco/mujoco.h>
#include <iostream>
#include <iomanip>
#include <sstream>
#include <string>
#include <random>
using namespace std;

// Same multi-layer 10 Hz range sensor as arena.cpp, returning points in leveled body frame
vector<BodyHit> sense_body(mjModel *m, mjData *d, double yaw, mt19937 &rng, double dropout) {
    const mjtByte groups[6] = {0, 0, 0, 0, 1, 1};
    double cy = cos(yaw), sy = sin(yaw);
    double ox = 0.30 * cy, oy = 0.30 * sy;
    double origin[3] = {d->qpos[0] + ox, d->qpos[1] + oy, d->qpos[2]};
    vector<BodyHit> hits;
    normal_distribution<double> noise(0, 0.009);
    uniform_real_distribution<double> lost(0, 1);
    double down[3] = {0, 0, -1};
    int ref;
    double ground = mj_ray(m, d, origin, down, groups, 1, 1, &ref, nullptr) + 0.16 * noise(rng);
    for (int deg = -106; deg <= 106; deg += 2) {
        double a_body = deg * M_PI / 180.0;
        double a_world = yaw + a_body;
        double cw = cos(a_world), sw = sin(a_world);
        double best = 5.0;
        for (double dz : {-.43,-.28,-.20,-.17,-.15,-.14,-.13,-.12,-.11,-.10,-.09,-.08,-.04,0.,.09,.20}) {
            double v[3] = {cw, sw, dz};
            int id = -1;
            double length = sqrt(1 + dz * dz);
            for (double &comp : v) comp /= length;
            double r = mj_ray(m, d, origin, v, groups, 1, 1, &id, nullptr) / length;
            if (r <= 0) continue;
            r += noise(rng);
            if (ground + r * dz < max(.015, .003 + .052 * abs(dz))) continue;
            if (id >= 0 && r > 0 && r < best && lost(rng) > dropout) best = r;
        }
        if (best < 5.0) {
            hits.push_back({0.30 + best * cos(a_body), best * sin(a_body)});
        }
    }
    return hits;
}

int main(int argc, char **argv) {
    if (argc < 2) return 1;
    char err[1000];
    auto m = mj_loadXML(argv[1], nullptr, err, sizeof(err));
    if (!m) { cerr << err; return 2; }
    auto d = mj_makeData(m);
    int iq = m->sensor_adr[mj_name2id(m, mjOBJ_SENSOR, "imu_quat")];
    int ig = m->sensor_adr[mj_name2id(m, mjOBJ_SENSOR, "imu_gyro")];
    string row;
    while (getline(cin, row)) {
        Policy gait{};
        AvoidLong nav;
        auto &p = gait.p;
        int seed, steering, delay;
        double loss, stopAt, blindAt, friction, maxT = 10.0;
        istringstream in(row);
        in >> p.hz >> p.duty >> p.height >> p.lift >> p.reach >> p.trim >> p.kp >> p.kd
           >> p.spread >> p.turn >> p.rollgain >> p.phaseShift >> p.catchGain >> p.widen >> p.crouch;
        in >> seed >> steering >> delay >> loss >> stopAt >> blindAt >> friction;
        if (in >> maxT) nav.max_t = maxT;
        mt19937 rng(seed);
        mj_resetDataKeyframe(m, d, mj_name2id(m, mjOBJ_KEY, "home"));
        for (int j = 0; j < m->ngeom; j++) m->geom_friction[3 * j] = m->geom_bodyid[j] ? min(.6, friction) : friction;
        mj_forward(m, d);
        bool contact = false;
        double peak = 0, lateral = 0, halt = -1, haltX = 0, haltY = 0, overshoot = 0;
        Command history[16];
        int total_steps = int(round((nav.max_t + 1.0) / 0.002));
        for (int i = 0; i < total_steps; i++) {
            double t = i * 0.002;
            const auto q = d->sensordata + iq;
            double yaw = atan2(2 * (q[0] * q[3] + q[1] * q[2]), 1 - 2 * (q[2] * q[2] + q[3] * q[3]));
            if (i % 50 == 0 && t < blindAt) {
                auto hits = sense_body(m, d, yaw, rng, loss);
                nav.scan(t, yaw, hits, steering);
            }
            nav.update(t, stopAt);
            if (nav.latched && halt < 0) { halt = t; haltX = d->qpos[0]; haltY = d->qpos[1]; }
            if (halt >= 0) overshoot = max(overshoot, hypot(d->qpos[0] - haltX, d->qpos[1] - haltY));
            history[i % 16] = gait.step(t, q, d->sensordata + ig, nav.drive, nav.heading);
            for (int j = 0; j < 12; j++) {
                auto goal = history[max(0, i - delay) % 16].q[j];
                d->ctrl[j] = clamp(p.kp * (goal - d->qpos[7 + j]) - p.kd * d->qvel[6 + j],
                                   m->actuator_ctrlrange[2 * j], m->actuator_ctrlrange[2 * j + 1]);
            }
            for (int j = 0; j < d->ncon; j++)
                for (int id : d->contact[j].geom)
                    if (id >= 0 && m->geom_group[id] == 4) contact = true;
            double angle = acos(clamp(1 - 2 * (q[1] * q[1] + q[2] * q[2]), -1., 1.)) * 180 / M_PI;
            peak = max(peak, angle);
            lateral = max(lateral, abs(d->qpos[1]));
            mj_step(m, d);
        }
        cout << setprecision(9) << d->qpos[0] << " " << d->qpos[1] << " " << peak << " " << lateral
             << " " << contact << " " << int(nav.state) << " " << halt << " " << overshoot
             << " " << hypot(d->qvel[0], d->qvel[1]) << endl;
    }
    mj_deleteData(d); mj_deleteModel(m);
}
