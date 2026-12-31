#include <cstdint>
#include <cmath>
#include <vector>
#include <algorithm>
#include "avoid_long.hpp"

extern "C" {

static Policy g_policy{};
static AvoidLong g_nav{};

void avoid_init(const double* params15, double max_t, int latch_blocked) {
    g_policy = Policy{};
    auto& p = g_policy.p;
    p.hz         = params15[0];
    p.duty       = params15[1];
    p.height     = params15[2];
    p.lift       = params15[3];
    p.reach      = params15[4];
    p.trim       = params15[5];
    p.kp         = params15[6];
    p.kd         = params15[7];
    p.spread     = params15[8];
    p.turn       = params15[9];
    p.rollgain   = params15[10];
    p.phaseShift = params15[11];
    p.catchGain  = params15[12];
    p.widen      = params15[13];
    p.crouch     = params15[14];

    g_nav = AvoidLong{};
    g_nav.max_t = max_t;
    g_nav.latch_blocked = (latch_blocked != 0);
}

void avoid_reset_yaw(const double* quat4) {
    double w = quat4[0], x = quat4[1], y = quat4[2], z = quat4[3];
    g_policy.yaw0 = std::atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z));
    g_policy.alert = 0.0;
}

// Convert raw PointCloud2 XYZ float32 triplets into denoised 2-deg BodyHits and feed AvoidLong::scan.
// Uses exact quaternion leveling (yaw-stripped R_world_body) + adaptive floor estimation.
int avoid_scan_raw_cloud(double t, const double* quat4,
                         const float* xyz, int n_pts,
                         double lidar_pitch, double lidar_x_off, double lidar_y_off, double lidar_z_off,
                         double floor_margin, double z_max_obs,
                         int steering, int min_bin_pts,
                         double* out_nearest, double* out_delta, int* out_state, double* out_zfloor) {
    double w = quat4[0], qx = quat4[1], qy = quat4[2], qz = quat4[3];
    double qnorm = std::sqrt(w*w + qx*qx + qy*qy + qz*qz);
    if (qnorm > 1e-6) { w /= qnorm; qx /= qnorm; qy /= qnorm; qz /= qnorm; }

    // R_world_body from unit quaternion [w, x, y, z]
    double r00 = 1.0 - 2.0*(qy*qy + qz*qz), r01 = 2.0*(qx*qy - w*qz),       r02 = 2.0*(qx*qz + w*qy);
    double r10 = 2.0*(qx*qy + w*qz),        r11 = 1.0 - 2.0*(qx*qx + qz*qz), r12 = 2.0*(qy*qz - w*qx);
    double r20 = 2.0*(qx*qz - w*qy),        r21 = 2.0*(qy*qz + w*qx),       r22 = 1.0 - 2.0*(qx*qx + qy*qy);

    double yaw = std::atan2(r10, r00);
    double yaw_rel = std::remainder(yaw - g_policy.yaw0, 2.0 * M_PI);

    // Strip yaw: R_level = R_z(-yaw) * R_world_body
    double cy = std::cos(-yaw), sy = std::sin(-yaw);
    double L00 = cy*r00 - sy*r10, L01 = cy*r01 - sy*r11, L02 = cy*r02 - sy*r12;
    double L10 = sy*r00 + cy*r10, L11 = sy*r01 + cy*r11, L12 = sy*r02 + cy*r12;
    double L20 = r20,             L21 = r21,             L22 = r22;

    double cl = std::cos(lidar_pitch), sl = std::sin(lidar_pitch);

    // Pass 1: transform points to leveled body frame and sample floor heights
    struct Pt3 { double x, y, z; };
    std::vector<Pt3> pts;
    pts.reserve(n_pts / 2 + 64);
    std::vector<double> floor_zs;
    floor_zs.reserve(2048);

    for (int i = 0; i < n_pts; ++i) {
        double lx = xyz[3 * i + 0];
        double ly = xyz[3 * i + 1];
        double lz = xyz[3 * i + 2];
        if (!std::isfinite(lx) || !std::isfinite(ly) || !std::isfinite(lz)) continue;
        double d2 = lx*lx + ly*ly + lz*lz;
        if (d2 < 0.04 || d2 > 25.0) continue;

        // LiDAR -> Go2 body frame
        double bx =  cl * lx + sl * lz + lidar_x_off;
        double by =  ly + lidar_y_off;
        double bz = -sl * lx + cl * lz + lidar_z_off;

        // Reject robot own torso, legs, cables, and rear bracket
        if (bx > -0.50 && bx < 0.38 && std::abs(by) < 0.32 && bz < 0.25) continue;
        if (bx > -0.50 && bx < 0.52 && std::abs(by) < 0.30 && bz < 0.06) continue; // exclude swinging front legs/knees

        // Exact leveled body frame
        double hx = L00*bx + L01*by + L02*bz;
        double hy = L10*bx + L11*by + L12*bz;
        double hz = L20*bx + L21*by + L22*bz;

        if (hx < 0.12 || hx > 4.5 || std::abs(hy) > 3.5) continue;
        if (hz > z_max_obs) continue;

        if (hx >= 0.55 && hx <= 2.8 && std::abs(hy) < 1.2 && hz < -0.05 && hz > -0.60) {
            floor_zs.push_back(hz);
        }
        pts.push_back({hx, hy, hz});
    }

    // Estimate floor z (5th percentile of low nearby points)
    double z_floor = -0.35;
    if (floor_zs.size() >= 30) {
        size_t k = floor_zs.size() / 20;
        std::nth_element(floor_zs.begin(), floor_zs.begin() + k, floor_zs.end());
        z_floor = clamp(floor_zs[k], -0.55, -0.12);
    }
    double z_obs_min = z_floor + floor_margin;

    // Pass 2: 2-degree angular min-range binning for obstacle points
    constexpr int NBINS = 107;
    double bin_r[NBINS], bin_x[NBINS], bin_y[NBINS];
    int bin_cnt[NBINS];
    for (int i = 0; i < NBINS; ++i) {
        bin_r[i] = 1e9; bin_x[i] = 0.0; bin_y[i] = 0.0; bin_cnt[i] = 0;
    }

    for (const auto& p : pts) {
        if (p.z < z_obs_min) continue;
        double r = std::hypot(p.x, p.y);
        if (r < 0.15 || r > 4.5) continue;
        double deg = std::atan2(p.y, p.x) * (180.0 / M_PI);
        if (deg < -107.0 || deg > 107.0) continue;
        int b = int(std::lround((deg + 106.0) * 0.5));
        if (b < 0 || b >= NBINS) continue;
        bin_cnt[b]++;
        if (r < bin_r[b]) {
            bin_r[b] = r; bin_x[b] = p.x; bin_y[b] = p.y;
        }
    }

    std::vector<BodyHit> hits;
    hits.reserve(NBINS);
    for (int i = 0; i < NBINS; ++i) {
        if (bin_cnt[i] >= min_bin_pts && bin_r[i] < 4.5) {
            hits.push_back({bin_x[i], bin_y[i]});
        }
    }

    g_nav.scan(t, yaw_rel, hits, steering != 0);
    if (out_nearest) *out_nearest = g_nav.nearest_front;
    if (out_delta) *out_delta = g_nav.chosen_delta;
    if (out_state) *out_state = int(g_nav.state);
    if (out_zfloor) *out_zfloor = z_floor;
    return int(hits.size());
}

void avoid_step_control(double t, double manual_t,
                        const double* quat4, const double* gyro3,
                        double* out_q12, double* out_drive, double* out_heading, int* out_state) {
    g_nav.update(t, manual_t);
    Command c = g_policy.step(t, quat4, gyro3, g_nav.drive, g_nav.heading);
    for (int i = 0; i < 12; ++i) out_q12[i] = c.q[i];
    if (out_drive) *out_drive = g_nav.drive;
    if (out_heading) *out_heading = g_nav.heading;
    if (out_state) *out_state = int(g_nav.state);
}

void avoid_step_stand(double t, const double* quat4, const double* gyro3, double* out_q12) {
    Command c = g_policy.step(t, quat4, gyro3, 0.0, 0.0);
    for (int i = 0; i < 12; ++i) out_q12[i] = c.q[i];
}

uint32_t unitree_crc32_core(const uint32_t* ptr, uint32_t len_words) {
    uint32_t CRC32 = 0xFFFFFFFFu;
    const uint32_t dwPolynomial = 0x04c11db7u;
    for (uint32_t i = 0; i < len_words; ++i) {
        uint32_t xbit = 1u << 31;
        uint32_t data = ptr[i];
        for (uint32_t bits = 0; bits < 32; ++bits) {
            if (CRC32 & 0x80000000u) {
                CRC32 <<= 1;
                CRC32 ^= dwPolynomial;
            } else {
                CRC32 <<= 1;
            }
            if (data & xbit) CRC32 ^= dwPolynomial;
            xbit >>= 1;
        }
    }
    return CRC32;
}

}
