#include <cstdint>
#include <cstring>
#include "../policy.hpp"

extern "C" {

static Policy g_policy{};

void v0_init(const double* params15) {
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
}

void v0_reset_yaw(const double* quat4) {
    double w = quat4[0], x = quat4[1], y = quat4[2], z = quat4[3];
    g_policy.yaw0 = std::atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z));
    g_policy.alert = 0.0;
}

void v0_step(double t, const double* quat4, const double* gyro3,
             double drive, double heading, double* out_q12) {
    Command c = g_policy.step(t, quat4, gyro3, drive, heading);
    for (int i = 0; i < 12; ++i) out_q12[i] = c.q[i];
}

uint32_t unitree_crc32_core(const uint32_t* ptr, uint32_t len_words) {
    uint32_t xbit = 0;
    uint32_t data = 0;
    uint32_t CRC32 = 0xFFFFFFFFu;
    const uint32_t dwPolynomial = 0x04c11db7u;
    for (uint32_t i = 0; i < len_words; ++i) {
        xbit = 1u << 31;
        data = ptr[i];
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
