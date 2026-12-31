#pragma once
#include "policy.hpp"

// A policy only sees the clock, inertial estimates and joint encoders.
struct TerrainPolicy : Policy {
    Command control(int version,double t,const double *quat,const double *gyro,
                    const double *q,const double *dq) {
        return step(t,quat,gyro);
    }
};
