#pragma once
#include "../policy.hpp"
#include <vector>
#include <cmath>
#include <algorithm>

struct BodyHit { double x, y; }; // metres in leveled robot body frame (+x fwd, +y left)
enum class LongStatus { Ready, Walk, Left, Right, Blocked, Stale, Manual, Done };

struct AvoidLong {
    LongStatus state = LongStatus::Ready;
    double desired_heading = 0.0; // world heading command relative to yaw0 (rad)
    double heading = 0.0;         // smoothed heading command to Policy::step
    double drive = 0.0;
    double last_scan = -10.0;
    double nearest_front = 6.0;
    double chosen_delta = 0.0;    // chosen body-frame steering angle (rad)
    double max_t = 10.0;          // total episode end time (walk starts at t=1.0)
    bool latch_blocked = true;
    bool latched = false;
    int blocked_frames = 0;
    int emg_streak = 0;

    void stop(LongStatus reason) {
        if (!latched) {
            latched = true;
            state = reason;
        }
    }

    // yaw_rel = current robot yaw minus yaw0 (rad)
    void scan(double t, double yaw_rel, const std::vector<BodyHit>& pts, bool steering) {
        last_scan = t;
        if (latched) return;

        // 1. Measure immediate front corridor distance (body frame)
        double front_d = 6.0;
        double emg_d = 6.0;
        for (const auto& p : pts) {
            if (p.x > 0.12 && std::abs(p.y) < 0.36) front_d = std::min(front_d, p.x);
            if (p.x > 0.12 && std::abs(p.y) < 0.24) emg_d = std::min(emg_d, p.x);
        }
        nearest_front = front_d;

        // Require 2 consecutive scans (200 ms) of emg_d < 0.48 m so 1-frame leg/cable glitches never abort
        bool emg_now = (emg_d < 0.48) || (!steering && front_d < 1.15);
        if (emg_now) {
            emg_streak++;
            if (emg_streak >= 2) {
                if (latch_blocked) {
                    stop(LongStatus::Blocked);
                    return;
                }
                blocked_frames++;
                state = LongStatus::Blocked;
                return;
            }
        } else {
            emg_streak = 0;
        }

        if (!steering) {
            chosen_delta = 0.0;
            desired_heading = 0.0;
            blocked_frames = 0;
            if (t >= 1.0) state = LongStatus::Walk;
            return;
        }

        // 2. Evaluate 35 candidate body-relative steering directions in [-85 deg, +85 deg]
        constexpr double HALF_W = 0.37;
        constexpr double LOOKAHEAD = 3.5;
        constexpr double MIN_PASS = 1.10;
        constexpr double MAX_WORLD_HEADING = 1.55; // up to +-89 deg from initial corridor

        double best_score = -1e9;
        double best_delta = 0.0;
        double best_free = 0.0;
        bool any_passable = false;

        for (int deg = -85; deg <= 85; deg += 5) {
            double delta = deg * M_PI / 180.0;
            double target_world = std::remainder(yaw_rel + delta, 2.0 * M_PI);
            if (std::abs(target_world) > MAX_WORLD_HEADING) continue;

            double cd = std::cos(delta), sd = std::sin(delta);
            double free_d = LOOKAHEAD;
            double min_side = 1.2;

            for (const auto& p : pts) {
                double rx =  p.x * cd + p.y * sd;
                double ry = -p.x * sd + p.y * cd;
                if (rx <= 0.12 || rx > LOOKAHEAD) continue;
                double ay = std::abs(ry);
                if (ay < HALF_W) {
                    if (rx < free_d) free_d = rx;
                } else if (rx < 2.2) {
                    double margin = ay - HALF_W;
                    if (margin < min_side) min_side = margin;
                }
            }

            if (free_d >= MIN_PASS) any_passable = true;

            double dist_term = std::min(free_d, 3.0);
            double side_term = 0.55 * std::min(min_side, 0.85);
            double goal_pen  = 0.42 * std::abs(target_world);
            double turn_pen  = 0.14 * std::abs(delta);
            double hyst_pen  = 0.28 * std::abs(delta - chosen_delta);
            double score = dist_term + side_term - goal_pen - turn_pen - hyst_pen;
            if (free_d < MIN_PASS) score -= 5.0 * (MIN_PASS - free_d);

            if (score > best_score) {
                best_score = score;
                best_delta = delta;
                best_free = free_d;
            }
        }

        if (!any_passable || best_free < 1.00) {
            blocked_frames++;
            if (blocked_frames >= 2) {
                if (latch_blocked) {
                    stop(LongStatus::Blocked);
                    return;
                }
                state = LongStatus::Blocked;
                return;
            }
            return;
        }

        blocked_frames = 0;
        if (front_d > 2.35 && std::abs(best_delta) < 0.14) {
            chosen_delta = 0.0;
            desired_heading = 0.0;
        } else {
            chosen_delta = best_delta;
            double lead_add = (front_d < 1.65 && std::abs(best_delta) > 0.12)
                                  ? clamp(best_delta, -0.22, 0.22)
                                  : 0.0;
            desired_heading = clamp(std::remainder(yaw_rel + best_delta + lead_add, 2.0 * M_PI),
                                    -MAX_WORLD_HEADING, MAX_WORLD_HEADING);
        }

        if (t >= 1.0) {
            if (chosen_delta > 0.12) state = LongStatus::Left;
            else if (chosen_delta < -0.12) state = LongStatus::Right;
            else state = LongStatus::Walk;
        }
    }

    void update(double t, double manual) {
        if (t >= manual) stop(LongStatus::Manual);
        if (t >= max_t) stop(LongStatus::Done);
        if (t - last_scan > 0.25) stop(LongStatus::Stale);
        heading += clamp(desired_heading - heading, -0.0065, 0.0065);
        bool go = (t >= 1.0 && !latched && blocked_frames < 2);
        double target_drive = go ? (std::abs(chosen_delta) > 0.65 ? 0.85 : 1.0) : 0.0;
        if (go) {
            drive = clamp(drive + clamp(target_drive - drive, -0.010, 0.008), 0.0, 1.0);
        } else {
            drive = clamp(drive - 0.014, 0.0, 1.0);
        }
    }
};
