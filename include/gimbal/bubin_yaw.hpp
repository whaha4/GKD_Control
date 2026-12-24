#pragma once

#include <algorithm>
#include <cmath>

namespace Gimbal::BubinYaw {
    constexpr float rad = 0.017453292519943295f;

    inline float wrap(float deg) {
        return std::remainder(deg, 360.0f);
    }

    // Integrate bias-corrected gyro directly. Filtering the integral input
    // would create a speed-dependent angle error (tau * angular rate).
    struct WorldRate {
        float raw = 0, filtered = 0;
        bool valid = false;

        float update(float angle_deg, float wz, float dt) {
            raw = wz;
            constexpr float tau = .012f;
            filtered = valid ? filtered + dt / (tau + dt) * (wz - filtered) : wz;
            valid = true;
            return wrap(angle_deg + wz * dt / rad);
        }
    };

    // Normally inactive. A protection stop requires a deliberate sequence after
    // the fault. Centering the radio alone does not reset it.
    struct Rearm {
        bool blocked = false;
        bool acknowledged = false;
        bool confirming = false;
        double since = -1;

        void trip() {
            blocked = true;
            acknowledged = confirming = false;
            since = -1;
        }

        // Only pass the middle position to the normal 400 ms neutral/bias check.
        // Keep the latch until the arm attempt actually succeeds.
        bool allow(double now, bool neutral, bool up, bool middle) {
            if (!blocked) return true;
            if (!neutral || (!up && !middle)) {
                trip();
            } else if (up) {
                if (confirming) trip();
                if (since < 0) since = now;
                if (now - since >= 0.50) acknowledged = true;
            } else if (acknowledged) {
                confirming = true;
                return true;
            } else {
                since = -1;
            }
            return false;
        }
    };
}
