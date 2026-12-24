#include "ramp.hpp"

namespace UserLib
{
    void Ramp::update(float input) {
        out = advance(out, input, max_step);
    }

    Ramp::Ramp(float acc, float dt) : max_step(acc * dt), dt(dt) { }

    void Ramp::setAcc(float acc_t) {
        max_step = acc_t * dt;
    }

    void Ramp::clear() {
        out = 0.f;
    }

    void Ramp::clear(float set_v) {
        out = set_v;
    }
}  // namespace Ramp
