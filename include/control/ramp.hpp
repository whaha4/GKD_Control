#ifndef __RAMP_CONTROLLER__
#define __RAMP_CONTROLLER__
#include <cmath>

namespace UserLib
{
    class Ramp
    {
       public:
        explicit Ramp(float acc, float dt);
        ~Ramp() = default;
        // Variable-period callers supply the step for this tick and own the state.
        static float advance(float current, float target, float max_step) {
            const float delta = target - current;
            if (std::abs(delta) > max_step)
                return current + std::copysign(max_step, delta);
            return target;
        }

        void update(float input);
        void setAcc(float acc_t);
        void clear();
        void clear(float set_v);

       public:
        float out = 0.f;

       private:
        float max_step = 0.f;
        float dt = 0.f;
    };

}  // namespace Ramp

#endif
