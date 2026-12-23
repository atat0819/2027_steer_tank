#ifndef CHASSIS_POWER_ALLOCATOR_HPP
#define CHASSIS_POWER_ALLOCATOR_HPP

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>

namespace ALG::PowerControl
{
    // All currents are amperes and speeds are motor-rotor rad/s.
    // Scale the base request uniformly, reserving only yaw feedback current.
    class ChassisPowerAllocator
    {
    public:
        float scale = 1.0f;
        float correction_scale = 1.0f;
        float current[4] = {};
        float predicted_power = 0.0f;
        bool feasible = true;

        void Allocate(const float demand[4], const float speed[4],
                      const float coefficients[6], float power_limit, float current_limit,
                      const float correction[4] = nullptr)
        {
            const float zero[4] = {};
            feasible = MaximumScale(zero, demand, speed, coefficients,
                                    power_limit, current_limit, scale);
            for (unsigned i = 0; i < 4; ++i) current[i] = scale * demand[i];

            correction_scale = scale;
            if (correction && scale < 1.0f)
            {
                float base[4];
                for (unsigned i = 0; i < 4; ++i) base[i] = demand[i] - correction[i];

                // Try full correction first, including regenerative base currents.
                float base_scale;
                if (MaximumScale(correction, base, speed, coefficients, power_limit, current_limit, base_scale))
                {
                    feasible = true;
                    scale = base_scale;
                    correction_scale = 1.0f;
                    for (unsigned i = 0; i < 4; ++i) current[i] = correction[i] + scale * base[i];
                }
                else
                {
                    // Move from the feasible uniform output toward correction alone.
                    // Retain the uniform fallback if this direction is infeasible.
                    float direction[4], step;
                    for (unsigned i = 0; i < 4; ++i) direction[i] = correction[i] - current[i];
                    if (MaximumScale(current, direction, speed, coefficients, power_limit, current_limit, step))
                    {
                        feasible = true;
                        scale *= 1.0f - step;
                        correction_scale = scale + step;
                        for (unsigned i = 0; i < 4; ++i) current[i] += step * direction[i];
                    }
                }
            }

            predicted_power = 0.0f;
            for (unsigned i = 0; i < 4; ++i)
            {
                const float amperes = current[i];
                const float omega = speed[i];
                predicted_power += coefficients[0] + coefficients[1] * amperes +
                    coefficients[2] * std::fabs(omega) + coefficients[3] * amperes * omega +
                    coefficients[4] * amperes * amperes + coefficients[5] * omega * omega;
            }
        }

    private:
        // Solve the intersection of [0,1], four current intervals, and the
        // convex quadratic power sublevel set. This also handles regeneration
        // where power is non-monotonic or zero scale is infeasible.
        static bool MaximumScale(const float base[4], const float direction[4],
                                 const float speed[4], const float k[6],
                                 float power_limit, float current_limit, float &scale)
        {
            double lower = 0.0, upper = 1.0;
            double a = 0.0, b = 0.0, c = -static_cast<double>(power_limit);
            scale = 0.0f;
            for (unsigned i = 0; i < 4; ++i)
            {
                const double x = base[i], d = direction[i], w = speed[i];
                if (d == 0.0)
                {
                    if (std::fabs(x) > current_limit) return false;
                }
                else
                {
                    const double first = (-current_limit - x) / d;
                    const double second = (current_limit - x) / d;
                    lower = std::max(lower, std::min(first, second));
                    upper = std::min(upper, std::max(first, second));
                }
                a += k[4] * d * d;
                b += (k[1] + k[3] * w + 2.0 * k[4] * x) * d;
                c += k[0] + k[2] * std::fabs(w) + k[5] * w * w +
                     (k[1] + k[3] * w) * x + k[4] * x * x;
            }
            if (a > 0.0)
            {
                const double discriminant = b * b - 4.0 * a * c;
                if (discriminant < 0.0) return false;
                const double root = std::sqrt(discriminant);
                // Stable quadratic roots, including a repeated root at zero.
                const double q = -0.5 * (b + std::copysign(root, b));
                const double first = q / a;
                const double second = q == 0.0 ? first : c / q;
                lower = std::max(lower, std::min(first, second));
                upper = std::min(upper, std::max(first, second));
            }
            else if (b > 0.0) upper = std::min(upper, -c / b);
            else if (b < 0.0) lower = std::max(lower, -c / b);
            else if (c > 0.0) return false;

            if (lower > upper) return false;
            // Move a rounded upper boundary into the feasible interval.
            scale = static_cast<float>(upper);
            if (scale > upper)
            {
                // scale is positive here. The preceding IEEE-754 float moves
                // toward zero without requiring MicroLIB's nextafterf symbol.
                uint32_t bits;
                std::memcpy(&bits, &scale, sizeof(bits));
                --bits;
                std::memcpy(&scale, &bits, sizeof(scale));
            }
            return true;
        }
    };
}

#endif
