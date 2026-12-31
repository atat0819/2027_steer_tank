#ifndef CHASSIS_POWER_ALLOCATOR_HPP
#define CHASSIS_POWER_ALLOCATOR_HPP

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>

namespace ALG::PowerControl
{
    // All currents are amperes and speeds are motor-rotor rad/s.
    // Scale the base request uniformly while reserving the supplied yaw component.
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
            bool reserve = false;
            if (correction)
                for (unsigned i = 0; i < 4; ++i) reserve |= correction[i] != 0.0f;
            if (reserve && scale < 1.0f)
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
                    AllocatePartial(base, correction, speed, coefficients, power_limit, current_limit);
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

        // CAN 只能发送整数。先向零截断，若少了制动回馈导致超预算，
        // 仅对能降低预测功率的轮子改取相邻一档。不会改变符号或给零请求加电流。
        static float QuantizeCommands(float raw[4], const float speed[4], const float k[6],
                                      float raw_per_amp, float current_limit, float budget)
        {
            const int max_raw = static_cast<int>(raw_per_amp * current_limit);
            int step[4] = {};
            double change[4] = {}, power = 0.0;
            for (int i = 0; i < 4; ++i)
            {
                const double w = speed[i];
                const float value = std::clamp(raw[i], -static_cast<float>(max_raw), static_cast<float>(max_raw));
                const int count = static_cast<int>(value);
                raw[i] = static_cast<float>(count);
                const double amps = static_cast<double>(count) / raw_per_amp;
                const double slope = k[1] + k[3] * w;
                power += k[0] + k[2]*std::fabs(w) + k[5]*w*w + amps*(slope + k[4]*amps);
                if (value == raw[i]) continue;
                step[i] = value > 0.0f ? 1 : -1;
                const double d = static_cast<double>(step[i]) / raw_per_amp;
                change[i] = d * (slope + k[4] * (2.0 * amps + d));
            }
            if (power > budget)
                for (int i = 0; i < 4; ++i)
                    if (change[i] < 0.0)
                    {
                        raw[i] += step[i];
                        power += change[i];
                    }
            return static_cast<float>(power);
        }

    private:
        // I = s*base + t*correction, 0 <= s <= t <= 1. Maximize t first, then s.
        // With t=1 infeasible, the largest feasible t is on a constraint edge
        // or at a horizontal tangent of the power ellipse (dP/ds = 0).
        // The s=t edge was already evaluated by the uniform allocation.
        void AllocatePartial(const float base[4], const float correction[4], const float speed[4],
                             const float k[6], float budget, float limit)
        {
            auto check_line = [&](double offset, double slope, int saturated = -1)
            {
                // s = offset + slope*t. Restrict this line to 0 <= s <= t.
                double lo = 0.0, hi = 1.0;
                if (slope > 0) lo = std::max(lo, -offset / slope);
                else if (slope < 0) hi = std::min(hi, -offset / slope);
                else if (offset < 0) return;
                if (slope < 1) lo = std::max(lo, offset / (1 - slope));
                else if (slope > 1) hi = std::min(hi, offset / (1 - slope));
                else if (offset > 0) return;
                if (lo > hi || (feasible && hi <= correction_scale)) return;

                double x[4], d[4];
                for (int i = 0; i < 4; ++i)
                {
                    x[i] = offset * base[i];
                    d[i] = slope * base[i] + correction[i];
                }
                if (saturated >= 0)
                {
                    x[saturated] = std::copysign(static_cast<double>(limit), x[saturated]);
                    d[saturated] = 0.0; // Keep an exact current boundary despite roundoff.
                }
                float t;
                if (MaximumScale(x, d, speed, k, budget, limit, t, lo, hi) &&
                    (!feasible || t > correction_scale))
                {
                    feasible = true;
                    correction_scale = t;
                    scale = std::clamp(static_cast<float>(offset + slope*t), 0.0f, t);
                }
            };
            check_line(0, 0);
            double bb = 0, bc = 0, linear = 0;
            for (int i = 0; i < 4; ++i)
            {
                const double b = base[i], c = correction[i];
                bb += b*b;
                bc += b*c;
                linear += b * (k[1] + static_cast<double>(k[3])*speed[i]);
                if (b == 0.0) continue;
                // The triangle vertices bound the extrema of each linear current.
                if (std::max(c, b+c) >= limit) check_line(limit/b, -c/b, i);
                if (std::min(c, b+c) <= -limit) check_line(-limit/b, -c/b, i);
            }
            if (k[4] > 0.0f && bb > 0.0)
                check_line(-linear/(2.0*k[4]*bb), -bc/bb);
            if (!feasible) return;

            // Recover the largest feasible base request at the selected priority.
            double fixed[4], direction[4];
            for (unsigned i = 0; i < 4; ++i)
            {
                fixed[i] = static_cast<double>(correction_scale) * correction[i];
                direction[i] = base[i];
            }
            float best_base;
            if (MaximumScale(fixed, direction, speed, k, budget, limit, best_base, 0.0, correction_scale))
                scale = best_base;
            for (unsigned i = 0; i < 4; ++i)
                current[i] = static_cast<float>(fixed[i] + scale * direction[i]);
        }

        // Solve the intersection of [0,1], four current intervals, and the
        // convex quadratic power sublevel set. This also handles regeneration
        // where power is non-monotonic or zero scale is infeasible.
        template<typename T>
        static bool MaximumScale(const T base[4], const T direction[4],
                                 const float speed[4], const float k[6],
                                 float power_limit, float current_limit, float &scale,
                                 double lower = 0.0, double upper = 1.0)
        {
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
