#include "../feeder_fsm/pitch_load_table.hpp"

#include <cassert>
#include <cmath>
#include <cstdio>
#include <limits>

static bool Near(float a, float b, float eps = 1e-5f)
{
    return std::fabs(a - b) <= eps;
}

int main()
{
    static_assert(PitchStaticLoadTable::kNodeCount == 20U, "Expected 20 nodes (-31.. -12 deg)");
    constexpr float kDegToRad = PitchStaticLoadTable::kDegToRad;

    // Exact node values (barrel IMU angle frame)
    assert(Near(PitchStaticLoadTable::Evaluate(-31.0f * kDegToRad), -1.681f));
    assert(Near(PitchStaticLoadTable::Evaluate(-17.0f * kDegToRad), +0.135f));
    assert(Near(PitchStaticLoadTable::Evaluate(-13.0f * kDegToRad), +1.129f));
    assert(Near(PitchStaticLoadTable::Evaluate(-12.0f * kDegToRad), +1.640f));

    // Midpoint linear interpolation (-13.5 deg between +0.848 and +1.129)
    assert(Near(PitchStaticLoadTable::Evaluate(-13.5f * kDegToRad), 0.5f * (0.848f + 1.129f)));

    // Endpoint clamping
    assert(Near(PitchStaticLoadTable::Evaluate(-50.0f * kDegToRad), -1.681f));
    assert(Near(PitchStaticLoadTable::Evaluate(0.0f * kDegToRad), +1.640f));

    // Encoder fallback linear mapping
    const float enc_80 = -80.0f * kDegToRad;
    const float expected_fallback = PitchStaticLoadTable::Evaluate((-80.0f * 0.833f + 49.0f) * kDegToRad);
    assert(Near(PitchStaticLoadTable::EvaluateFromEncoderFallback(enc_80), expected_fallback));

    // Non-finite inputs return 0
    assert(PitchStaticLoadTable::Evaluate(std::numeric_limits<float>::quiet_NaN()) == 0.0f);
    assert(PitchStaticLoadTable::Evaluate(std::numeric_limits<float>::infinity()) == 0.0f);
    assert(PitchStaticLoadTable::Evaluate(-std::numeric_limits<float>::infinity()) == 0.0f);
    assert(PitchStaticLoadTable::EvaluateFromEncoderFallback(std::numeric_limits<float>::quiet_NaN()) == 0.0f);
    assert(PitchStaticLoadTable::EvaluateFromEncoderFallback(std::numeric_limits<float>::infinity()) == 0.0f);

    std::puts("PASS: PitchStaticLoadTable 20-node IMU lookup, fallback, interpolation, clamping and NaN/Inf guards");
    return 0;
}
