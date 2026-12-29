#include "../feeder_fsm/pitch_id_excitation.hpp"
#include <array>
#include <cassert>
#include <cmath>
#include <cstdint>
#include <limits>
#include <vector>

namespace
{
constexpr float kPi = 3.14159265358979323846f;
constexpr float kDegToRad = kPi / 180.0f;

void TestFullTrajectoryAndDerivatives()
{
    PitchIdExcitation exc;
    assert(exc.RecommendedOneDegNodeCount() == 25U);

    // Power-on / resting at lower mechanical stop -70.37 deg must ramp smoothly without abort
    uint32_t tick = 0U;
    const float rest_rad = -70.37f * kDegToRad;
    assert(exc.Update(true, rest_rad, tick));
    assert(exc.IsActive() && !exc.WasAborted());
    assert(exc.state == PitchIdExcitation::State::RampToCenter);

    std::vector<float> pos;
    std::vector<float> vel;
    std::vector<float> acc;
    std::vector<PitchIdExcitation::State> states;

    const float sweep_min = exc.GetSweepMinRad();
    const float sweep_max = exc.GetSweepMaxRad();
    const float center = exc.GetCenterRad();
    constexpr size_t kBins = 24U; // 25 nodes (~1 deg spacing) covering [-96, -71.67]
    std::array<bool, kBins> seen_pos_vel{};
    std::array<bool, kBins> seen_neg_vel{};
    std::array<bool, kBins> seen_pos_acc{};
    std::array<bool, kBins> seen_neg_acc{};
    float stage1_min = std::numeric_limits<float>::max();
    float stage1_max = std::numeric_limits<float>::lowest();

    bool saw_hold_start = false;
    bool saw_stage1 = false;
    bool saw_stage2 = false;
    bool saw_stage3 = false;
    bool saw_hold_end = false;

    float sim_enc = rest_rad;
    for (uint32_t i = 0U; i < 52000U; ++i)
    {
        tick += 1U;
        const bool toggled = exc.Update(true, sim_enc, tick);
        assert(!toggled && !exc.WasAborted());
        sim_enc = exc.GetTargetAngleEncRad();

        pos.push_back(exc.theta_ref_enc_rad);
        vel.push_back(exc.omega_ref_rad_s);
        acc.push_back(exc.alpha_ref_rad_s2);
        states.push_back(exc.state);

        if (exc.state != PitchIdExcitation::State::RampToCenter)
        {
            assert(exc.theta_ref_enc_rad >= sweep_min - 1e-6f);
            assert(exc.theta_ref_enc_rad <= sweep_max + 1e-6f);
        }

        const float normalized = (exc.theta_ref_enc_rad - sweep_min) / (sweep_max - sweep_min);
        const size_t bin = std::min(kBins - 1U, static_cast<size_t>(std::max(0.0f, normalized * kBins)));

        if (exc.state == PitchIdExcitation::State::HoldZeroBias)
        {
            saw_hold_start = true;
            assert(std::fabs(exc.theta_ref_enc_rad - center) < 1e-5f);
            assert(exc.omega_ref_rad_s == 0.0f && exc.alpha_ref_rad_s2 == 0.0f);
        }
        else if (exc.state == PitchIdExcitation::State::QuasiStaticSweep)
        {
            saw_stage1 = true;
            stage1_min = std::min(stage1_min, exc.theta_ref_enc_rad);
            stage1_max = std::max(stage1_max, exc.theta_ref_enc_rad);
            if (exc.omega_ref_rad_s > 0.05f) seen_pos_vel[bin] = true;
            if (exc.omega_ref_rad_s < -0.05f) seen_neg_vel[bin] = true;
        }
        else if (exc.state == PitchIdExcitation::State::DynamicRoamChirp)
        {
            saw_stage2 = true;
            if (exc.alpha_ref_rad_s2 > 2.0f) seen_pos_acc[bin] = true;
            if (exc.alpha_ref_rad_s2 < -2.0f) seen_neg_acc[bin] = true;
        }
        else if (exc.state == PitchIdExcitation::State::ValidationMultisine)
        {
            saw_stage3 = true;
        }
        else if (exc.state == PitchIdExcitation::State::HoldEnd)
        {
            saw_hold_end = true;
        }
        else if (exc.state == PitchIdExcitation::State::Done)
        {
            break;
        }
    }

    assert(saw_hold_start && saw_stage1 && saw_stage2 && saw_stage3 && saw_hold_end);
    assert(exc.IsFinished() && std::fabs(exc.progress - 1.0f) < 1e-5f);
    assert(std::fabs(stage1_min - sweep_min) < 1e-3f);
    assert(std::fabs(stage1_max - sweep_max) < 1e-3f);
    assert(sweep_max == -71.67f * kDegToRad);
    assert(stage1_min > -98.0f * kDegToRad + 1.9f * kDegToRad);
    assert(stage1_max <= -70.37f * kDegToRad - 1.29f * kDegToRad);

    // Every ~1 deg interval across [-96, -71.67] must be traversed in BOTH directions in Stage 1
    for (size_t b = 0; b < kBins; ++b)
    {
        assert(seen_pos_vel[b]);
        assert(seen_neg_vel[b]);
    }

    // Dynamic chirp + roaming baseline must inject alternating strong accelerations across wide range
    size_t acc_covered = 0U;
    for (size_t b = 0; b < kBins; ++b)
    {
        if (seen_pos_acc[b] && seen_neg_acc[b]) ++acc_covered;
    }
    assert(acc_covered >= 15U);

    // Analytical velocity & acceleration must match central finite differences inside each stage
    float max_vel_err = 0.0f;
    float max_acc_err = 0.0f;
    for (size_t i = 2U; i + 2U < pos.size(); ++i)
    {
        if (states[i - 1] != states[i] || states[i + 1] != states[i]) continue;
        if (states[i] == PitchIdExcitation::State::Done) continue;
        const float num_vel = (pos[i + 1] - pos[i - 1]) / 0.002f;
        const float num_acc = (vel[i + 1] - vel[i - 1]) / 0.002f;
        max_vel_err = std::max(max_vel_err, std::fabs(num_vel - vel[i]));
        max_acc_err = std::max(max_acc_err, std::fabs(num_acc - acc[i]));
    }
    assert(max_vel_err < 5e-3f);
    assert(max_acc_err < 2e-1f);
}

void TestControlFrameMappingAndPureTorqueCommand()
{
    PitchIdExcitation exc;
    assert(exc.ComputePureTorqueCommand(-84.5f * kDegToRad, 0.0f, 1.5f) == 0.0f);

    const float start_enc = -84.5f * kDegToRad;
    assert(exc.Update(true, start_enc, 100U));
    const float imu_angle = 0.23f;
    const float mapped_target = exc.GetTargetAngleInControlFrame(start_enc, imu_angle);
    assert(std::fabs((mapped_target - imu_angle) - (exc.GetTargetAngleEncRad() - start_enc)) < 1e-6f);

    // Torque command clamps cleanly within +/- max_torque_nm (27 N*m) and does not wind up during saturation
    const float max_t = exc.GetConfig().max_torque_nm;
    assert(std::fabs(max_t - 27.0f) < 1e-6f);
    assert(std::fabs(exc.ComputePureTorqueCommand(start_enc - 2.0f, -6.0f, 0.0f) - max_t) < 1e-6f);
    assert(std::fabs(exc.vel_integral_nm) <= exc.GetConfig().speed_integral_limit_nm);
    assert(std::fabs(exc.ComputePureTorqueCommand(start_enc + 2.0f, 6.0f, 0.0f) + max_t) < 1e-6f);
    for (int i = 0; i < 1000; ++i)
    {
        exc.Update(true, start_enc, 101U + static_cast<uint32_t>(i));
        exc.ComputePureTorqueCommand(start_enc + 2.0f, 6.0f, 0.0f);
    }
    assert(std::fabs(exc.vel_integral_nm) <= exc.GetConfig().speed_integral_limit_nm);

    // Dual-loop speed integrator cancels a constant 3.0 N*m static gravity/spring load
    exc.Reset();
    assert(exc.vel_integral_nm == 0.0f);
    uint32_t tick = 0U;
    assert(exc.Update(true, start_enc, tick));
    float sim_enc = start_enc;
    float sim_vel = 0.0f;
    float last_tau = 0.0f;
    for (int i = 0; i < 5000; ++i)
    {
        tick += 1U;
        exc.Update(true, sim_enc, tick);
        last_tau = exc.ComputePureTorqueCommand(sim_enc, sim_vel, 0.0f);
        // Simple plant: J=0.05, b=0.2, constant load -3.0 N*m
        const float acc = (last_tau - 3.0f - 0.2f * sim_vel) / 0.05f;
        sim_vel += acc * 0.001f;
        sim_enc += sim_vel * 0.001f;
    }
    assert(std::fabs(sim_enc - exc.theta_ref_enc_rad) < 1e-2f);
    assert(std::fabs(last_tau - 3.0f) < 0.15f);
}

void TestSafetyAborts()
{
    PitchIdExcitation exc;
    const float center = exc.GetCenterRad();

    // NaN encoder aborts cleanly
    assert(exc.Update(true, std::numeric_limits<float>::quiet_NaN(), 0U));
    assert(exc.WasAborted() && !exc.IsActive());

    // dt > max_step_gap_ms aborts cleanly
    assert(exc.Update(true, center, 10U));
    assert(exc.Update(true, center, 70U));
    assert(exc.WasAborted() && !exc.IsActive());

    // Hard-stop overtravel abort during active stage:
    // - sweep endpoint -71.67 deg and transient overshoot -70.85 deg must NOT abort
    // - genuine upper overtravel past -98.0 - 0.5 (-98.5 deg) MUST abort
    // - genuine lower overtravel past -70.37 + 0.5 (-69.87 deg) MUST abort
    uint32_t tick = 0U;
    assert(exc.Update(true, center, tick));
    for (int i = 0; i < 1500; ++i)
    {
        tick += 1U;
        exc.Update(true, center, tick);
    }
    assert(exc.state == PitchIdExcitation::State::HoldZeroBias);
    assert(!exc.Update(true, -71.67f * kDegToRad, tick + 1U) && exc.IsActive());
    assert(!exc.Update(true, -70.85f * kDegToRad, tick + 2U) && exc.IsActive());
    assert(exc.Update(true, -98.6f * kDegToRad, tick + 3U));
    assert(exc.WasAborted() && !exc.IsActive());

    tick = 0U;
    assert(exc.Update(true, center, tick));
    for (int i = 0; i < 1500; ++i)
    {
        tick += 1U;
        exc.Update(true, center, tick);
    }
    assert(exc.state == PitchIdExcitation::State::HoldZeroBias);
    assert(exc.Update(true, -69.8f * kDegToRad, tick + 1U));
    assert(exc.WasAborted() && !exc.IsActive());

    // Clean disable exits without abort flag
    assert(exc.Update(true, center, 1000U));
    assert(exc.Update(false, center, 1001U));
    assert(!exc.WasAborted() && !exc.IsActive());
}

void TestUsbCommandParser()
{
    PitchIdUsbCommandParser parser;
    volatile uint8_t flag = 0U;

    const uint8_t start_cmd[] = "id_start\r\n";
    parser.ApplyToFlag(start_cmd, sizeof(start_cmd) - 1U, flag);
    assert(flag == 1U);

    // Unrelated noise must not change flag
    const uint8_t noise[] = "hello_world_12345\n";
    parser.ApplyToFlag(noise, sizeof(noise) - 1U, flag);
    assert(flag == 1U);

    // Fragmented byte-by-byte stop command
    const uint8_t stop_cmd[] = "xxxID_ST";
    parser.ApplyToFlag(stop_cmd, sizeof(stop_cmd) - 1U, flag);
    assert(flag == 1U);
    const uint8_t stop_tail[] = "OP\n";
    parser.ApplyToFlag(stop_tail, sizeof(stop_tail) - 1U, flag);
    assert(flag == 0U);

    // Toggle twice
    const uint8_t toggle_cmd[] = "ID_TOGGLE";
    parser.ApplyToFlag(toggle_cmd, sizeof(toggle_cmd) - 1U, flag);
    assert(flag == 1U);
    parser.ApplyToFlag(toggle_cmd, sizeof(toggle_cmd) - 1U, flag);
    assert(flag == 0U);

    // Null / empty safety
    parser.ApplyToFlag(nullptr, 5U, flag);
    parser.ApplyToFlag(start_cmd, 0U, flag);
    assert(flag == 0U);
}
} // namespace

int main()
{
    TestFullTrajectoryAndDerivatives();
    TestControlFrameMappingAndPureTorqueCommand();
    TestSafetyAborts();
    TestUsbCommandParser();
    return 0;
}
