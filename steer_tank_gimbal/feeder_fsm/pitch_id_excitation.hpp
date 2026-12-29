#ifndef PITCH_ID_EXCITATION_HPP
#define PITCH_ID_EXCITATION_HPP

#include <algorithm>
#include <cmath>
#include <cstdint>

/**
 * @file pitch_id_excitation.hpp
 * @brief 独立的 Pitch 轴系统辨识激励轨迹生成器（纯头文件，不修改现有控制逻辑）。
 *
 * 面向 ISID（积分形式动力学回归）及重力 + 双弹簧非参数静态负载辨识：
 *   tau = J * alpha + B * omega + Fc * sgn(omega) + L(theta_enc)
 *
 * 默认安全扫掠窗口：[-96.0°, -71.67°]（上端距物理上限 -98.0° 留 2.0°，
 * 下端距物理下限 -70.37° 留 1.3°；按约 1.0° 网格间距对应 25 个节点 L0..L24）。
 *
 * 轨迹共 6 段（含平滑过渡与起止静止，约 47 s，全程 C2 连续并输出解析位置/速度/加速度）：
 *   1. RampToCenter        ：五次多项式从当前编码器角平滑移至行程中点 -83.835°
 *   2. HoldZeroBias (2 s)  ：中点静止（用于计算 HI12 陀螺仪零偏，ISID 拟合时剔除）
 *   3. QuasiStaticSweep(15s)：3 周期 0.20 Hz 反正弦圆角匀速三角波，正反匀速扫满 [-96°, -71.67°]
 *   4. DynamicRoamChirp(20s)：0.10 Hz 慢游走基线 + 0.5 -> 9.0 Hz 平滑限幅对数扫频
 *                             （打破边界节点 L_i 与惯量 J 的共线性）
 *   5. ValidationMultisine(6s)：慢基线 + 互质 Schroeder 多正弦，独立验证集
 *   6. HoldEnd (2 s)       ：回中点静止后进入 Done
 *
 * 在 can_send_task.cpp 中接入示例（主控双环纯力矩模式 mit_kd = 0，使 CH3 与实际下发力矩严格一致）：
 * @code
 *   #include "../feeder_fsm/pitch_id_excitation.hpp"
 *   static PitchIdExcitation pitch_id_exc;
 *   volatile uint8_t g_pitch_id_enable = 0U; // Keil LiveWatch 置 1 启动，置 0 退出
 *
 *   // 在遥控正常且 pitch_motor_ready 后调用：
 *   const bool id_toggled = pitch_id_exc.Update(
 *       g_pitch_id_enable != 0U && !double_down, dm4340_state[1].angle_rad, HAL_GetTick());
 *   if (id_toggled) {
 *       pitch_gimbal_fsm.ReAnchor(pitch_current_angle);
 *       ResetPitchControlState();
 *   }
 *   if (pitch_id_exc.IsActive()) {
 *       // 使用主控角度-速度双环纯力矩（输出限幅 ±27 N*m），随后仍经过原有的 +/-27 N*m 与 Limit_Torque 保护
 *       pitch_target_angle = pitch_id_exc.GetTargetAngleInControlFrame(
 *           dm4340_state[1].angle_rad, pitch_current_angle);
 *       pitch_target_speed = pitch_id_exc.omega_ref_rad_s;
 *       pitch_mit_kd = 0.0f;
 *       pitch_feedforward = pitch_id_exc.ComputePureTorqueCommand(
 *           dm4340_state[1].angle_rad, dm4340_state[1].velocity_rads, pitch_gravity_output);
 *   }
 * @endcode
 *
 * 配套 15 通道 VOFA+ CSV 通道：
 *   - CH0：时间戳 (s)
 *   - CH5：原始编码器角度 theta_enc (rad)，网格铺设在 [-96.0°, -71.67°]（25 节点）
 *   - CH6 / CH8：电机 / HI12 角速度 (rad/s)，可用 CH6-CH8 互相关对齐延迟，用第 2 段均值扣 CH8 零偏
 *   - CH3：主控下发等效总力矩 (N*m)（纯力矩模式下等于精准下发指令）
 */
class PitchIdExcitation
{
public:
    struct Config
    {
        // 机械硬限位与安全边界（单位：度，ID8 原始编码器参考系）
        float hard_min_deg = -98.0f;             // 物理上限（最高点，排除）
        float hard_max_deg = -70.37f;            // 物理下限（最低点，排除并留 1.3° 余量）
        float upper_overtravel_abort_deg = 0.5f; // 仅越过 -98.0° - 0.5° (-98.5°) 才急停，避免瞬态过冲误停
        float lower_overtravel_abort_deg = 0.5f; // 仅越过 -70.37° + 0.5° (-69.87°) 才急停

        // 辨识安全扫掠范围（上端距 -98.0° 留 2.0°，下端距 -70.37° 留 1.3°；跨度 24.33°，约 1° 间距对应 25 个节点 L0..L24）
        float sweep_min_deg = -96.0f;
        float sweep_max_deg = -71.67f;

        // 归中五次多项式速度与最短耗时
        float ramp_speed_deg_s = 10.0f;
        float min_ramp_s = 0.8f;

        // 各阶段时长（ms）
        uint32_t hold_start_ms = 2000U;
        uint32_t stage1_ms = 15000U;
        uint32_t stage2_ms = 20000U;
        uint32_t stage3_ms = 6000U;
        uint32_t hold_end_ms = 2000U;

        // 周期异常保护阈值（ms）
        uint32_t max_step_gap_ms = 50U;

        // 阶段 1：反正弦圆角匀速三角波（3 个完整往返，适当提高速度减少静摩擦粘滑）
        float stage1_freq_hz = 0.20f;
        float stage1_tri_eps = 0.03f;
        float stage1_fade_s = 1.0f;

        // 阶段 2：慢游走基线 + 限速限加速变幅对数扫频（幅值上限 0.65 + 0.33 = 0.98 < 1.0）
        float stage2_roam_ratio = 0.65f;
        float stage2_roam_freq_hz = 0.10f;
        float stage2_chirp_ratio = 0.33f;
        float stage2_f_start_hz = 0.5f;
        float stage2_f_end_hz = 9.0f;
        float stage2_v_max_rad_s = 2.2f;
        float stage2_a_max_rad_s2 = 45.0f;
        float stage2_fade_s = 1.0f;

        // 阶段 3：交叉验证多正弦（慢基线 + 4 个互质频点）
        float stage3_base_ratio = 0.50f;
        float stage3_base_freq_hz = 0.25f;
        float stage3_fade_s = 0.8f;

        // 主控双环纯力矩跟踪参数（抑制静摩擦憋力矩猛冲，mit_kd = 0）
        float kp_angle_rad_s_per_rad = 60.0f;
        float max_speed_rad_s = 10.0f;
        float kp_speed_nm_per_rads = 5.0f;
        float ki_speed_nm_per_rad = 4.0f;
        float speed_integral_limit_nm = 16.0f;
        float max_torque_nm = 27.0f;
    };

    enum class State : uint8_t
    {
        Idle = 0,
        RampToCenter,
        HoldZeroBias,
        QuasiStaticSweep,
        DynamicRoamChirp,
        ValidationMultisine,
        HoldEnd,
        Done
    };

    // 以下公开状态供 Keil LiveWatch 观测
    State state = State::Idle;
    float theta_ref_enc_rad = 0.0f;
    float omega_ref_rad_s = 0.0f;
    float alpha_ref_rad_s2 = 0.0f;
    float progress = 0.0f;
    float vel_integral_nm = 0.0f;
    uint32_t stage_elapsed_ms = 0U;
    bool aborted = false;

    PitchIdExcitation() = default;
    explicit PitchIdExcitation(const Config &cfg)
        : cfg_(cfg)
    {
    }

    void Reset()
    {
        state = State::Idle;
        omega_ref_rad_s = 0.0f;
        alpha_ref_rad_s2 = 0.0f;
        progress = 0.0f;
        vel_integral_nm = 0.0f;
        stage_elapsed_ms = 0U;
        stage_start_tick_ = 0U;
        last_tick_ = 0U;
        last_dt_s_ = 0.001f;
        ramp_start_rad_ = 0.0f;
        ramp_duration_s_ = 1.0f;
        aborted = false;
    }

    /// @brief 每控制周期调用一次（建议 1 kHz）。
    /// @return true 表示发生了 Idle <-> Active 切换或异常中止，调用方应重锚定目标并复位 PID。
    bool Update(bool enable, float encoder_rad, uint32_t now_tick)
    {
        aborted = false;
        if (!enable)
        {
            if (state == State::Idle)
            {
                return false;
            }
            theta_ref_enc_rad = std::isfinite(encoder_rad) ? encoder_rad : GetCenterRad();
            Reset();
            return true;
        }

        if (!std::isfinite(encoder_rad) || !IsConfigValid())
        {
            Abort();
            return true;
        }

        const float hard_min_rad = cfg_.hard_min_deg * kDegToRad;
        const float hard_max_rad = cfg_.hard_max_deg * kDegToRad;
        const float sanity_margin_rad = 2.0f * kDegToRad;
        if (encoder_rad < hard_min_rad - sanity_margin_rad ||
            encoder_rad > hard_max_rad + sanity_margin_rad)
        {
            Abort();
            return true;
        }

        const float center_rad = GetCenterRad();

        if (state == State::Idle)
        {
            state = State::RampToCenter;
            stage_start_tick_ = now_tick;
            last_tick_ = now_tick;
            last_dt_s_ = 0.001f;
            vel_integral_nm = 0.0f;
            stage_elapsed_ms = 0U;
            progress = 0.0f;
            ramp_start_rad_ = std::clamp(encoder_rad, hard_min_rad, hard_max_rad);
            const float dist_deg = std::fabs((center_rad - ramp_start_rad_) * kRadToDeg);
            ramp_duration_s_ = std::max(cfg_.min_ramp_s, dist_deg / cfg_.ramp_speed_deg_s);
            theta_ref_enc_rad = ramp_start_rad_;
            omega_ref_rad_s = 0.0f;
            alpha_ref_rad_s2 = 0.0f;
            return true;
        }

        const uint32_t dt_ms = static_cast<uint32_t>(now_tick - last_tick_);
        last_tick_ = now_tick;
        if (dt_ms > cfg_.max_step_gap_ms)
        {
            Abort();
            return true;
        }
        last_dt_s_ = std::clamp(static_cast<float>(dt_ms) * 0.001f, 0.0f, 0.05f);

        // 归中阶段允许从机械下限 -70.37° 附近起动；进入正式激励后仅在真正越过硬限位外侧余量时急停
        if (state != State::RampToCenter)
        {
            const float upper_abort_rad = (cfg_.hard_min_deg - cfg_.upper_overtravel_abort_deg) * kDegToRad;
            const float lower_abort_rad = (cfg_.hard_max_deg + cfg_.lower_overtravel_abort_deg) * kDegToRad;
            if (encoder_rad <= upper_abort_rad || encoder_rad >= lower_abort_rad)
            {
                Abort();
                return true;
            }
        }

        stage_elapsed_ms = static_cast<uint32_t>(now_tick - stage_start_tick_);
        const float tau_s = static_cast<float>(stage_elapsed_ms) * 0.001f;

        switch (state)
        {
        case State::RampToCenter:
            EvalRampToCenter(tau_s, center_rad);
            if (tau_s >= ramp_duration_s_)
            {
                EnterStage(State::HoldZeroBias, now_tick);
                SetHoldAtCenter(center_rad);
            }
            break;

        case State::HoldZeroBias:
            SetHoldAtCenter(center_rad);
            if (stage_elapsed_ms >= cfg_.hold_start_ms)
            {
                EnterStage(State::QuasiStaticSweep, now_tick);
            }
            break;

        case State::QuasiStaticSweep:
            EvalStage1QuasiStatic(tau_s, center_rad, GetHalfSpanRad());
            if (stage_elapsed_ms >= cfg_.stage1_ms)
            {
                EnterStage(State::DynamicRoamChirp, now_tick);
                SetHoldAtCenter(center_rad);
            }
            break;

        case State::DynamicRoamChirp:
            EvalStage2RoamChirp(tau_s, center_rad, GetHalfSpanRad());
            if (stage_elapsed_ms >= cfg_.stage2_ms)
            {
                EnterStage(State::ValidationMultisine, now_tick);
                SetHoldAtCenter(center_rad);
            }
            break;

        case State::ValidationMultisine:
            EvalStage3Validation(tau_s, center_rad, GetHalfSpanRad());
            if (stage_elapsed_ms >= cfg_.stage3_ms)
            {
                EnterStage(State::HoldEnd, now_tick);
                SetHoldAtCenter(center_rad);
            }
            break;

        case State::HoldEnd:
            SetHoldAtCenter(center_rad);
            if (stage_elapsed_ms >= cfg_.hold_end_ms)
            {
                EnterStage(State::Done, now_tick);
            }
            break;

        case State::Done:
            SetHoldAtCenter(center_rad);
            break;

        case State::Idle:
        default:
            break;
        }

        // 双重保证：正式激励阶段参考角绝不越出 [sweep_min_deg, sweep_max_deg]
        if (state != State::RampToCenter)
        {
            const float sweep_min_rad = cfg_.sweep_min_deg * kDegToRad;
            const float sweep_max_rad = cfg_.sweep_max_deg * kDegToRad;
            constexpr float kClampEpsRad = 1e-5f;
            if (theta_ref_enc_rad < sweep_min_rad)
            {
                if (theta_ref_enc_rad < sweep_min_rad - kClampEpsRad)
                {
                    omega_ref_rad_s = 0.0f;
                    alpha_ref_rad_s2 = 0.0f;
                }
                theta_ref_enc_rad = sweep_min_rad;
            }
            else if (theta_ref_enc_rad > sweep_max_rad)
            {
                if (theta_ref_enc_rad > sweep_max_rad + kClampEpsRad)
                {
                    omega_ref_rad_s = 0.0f;
                    alpha_ref_rad_s2 = 0.0f;
                }
                theta_ref_enc_rad = sweep_max_rad;
            }
        }

        UpdateProgress();
        return false;
    }

    float GetTargetAngleEncRad() const { return theta_ref_enc_rad; }

    /// @brief 将编码器参考系的激励目标无偏映射到当前控制反馈参考系（兼容 HI12/编码器切换）。
    float GetTargetAngleInControlFrame(float encoder_rad, float current_control_angle) const
    {
        return current_control_angle + (theta_ref_enc_rad - encoder_rad);
    }

    /// @brief 主控角度-速度双环纯力矩跟踪（配合 mit_kd = 0 使用，使主控 CH3 严格等于下发指令）。
    ///        外环：角度 P + 参考角速度前馈；内环：速度 PI（带条件抗积分饱和）+ 可选静态前馈。
    float ComputePureTorqueCommand(float encoder_rad,
                                   float speed_rads,
                                   float static_ff_nm = 0.0f)
    {
        if (!IsActive() || !std::isfinite(encoder_rad) ||
            !std::isfinite(speed_rads) || !std::isfinite(static_ff_nm))
        {
            vel_integral_nm = 0.0f;
            return 0.0f;
        }
        const float pos_err = theta_ref_enc_rad - encoder_rad;
        const float target_speed = std::clamp(
            cfg_.kp_angle_rad_s_per_rad * pos_err + omega_ref_rad_s,
            -cfg_.max_speed_rad_s, cfg_.max_speed_rad_s);
        const float vel_err = target_speed - speed_rads;

        const float prev_integral = vel_integral_nm;
        const float next_integral = std::clamp(
            prev_integral + cfg_.ki_speed_nm_per_rad * vel_err * last_dt_s_,
            -cfg_.speed_integral_limit_nm, cfg_.speed_integral_limit_nm);
        const float raw_torque =
            cfg_.kp_speed_nm_per_rads * vel_err + next_integral + static_ff_nm;
        const float clamped_torque = std::clamp(raw_torque, -cfg_.max_torque_nm, cfg_.max_torque_nm);

        // 条件抗饱和：若本次积分增量把输出推向更深的力矩饱和区，则回退积分
        const float integral_delta = next_integral - prev_integral;
        if ((raw_torque > cfg_.max_torque_nm && integral_delta > 0.0f) ||
            (raw_torque < -cfg_.max_torque_nm && integral_delta < 0.0f))
        {
            vel_integral_nm = prev_integral;
        }
        else
        {
            vel_integral_nm = next_integral;
        }
        return clamped_torque;
    }

    bool IsActive() const { return state != State::Idle; }
    bool IsFinished() const { return state == State::Done; }
    bool WasAborted() const { return aborted; }
    float GetSweepMinRad() const { return cfg_.sweep_min_deg * kDegToRad; }
    float GetSweepMaxRad() const { return cfg_.sweep_max_deg * kDegToRad; }
    float GetCenterRad() const { return 0.5f * (cfg_.sweep_min_deg + cfg_.sweep_max_deg) * kDegToRad; }
    float GetHalfSpanRad() const { return 0.5f * (cfg_.sweep_max_deg - cfg_.sweep_min_deg) * kDegToRad; }

    uint8_t RecommendedOneDegNodeCount() const
    {
        const float span_deg = cfg_.sweep_max_deg - cfg_.sweep_min_deg;
        if (span_deg <= 0.0f)
        {
            return 0U;
        }
        return static_cast<uint8_t>(std::lround(span_deg)) + 1U;
    }

    const Config &GetConfig() const { return cfg_; }

private:
    static constexpr double kPi = 3.14159265358979323846;
    static constexpr double kTwoPi = 2.0 * kPi;
    static constexpr float kDegToRad = static_cast<float>(kPi / 180.0);
    static constexpr float kRadToDeg = static_cast<float>(180.0 / kPi);

    struct Jet
    {
        double p;
        double v;
        double a;
    };

    static Jet Multiply(const Jet &f, const Jet &g)
    {
        return {
            f.p * g.p,
            f.v * g.p + f.p * g.v,
            f.a * g.p + 2.0 * f.v * g.v + f.p * g.a
        };
    }

    static Jet Add(const Jet &f, const Jet &g)
    {
        return {f.p + g.p, f.v + g.v, f.a + g.a};
    }

    static Jet QuinticStep(double u)
    {
        if (u <= 0.0)
        {
            return {0.0, 0.0, 0.0};
        }
        if (u >= 1.0)
        {
            return {1.0, 0.0, 0.0};
        }
        const double u2 = u * u;
        const double u3 = u2 * u;
        const double u4 = u3 * u;
        const double u5 = u4 * u;
        return {
            10.0 * u3 - 15.0 * u4 + 6.0 * u5,
            30.0 * u2 - 60.0 * u3 + 30.0 * u4,
            60.0 * u - 180.0 * u2 + 120.0 * u3
        };
    }

    static Jet FadeWindow(double t, double duration, double fade)
    {
        if (fade <= 0.0 || duration <= 0.0)
        {
            return {1.0, 0.0, 0.0};
        }
        const double eff_fade = std::min(fade, 0.5 * duration);
        if (t < eff_fade)
        {
            const Jet s = QuinticStep(t / eff_fade);
            return {s.p, s.v / eff_fade, s.a / (eff_fade * eff_fade)};
        }
        if (t > duration - eff_fade)
        {
            const double u = (duration - t) / eff_fade;
            const Jet s = QuinticStep(u);
            return {s.p, -s.v / eff_fade, s.a / (eff_fade * eff_fade)};
        }
        return {1.0, 0.0, 0.0};
    }

    bool IsConfigValid() const
    {
        return cfg_.sweep_min_deg < cfg_.sweep_max_deg &&
               cfg_.sweep_min_deg > cfg_.hard_min_deg &&
               cfg_.sweep_max_deg <= cfg_.hard_max_deg &&
               cfg_.upper_overtravel_abort_deg > 0.0f &&
               cfg_.lower_overtravel_abort_deg > 0.0f &&
               cfg_.ramp_speed_deg_s > 0.0f &&
               cfg_.stage2_f_start_hz > 0.0f &&
               cfg_.stage2_f_end_hz > cfg_.stage2_f_start_hz &&
               cfg_.stage1_tri_eps > 0.0f &&
               cfg_.stage1_tri_eps < 0.5f &&
               cfg_.kp_angle_rad_s_per_rad > 0.0f &&
               cfg_.max_speed_rad_s > 0.0f &&
               cfg_.kp_speed_nm_per_rads >= 0.0f &&
               cfg_.ki_speed_nm_per_rad >= 0.0f &&
               cfg_.speed_integral_limit_nm >= 0.0f &&
               cfg_.max_torque_nm > 0.0f;
    }

    void Abort()
    {
        Reset();
        aborted = true;
    }

    void EnterStage(State next, uint32_t now_tick)
    {
        state = next;
        stage_start_tick_ = now_tick;
        stage_elapsed_ms = 0U;
    }

    void SetHoldAtCenter(float center_rad)
    {
        theta_ref_enc_rad = center_rad;
        omega_ref_rad_s = 0.0f;
        alpha_ref_rad_s2 = 0.0f;
    }

    void EvalRampToCenter(float tau_s, float center_rad)
    {
        const double T = std::max(static_cast<double>(ramp_duration_s_), 1e-3);
        const double u = std::clamp(static_cast<double>(tau_s) / T, 0.0, 1.0);
        const Jet s = QuinticStep(u);
        const double delta = static_cast<double>(center_rad - ramp_start_rad_);
        theta_ref_enc_rad = static_cast<float>(static_cast<double>(ramp_start_rad_) + delta * s.p);
        omega_ref_rad_s = static_cast<float>(delta * s.v / T);
        alpha_ref_rad_s2 = static_cast<float>(delta * s.a / (T * T));
    }

    void EvalStage1QuasiStatic(float tau_s, float center_rad, float half_span_rad)
    {
        const double T = static_cast<double>(cfg_.stage1_ms) * 0.001;
        const double t = std::clamp(static_cast<double>(tau_s), 0.0, T);
        const double w_0 = kTwoPi * static_cast<double>(cfg_.stage1_freq_hz);
        const double c = 1.0 - static_cast<double>(cfg_.stage1_tri_eps);
        const double norm = static_cast<double>(half_span_rad) / std::asin(c);

        const double s = std::sin(w_0 * t);
        const double cs = std::cos(w_0 * t);
        const double u = c * s;
        const double denom_sq = std::max(1.0 - u * u, 1e-9);
        const double inv_denom = 1.0 / std::sqrt(denom_sq);

        // d/dt asin(c sin(w t)) = c w cos(w t) / sqrt(1 - u^2)
        // d2/dt2 asin(c sin(w t)) = c w^2 sin(w t) (c^2 - 1) / (1 - u^2)^(3/2)
        const Jet tri = {
            norm * std::asin(u),
            norm * c * w_0 * cs * inv_denom,
            norm * c * w_0 * w_0 * s * (c * c - 1.0) * inv_denom / denom_sq
        };
        const Jet win = FadeWindow(t, T, static_cast<double>(cfg_.stage1_fade_s));
        const Jet out = Multiply(win, tri);

        theta_ref_enc_rad = static_cast<float>(static_cast<double>(center_rad) + out.p);
        omega_ref_rad_s = static_cast<float>(out.v);
        alpha_ref_rad_s2 = static_cast<float>(out.a);
    }

    void EvalStage2RoamChirp(float tau_s, float center_rad, float half_span_rad)
    {
        const double T = static_cast<double>(cfg_.stage2_ms) * 0.001;
        const double t = std::clamp(static_cast<double>(tau_s), 0.0, T);
        const double span = static_cast<double>(half_span_rad);

        // 慢游走基线
        const double a_roam = static_cast<double>(cfg_.stage2_roam_ratio) * span;
        const double w_roam = kTwoPi * static_cast<double>(cfg_.stage2_roam_freq_hz);
        const Jet roam = {
            a_roam * std::sin(w_roam * t),
            a_roam * w_roam * std::cos(w_roam * t),
            -a_roam * w_roam * w_roam * std::sin(w_roam * t)
        };

        // 限速限加速对数扫频 Chirp（对瞬时角频率 w(t) 构造无穷阶光滑包络）
        const double f1 = static_cast<double>(cfg_.stage2_f_start_hz);
        const double f2 = static_cast<double>(cfg_.stage2_f_end_hz);
        const double k = std::log(f2 / f1) / T;
        const double r = std::exp(k * t);
        const double w = kTwoPi * f1 * r;       // 瞬时角频率 d(phi)/dt
        const double dw = k * w;                // d(w)/dt
        const double ddw = k * dw;              // d2(w)/dt2
        const double phi = (kTwoPi * f1 / k) * (r - 1.0);

        const double a0 = static_cast<double>(cfg_.stage2_chirp_ratio) * span;
        const double c_v = a0 / static_cast<double>(cfg_.stage2_v_max_rad_s);
        const double c_a = a0 / static_cast<double>(cfg_.stage2_a_max_rad_s2);
        const double q = 1.0 + (c_v * c_v) * (w * w) + (c_a * c_a) * (w * w * w * w);
        const double dq = (2.0 * c_v * c_v * w + 4.0 * c_a * c_a * w * w * w) * dw;
        const double ddq = (2.0 * c_v * c_v + 12.0 * c_a * c_a * w * w) * (dw * dw) +
                           (2.0 * c_v * c_v * w + 4.0 * c_a * c_a * w * w * w) * ddw;
        const double inv_sqrt_q = 1.0 / std::sqrt(q);
        const Jet amp = {
            a0 * inv_sqrt_q,
            -0.5 * a0 * inv_sqrt_q * dq / q,
            a0 * inv_sqrt_q * (0.75 * dq * dq / (q * q) - 0.5 * ddq / q)
        };

        const double sp = std::sin(phi);
        const double cp = std::cos(phi);
        const Jet carrier = {
            sp,
            cp * w,
            -sp * w * w + cp * dw
        };

        const Jet x = Add(roam, Multiply(amp, carrier));
        const Jet win = FadeWindow(t, T, static_cast<double>(cfg_.stage2_fade_s));
        const Jet out = Multiply(win, x);

        theta_ref_enc_rad = static_cast<float>(static_cast<double>(center_rad) + out.p);
        omega_ref_rad_s = static_cast<float>(out.v);
        alpha_ref_rad_s2 = static_cast<float>(out.a);
    }

    void EvalStage3Validation(float tau_s, float center_rad, float half_span_rad)
    {
        const double T = static_cast<double>(cfg_.stage3_ms) * 0.001;
        const double t = std::clamp(static_cast<double>(tau_s), 0.0, T);
        const double span = static_cast<double>(half_span_rad);

        // 慢基线 + 4 个互质频点 Schroeder 相位多正弦（总幅值比 0.50 + 0.38 = 0.88 < 1.0）
        const double a_base = static_cast<double>(cfg_.stage3_base_ratio) * span;
        const double w_base = kTwoPi * static_cast<double>(cfg_.stage3_base_freq_hz);
        Jet sum = {
            a_base * std::sin(w_base * t),
            a_base * w_base * std::cos(w_base * t),
            -a_base * w_base * w_base * std::sin(w_base * t)
        };

        static constexpr double kFreqHz[4] = {1.1, 2.3, 4.7, 7.9};
        static constexpr double kAmpRatio[4] = {0.16, 0.11, 0.07, 0.04};
        for (int i = 0; i < 4; ++i)
        {
            const double amp = kAmpRatio[i] * span;
            const double w = kTwoPi * kFreqHz[i];
            const double phase = -kPi * static_cast<double>(i * (i + 1)) / 4.0;
            const double ang = w * t + phase;
            sum.p += amp * std::sin(ang);
            sum.v += amp * w * std::cos(ang);
            sum.a += -amp * w * w * std::sin(ang);
        }

        const Jet win = FadeWindow(t, T, static_cast<double>(cfg_.stage3_fade_s));
        const Jet out = Multiply(win, sum);

        theta_ref_enc_rad = static_cast<float>(static_cast<double>(center_rad) + out.p);
        omega_ref_rad_s = static_cast<float>(out.v);
        alpha_ref_rad_s2 = static_cast<float>(out.a);
    }

    void UpdateProgress()
    {
        const uint32_t total_ms = cfg_.hold_start_ms + cfg_.stage1_ms +
                                  cfg_.stage2_ms + cfg_.stage3_ms + cfg_.hold_end_ms;
        if (total_ms == 0U || state == State::Idle || state == State::RampToCenter)
        {
            progress = 0.0f;
            return;
        }
        uint32_t acc = 0U;
        switch (state)
        {
        case State::HoldZeroBias:
            acc = stage_elapsed_ms;
            break;
        case State::QuasiStaticSweep:
            acc = cfg_.hold_start_ms + stage_elapsed_ms;
            break;
        case State::DynamicRoamChirp:
            acc = cfg_.hold_start_ms + cfg_.stage1_ms + stage_elapsed_ms;
            break;
        case State::ValidationMultisine:
            acc = cfg_.hold_start_ms + cfg_.stage1_ms + cfg_.stage2_ms + stage_elapsed_ms;
            break;
        case State::HoldEnd:
            acc = cfg_.hold_start_ms + cfg_.stage1_ms + cfg_.stage2_ms +
                  cfg_.stage3_ms + stage_elapsed_ms;
            break;
        case State::Done:
            acc = total_ms;
            break;
        case State::Idle:
        case State::RampToCenter:
        default:
            break;
        }
        progress = std::clamp(static_cast<float>(acc) / static_cast<float>(total_ms), 0.0f, 1.0f);
    }

    Config cfg_;
    uint32_t stage_start_tick_ = 0U;
    uint32_t last_tick_ = 0U;
    float last_dt_s_ = 0.001f;
    float ramp_start_rad_ = 0.0f;
    float ramp_duration_s_ = 1.0f;
};

/**
 * @brief VOFA+ USB 文本指令解析器（无堆分配、ISR 安全、支持分包/粘包/大小写与换行）。
 *
 * 在 VOFA+ 串口发送栏发送：
 *   - ID_START  ：置 enable_flag = 1（启动 Pitch 辨识激励）
 *   - ID_STOP   ：置 enable_flag = 0（立即退出辨识激励）
 *   - ID_TOGGLE ：翻转 enable_flag
 */
class PitchIdUsbCommandParser
{
public:
    enum class Action : uint8_t
    {
        None = 0,
        Start,
        Stop,
        Toggle
    };

    void Reset()
    {
        len_ = 0U;
    }

    Action FeedByte(uint8_t byte)
    {
        if (byte == '\r' || byte == '\n' || byte == ' ' || byte == '\t' || byte == '\0')
        {
            return Action::None;
        }
        char ch = static_cast<char>(byte);
        if (ch >= 'a' && ch <= 'z')
        {
            ch = static_cast<char>(ch - ('a' - 'A'));
        }
        if (len_ == kBufSize)
        {
            for (uint8_t i = 1U; i < kBufSize; ++i)
            {
                buf_[i - 1U] = buf_[i];
            }
            len_ = kBufSize - 1U;
        }
        buf_[len_++] = ch;

        if (EndsWith("ID_START"))
        {
            Reset();
            return Action::Start;
        }
        if (EndsWith("ID_STOP"))
        {
            Reset();
            return Action::Stop;
        }
        if (EndsWith("ID_TOGGLE"))
        {
            Reset();
            return Action::Toggle;
        }
        return Action::None;
    }

    void ApplyToFlag(const uint8_t *data, uint32_t len, volatile uint8_t &enable_flag)
    {
        if (data == nullptr || len == 0U)
        {
            return;
        }
        for (uint32_t i = 0U; i < len; ++i)
        {
            const Action act = FeedByte(data[i]);
            if (act == Action::Start)
            {
                enable_flag = 1U;
            }
            else if (act == Action::Stop)
            {
                enable_flag = 0U;
            }
            else if (act == Action::Toggle)
            {
                enable_flag = (enable_flag == 0U) ? 1U : 0U;
            }
        }
    }

private:
    static constexpr uint8_t kBufSize = 16U;

    bool EndsWith(const char *cmd) const
    {
        uint8_t cmd_len = 0U;
        while (cmd[cmd_len] != '\0')
        {
            ++cmd_len;
        }
        if (len_ < cmd_len)
        {
            return false;
        }
        const uint8_t offset = static_cast<uint8_t>(len_ - cmd_len);
        for (uint8_t i = 0U; i < cmd_len; ++i)
        {
            if (buf_[offset + i] != cmd[i])
            {
                return false;
            }
        }
        return true;
    }

    char buf_[kBufSize] = {};
    uint8_t len_ = 0U;
};

#endif // PITCH_ID_EXCITATION_HPP
