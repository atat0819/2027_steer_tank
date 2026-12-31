#ifndef SWERVE_FORCE_CONTROL_HPP
#define SWERVE_FORCE_CONTROL_HPP

#include "StringWheel.hpp"
#include <algorithm>
#include <cmath>

namespace Alg::CalculationBase
{
// 车体 X 向前，Y 向左，逆时针为正；轮序为前左(0/ID1)、前右(1/ID2)、后右(2/ID3)、后左(3/ID4)。
class SwerveForceControl
{
public:
    static constexpr float WHEEL_RADIUS = 0.045f;
    static constexpr float HALF_LENGTH = 0.173f;
    static constexpr float HALF_WIDTH = 0.173f;
    // 舵轮驱动电机参数：轮端 rad/s = 转子 rad/s / 总减速比。
    static constexpr float REDUCTION_RATIO = 268.0f / 17.0f;
    // 名义轮端 N*m/A，未计传动效率；实际系数需按舵轮传动标定。
    static constexpr float WHEEL_TORQUE_PER_AMP = 0.3f / 19.0f * REDUCTION_RATIO;
    static constexpr float RAW_PER_AMP = 16384.0f / 20.0f;
    static constexpr float MAX_CURRENT = 20.0f;
    static constexpr float CONTROL_PERIOD = 0.001f;

    // 轮端局部速度环。原 1.3 的斜率约一半交给车体环，锁舵制动保持原斜率。
    float wheel_kp[4] = {0.65f, 0.65f, 0.65f, 0.65f};
    float wheel_kd[4] = {0.0f, 0.0f, 0.0f, 0.0f};
    // 轮端柔性死区宽度（rad/s），<=0 时关闭。
    float wheel_soft_zone = 0.55f;
    // 零误差处最小切线刚度比例（0~1）；1.0f 退化为纯线性 PD。
    float soft_min_scale = 0.30f;
    // 微速死区锁舵阈值（轮端角速度 rad/s；0.35 rad/s 对应轮缘线速度约 0.0168 m/s，<=0 退化为仅严格零速保持）。
    float steer_lock_wheel_speed = 0.35f;

    // 观测状态
    float wheel_target_speed[4] = {};
    float wheel_error[4] = {};
    float wheel_current[4] = {};
    // 车体速度 PID。X/Y 误差 m/s、输出 N，偏航误差 rad/s、输出 N·m。
    // 积分量已乘 Ki 和时间。D 对反馈微分，默认关闭。
    float body_kp[3] = {300.0f, 300.0f, 12.0f};
    float body_ki[3] = {40.0f, 40.0f, 18.0f};
    float body_kd[3] = {};
    float integral_limit[3] = {8.0f, 8.0f, 1.2f};
    float body_target[3] = {}, body_error[3] = {}, integral[3] = {}, body_force[3] = {};
    static constexpr float MAX_FORCE_N = 140.0f;
    static constexpr float MAX_MOMENT_NM = 9.0f;
    static constexpr float MAX_TRANSLATION_FF_A = 8.0f;
    static constexpr float MAX_ROTATION_FF_A = 3.0f;

    // 逻辑轮方向，转子电流 A。优先量是总请求的一部分，仅用于功率分配。
    float translation_amps[4] = {}, rotation_amps[4] = {};
    float priority_amps[4] = {};
    float torque_feedforward[4] = {}; // 轮端 N·m
    float yaw_output_scale = 1.0f;
    float output_scale = 1.0f;
    float turn_translation_scale = 1.0f;
    bool steer_locked[4] = {false, false, false, false};

    SwerveForceControl()
        : radius_(std::sqrt(HALF_LENGTH * HALF_LENGTH + HALF_WIDTH * HALF_WIDTH)),
          ik_(radius_, WHEEL_RADIUS, azimuth_, zero_),
          fk_(radius_, WHEEL_RADIUS, azimuth_, zero_),
          id_(radius_, WHEEL_RADIUS, azimuth_, zero_) {}

    // 对称四轮中最快一轮满足 |v_i|² = a*s² + 2*b*s + (r*wz)²。
    // 保留转速，等比调整平移。仅限制因转向产生的速度变化，松开方向键仍立即归零。
    void PlanTurnTranslation(float target[3], bool turning, float wheel_speed_m_s, float step_m_s)
    {
        const float x = std::fabs(target[0]), y = std::fabs(target[1]);
        const float peak = std::max(x, y);
        if (peak == 0.0f)
        {
            turn_translation_scale = 1.0f;
            return;
        }

        float scale = 1.0f;
        if (turning)
        {
            const float w = std::fabs(target[2]);
            const float a = x*x + y*y;
            const float b = w * (HALF_WIDTH*x + HALF_LENGTH*y);
            const float d = wheel_speed_m_s*wheel_speed_m_s - radius_*radius_*w*w;
            if (d <= 0.0f) scale = 0.0f;
            else if (a + 2.0f*b > d) scale = d / (std::sqrt(b*b + a*d) + b);
        }
        const float step = step_m_s / peak;
        turn_translation_scale += std::clamp(scale - turn_translation_scale, -step, step);
        target[0] *= turn_translation_scale;
        target[1] *= turn_translation_scale;
    }

    // C1 光滑柔性死区：切线斜率从 e=0 处的 min_scale 线性升至 |e|>=zone 处的 1.0，零相移无超调。
    static float ShapeError(float err, float zone, float min_scale)
    {
        const float clamped_min = std::clamp(min_scale, 0.0f, 1.0f);
        if (zone <= 0.0f || clamped_min >= 1.0f)
        {
            return err;
        }
        const float abs_err = std::fabs(err);
        if (abs_err < zone)
        {
            return err * (clamped_min + 0.5f * (1.0f - clamped_min) * (abs_err / zone));
        }
        return err - std::copysign(0.5f * (1.0f - clamped_min) * zone, err);
    }

    void InverseKinematics(const float velocity[3], const float angle[4],
                           float target_angle[4], float target_speed[4])
    {
        constexpr float kTwoPi = 6.28318530717958647692f;
        for (int i = 0; i < 4; ++i) ik_.Set_current_steer_angles(angle[i], i);
        ik_.StringInvKinematics(velocity[0], velocity[1], velocity[2], 0, 1, 1);
        for (int i = 0; i < 4; ++i)
        {
            const float raw_speed = ik_.GetMotor_wheel(i);
            const bool in_deadzone = (steer_lock_wheel_speed > 0.0f)
                                         ? (std::fabs(raw_speed) < steer_lock_wheel_speed)
                                         : (raw_speed == 0.0f);
            if (in_deadzone)
            {
                if (!has_locked_steer_angle_[i])
                {
                    locked_steer_angle_[i] = angle[i];
                    has_locked_steer_angle_[i] = true;
                }
                // 按最短劣弧投影到当前单圈编码器邻域 [-π, π]，保持真实位置锁定的同时避免 0 <-> 2π 过零跳圈。
                target_angle[i] = angle[i] + std::remainder(locked_steer_angle_[i] - angle[i], kTwoPi);
                target_speed[i] = 0.0f;
                steer_locked[i] = true;
            }
            else
            {
                has_locked_steer_angle_[i] = false;
                steer_locked[i] = false;
                target_angle[i] = ik_.GetMotor_direction(i);
                target_speed[i] = raw_speed;
            }
        }
    }

    void ForwardKinematics(const float speed[4], const float angle[4], float velocity[3],
                           const float *reference = nullptr, float *projected = nullptr)
    {
        for (int i = 0; i < 4; ++i) fk_.Set_current_steer_angles(angle[i], i);
        fk_.OmniForKinematics(speed[0], speed[1], speed[2], speed[3], reference, projected);
        velocity[0] = fk_.GetChassisVx();
        velocity[1] = fk_.GetChassisVy();
        velocity[2] = fk_.GetChassisVw();
    }

    static constexpr double DLS_RATIO = WheelMath::SWERVE_DAMPING_RATIO;

    // 逆动力学分配：[Fx,Fy,Mz]（N、N、N*m）按当前舵角 -> 四轮轮端扭矩（N*m）。
    void AllocateTorque(const float body_force[3], const float angle[4], float wheel_torque_out[4],
                        double dls_ratio = DLS_RATIO)
    {
        for (int i = 0; i < 4; ++i) id_.Set_current_steer_angles(angle[i], i);
        id_.OmniInvDynamics(body_force[0], body_force[1], body_force[2], dls_ratio);
        for (int i = 0; i < 4; ++i) wheel_torque_out[i] = id_.GetMotorTorque(i);
    }

    // 按当前舵角分别分配纯平动电流与纯旋转电流（A）。
    void AllocateForce(const float body_force[3], const float angle[4],
                       float translation[4], float rotation[4])
    {
        String_ID::Allocation map;
        BuildMap(angle, nullptr, map);
        SplitForce(map, body_force, translation, rotation);
    }

    // 独立轮速反馈，保留低速锁舵和余弦投影。整车控制由 UpdateDrive 调用。
    void Update(const float angle[4], const float target_angle[4],
                const float ik_wheel_speed[4], const float wheel_speed[4],
                float current_out_amps[4], bool limit_current = false)
    {
        for (unsigned i = 0; i < 4; ++i)
        {
            const float c = std::max(0.0f, std::cos(target_angle[i] - angle[i]));
            wheel_target_speed[i] = ik_wheel_speed[i] * c;
            const float err = wheel_target_speed[i] - wheel_speed[i];
            const float delta = has_previous_error_ ? err - previous_wheel_error_[i] : 0.0f;
            wheel_error[i] = previous_wheel_error_[i] = err;
            const float kp = steer_locked[i] ? 2.0f * wheel_kp[i] : wheel_kp[i];
            wheel_current[i] = kp * ShapeError(err, wheel_soft_zone, soft_min_scale) + wheel_kd[i] * delta;
            current_out_amps[i] = wheel_current[i];

            // 单轮接近瞬时旋转中心时平滑退出力矩分配。锁舵的轮子只保留制动。
            const float unlock = steer_lock_wheel_speed > 0.0f
                ? std::clamp(std::fabs(ik_wheel_speed[i]) / steer_lock_wheel_speed - 1.0f, 0.0f, 1.0f)
                : 1.0f;
            weight_[i] = steer_locked[i] ? 0.0f : c * c * unlock;
        }
        has_previous_error_ = true;
        output_scale = limit_current ? LimitPeak(current_out_amps, MAX_CURRENT) : 1.0f;
    }

    // 完整轮向路径。车体 PID 只产生力和力矩，不向舵角目标叠加轮速估计偏差。
    void UpdateDrive(const float target[3], const float angle[4], const float speed[4],
                     float target_angle[4], float feedback[3], float current[4],
                     float priority_limit, bool limit_current = false, float dt = CONTROL_PERIOD)
    {
        if (!(dt > 0.0f && dt <= 0.005f))
        {
            ResetBody();
            dt = CONTROL_PERIOD;
        }
        float ik_speed[4];
        InverseKinematics(target, angle, target_angle, ik_speed);
        Update(angle, target_angle, ik_speed, speed, current);
        ForwardKinematics(speed, angle, feedback, wheel_target_speed, body_target);
        if (steer_locked[0] && steer_locked[1] && steer_locked[2] && steer_locked[3])
        {
            ResetBody();
        }
        else
        {
            String_ID::Allocation map;
            BuildMap(angle, weight_, map);
            UpdateBody(target, feedback, map, dt);
            SplitForce(map, body_force, translation_amps, rotation_amps);
            const float t_scale = LimitPeak(translation_amps, MAX_TRANSLATION_FF_A);
            const float r_scale = LimitPeak(rotation_amps, MAX_ROTATION_FF_A);
            for (unsigned i = 0; i < 4; ++i)
            {
                const float ff = translation_amps[i] + rotation_amps[i];
                torque_feedforward[i] = ff * WHEEL_TORQUE_PER_AMP;
                current[i] += ff;
            }
            BuildYawPriority(map, current, priority_limit);
            RollbackIntegral(t_scale, r_scale);
        }
        const float scale = limit_current ? LimitPeak(current, MAX_CURRENT) : 1.0f;
        ApplyAllocationScale(scale, scale);
    }

    // 基于实时舵角将轮速环电流正交拆分为：平动(零偏航)、旋转(沿偏航力臂最小范数)、零空间协调三分量。
    // 三分量两两正交（满足勾股能量守恒），在近平行/奇异舵角下绝无病态放大，且衰减平动不改变净偏航力矩。
    void GetCurrentComponents(const float angle[4],
                              float translation[4], float rotation[4], float coordination[4])
    {
        float achieved[3] = {};
        float yaw_arm[4] = {};
        float yaw_norm_sq = 0.0f;
        for (int i = 0; i < 4; ++i)
        {
            const float f = wheel_current[i] * WHEEL_TORQUE_PER_AMP / WHEEL_RADIUS;
            const float c = std::cos(angle[i]), s = std::sin(angle[i]);
            yaw_arm[i] = std::cos(azimuth_[i]) * s - std::sin(azimuth_[i]) * c;
            yaw_norm_sq += yaw_arm[i] * yaw_arm[i];
            achieved[0] += f * c;
            achieved[1] += f * s;
            achieved[2] += f * radius_ * yaw_arm[i];
        }

        float wrench_torque[4] = {};
        // 电流拆分需要正交投影，避免将阻尼残差当成轮间协调电流。
        AllocateTorque(achieved, angle, wrench_torque, 0.0);
        float wrench[4] = {};
        float yaw_dot = 0.0f;
        for (int i = 0; i < 4; ++i)
        {
            wrench[i] = wrench_torque[i] / WHEEL_TORQUE_PER_AMP;
            coordination[i] = wheel_current[i] - wrench[i];
            yaw_dot += yaw_arm[i] * wrench[i];
        }

        const float yaw_coeff = yaw_norm_sq > 1e-8f ? (yaw_dot / yaw_norm_sq) : 0.0f;
        for (int i = 0; i < 4; ++i)
        {
            rotation[i] = yaw_coeff * yaw_arm[i];
            translation[i] = wrench[i] - rotation[i];
        }
    }

    // 功率环保留的可能只是部分偏航电流，按实际保留的力矩比例回退偏航积分。
    void ApplyAllocationScale(float base_scale, float priority_scale)
    {
        output_scale = base_scale;
        yaw_output_scale = base_scale + priority_fraction_ * (priority_scale - base_scale);
        RollbackIntegral(output_scale, yaw_output_scale);
    }

    void Reset()
    {
        ResetBody();
        for (unsigned i = 0; i < 4; ++i)
        {
            wheel_target_speed[i] = wheel_error[i] = previous_wheel_error_[i] = 0.0f;
            wheel_current[i] = locked_steer_angle_[i] = weight_[i] = 0.0f;
            has_locked_steer_angle_[i] = steer_locked[i] = false;
        }
        has_previous_error_ = false;
        turn_translation_scale = output_scale = yaw_output_scale = 1.0f;
    }

private:
    float weight_[4] = {};
    float previous_integral_[3] = {}, previous_feedback_[3] = {}, previous_target_[3] = {};
    float derivative_[3] = {};
    float priority_fraction_ = 0.0f;
    bool body_initialized_ = false;

    void ResetBody()
    {
        for (unsigned j = 0; j < 3; ++j)
        {
            body_target[j] = body_error[j] = body_force[j] = integral[j] = previous_integral_[j] = 0.0f;
            previous_feedback_[j] = previous_target_[j] = derivative_[j] = 0.0f;
        }
        for (unsigned i = 0; i < 4; ++i)
            translation_amps[i] = rotation_amps[i] = priority_amps[i] = torque_feedforward[i] = 0.0f;
        body_initialized_ = false;
        priority_fraction_ = 0.0f;
    }

    static float LimitPeak(float amps[4], float limit)
    {
        float peak = 0.0f;
        for (unsigned i = 0; i < 4; ++i) peak = std::max(peak, std::fabs(amps[i]));
        if (peak <= limit) return 1.0f;
        const float scale = limit / peak;
        for (unsigned i = 0; i < 4; ++i) amps[i] *= scale;
        return scale;
    }

    void BuildMap(const float angle[4], const float *weight, String_ID::Allocation &map)
    {
        for (int i = 0; i < 4; ++i) id_.Set_current_steer_angles(angle[i], i);
        id_.BuildAllocation(map, weight, DLS_RATIO);
    }

    void SplitForce(const String_ID::Allocation &map, const float force[3],
                    float translation[4], float rotation[4]) const
    {
        constexpr float to_amps = WHEEL_RADIUS / WHEEL_TORQUE_PER_AMP;
        for (unsigned i = 0; i < 4; ++i)
        {
            translation[i] = to_amps * (map.wheel[i][0] * force[0] + map.wheel[i][1] * force[1]);
            rotation[i] = to_amps * map.wheel[i][2] * (force[2] / radius_);
        }
    }

    void RollbackIntegral(float translation_scale, float rotation_scale)
    {
        for (unsigned j = 0; j < 3; ++j)
        {
            const float scale = j == 2 ? rotation_scale : translation_scale;
            if (scale < 0.99999f && std::fabs(integral[j]) > std::fabs(previous_integral_[j]) &&
                body_error[j] * body_force[j] > 0.0f)
                integral[j] = previous_integral_[j];
        }
    }

    void UpdateBody(const float target[3], const float feedback[3],
                    const String_ID::Allocation &map, float dt)
    {
        const bool reorient = (previous_target_[0] != 0.0f || previous_target_[1] != 0.0f) &&
            target[0] * previous_target_[0] + target[1] * previous_target_[1] <= 0.0f;
        for (unsigned j = 0; j < 3; ++j)
        {
            if (reorient || (target[j] != previous_target_[j] && target[j] * previous_target_[j] <= 0.0f))
                integral[j] = 0.0f;
            body_error[j] = body_target[j] - feedback[j];
            previous_integral_[j] = integral[j];
            // 积分分离，只在接近目标时消除持续的负载偏差。
            if (std::fabs(body_error[j]) < (j == 2 ? 0.45f : 0.35f))
                integral[j] = std::clamp(integral[j] + body_ki[j] * body_error[j] * dt,
                                         -integral_limit[j], integral_limit[j]);
            const float slope = body_initialized_ ? (previous_feedback_[j] - feedback[j]) / dt : 0.0f;
            derivative_[j] += dt / (0.010f + dt) * (slope - derivative_[j]);
            body_force[j] = body_kp[j] * body_error[j] + integral[j] + body_kd[j] * derivative_[j];
            previous_target_[j] = target[j];
            previous_feedback_[j] = feedback[j];
        }
        body_initialized_ = true;
        // XY 按同一倍率限幅，避免斜向指令改变方向。
        const float norm = std::hypot(body_force[0], body_force[1]);
        const float scale = norm > MAX_FORCE_N ? MAX_FORCE_N / norm : 1.0f;
        body_force[0] *= scale;
        body_force[1] *= scale;
        const float moment = body_force[2];
        body_force[2] = std::clamp(moment, -MAX_MOMENT_NM, MAX_MOMENT_NM);
        RollbackIntegral(scale, body_force[2] == moment ? 1.0f : 0.0f);

        // 未对齐或降秩时，用实际可分配的合力回退不可达分量，允许反向卸载。
        const float request[3] = {body_force[0], body_force[1], body_force[2] / radius_};
        for (unsigned j = 0; j < 3; ++j)
        {
            float delivered = 0.0f;
            for (unsigned k = 0; k < 3; ++k) delivered += map.body[j][k] * request[k];
            const float deficit = request[j] - delivered;
            if (std::fabs(integral[j]) > std::fabs(previous_integral_[j]) &&
                body_error[j] * deficit > 0.0f && std::fabs(deficit) > 0.02f * std::fabs(request[j]) + 0.001f)
                integral[j] = previous_integral_[j];
        }
    }

    // 从总请求中标出需要优先保留的偏航分量，不二次叠加。径向轮、锁舵轮、
    // 正在跨越 ±90° 的轮子不靠除以小力臂来制造转矩。
    void BuildYawPriority(const String_ID::Allocation &map, const float current[4], float limit)
    {
        float requested = 0.0f, reserved = 0.0f;
        for (unsigned i = 0; i < 4; ++i)
        {
            const float dw = radius_ * map.arm[i] * body_error[2] / WHEEL_RADIUS;
            const float local = wheel_kp[i] * weight_[i] *
                (ShapeError(wheel_error[i], wheel_soft_zone, soft_min_scale) -
                 ShapeError(wheel_error[i] - dw, wheel_soft_zone, soft_min_scale));
            priority_amps[i] = rotation_amps[i] + local;
            requested += map.arm[i] * current[i];
            reserved += map.arm[i] * priority_amps[i];
        }
        // 限制到原请求同向的净偏航力矩，避免平移与旋转抵消时单独放大一侧。
        const float magnitude = std::fabs(reserved);
        float scale = 0.0f;
        if (requested * reserved > 0.0f && magnitude > 1.e-6f && limit > 0.0f)
            scale = std::min(1.0f, std::fabs(requested) / magnitude);
        for (float &amps : priority_amps) amps *= scale;
        scale *= LimitPeak(priority_amps, std::max(0.0f, limit));
        priority_fraction_ = std::fabs(requested) > 1.e-6f
            ? std::min(1.0f, scale * magnitude / std::fabs(requested)) : 0.0f;
    }

    float radius_;
    const float azimuth_[4] = {
        std::atan2(HALF_WIDTH, HALF_LENGTH),   // [0] 前左 (ID 1)
        std::atan2(-HALF_WIDTH, HALF_LENGTH),  // [1] 前右 (ID 2)
        std::atan2(-HALF_WIDTH, -HALF_LENGTH), // [2] 后右 (ID 3)
        std::atan2(HALF_WIDTH, -HALF_LENGTH)   // [3] 后左 (ID 4)
    };
    const float zero_[4] = {};
    String_IK ik_;
    String_FK fk_;
    String_ID id_;
    float previous_wheel_error_[4] = {};
    float locked_steer_angle_[4] = {};
    bool has_locked_steer_angle_[4] = {false, false, false, false};
    bool has_previous_error_ = false;
};
}
#endif
