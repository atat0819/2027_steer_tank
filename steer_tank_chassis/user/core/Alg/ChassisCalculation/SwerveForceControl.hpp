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

    // 四轮独立速度环，直接输出电流，比例增益单位为 A/(轮端 rad/s)。
    float wheel_kp[4] = {1.3f, 1.3f, 1.3f, 1.3f};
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
    float yaw_correction_amps[4] = {};
    static constexpr float YAW_RATE_KP = 0.5f;
    static constexpr float MAX_YAW_CORRECTION_RAD_S = 0.15f;

    float YawRateCorrection(const float cmd[3], float measured_wz, float max_wz) const
    {
        // Keep zero-speed steering lock and braking independent of wheel-speed noise.
        const float max_speed = std::hypot(cmd[0], cmd[1]) + radius_ * std::fabs(cmd[2]);
        if (max_speed <= steer_lock_wheel_speed * WHEEL_RADIUS) return 0.0f;
        const float delta = std::clamp(YAW_RATE_KP * (cmd[2] - measured_wz),
                                       -MAX_YAW_CORRECTION_RAD_S, MAX_YAW_CORRECTION_RAD_S);
        return std::clamp(cmd[2] + delta, -max_wz, max_wz) - cmd[2];
    }

    float output_scale = 1.0f;
    bool steer_locked[4] = {false, false, false, false};

    SwerveForceControl()
        : radius_(std::sqrt(HALF_LENGTH * HALF_LENGTH + HALF_WIDTH * HALF_WIDTH)),
          ik_(radius_, WHEEL_RADIUS, azimuth_, zero_),
          fk_(radius_, WHEEL_RADIUS, azimuth_, zero_),
          id_(radius_, WHEEL_RADIUS, azimuth_, zero_) {}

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

    void ForwardKinematics(const float speed[4], const float angle[4], float velocity[3])
    {
        for (int i = 0; i < 4; ++i) fk_.Set_current_steer_angles(angle[i], i);
        fk_.OmniForKinematics(speed[0], speed[1], speed[2], speed[3]);
        velocity[0] = fk_.GetChassisVx();
        velocity[1] = fk_.GetChassisVy();
        velocity[2] = fk_.GetChassisVw();
    }

    // 最小/最大特征值比低于此值时启用等权 DLS，接近平行时阻尼最大。
    static constexpr double DLS_RATIO = 1e-3;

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
        const float trans_force[3] = {body_force[0], body_force[1], 0.0f};
        const float rot_force[3] = {0.0f, 0.0f, body_force[2]};
        float trans_torque[4] = {}, rot_torque[4] = {};
        AllocateTorque(trans_force, angle, trans_torque);
        AllocateTorque(rot_force, angle, rot_torque);
        for (int i = 0; i < 4; ++i)
        {
            translation[i] = trans_torque[i] / WHEEL_TORQUE_PER_AMP;
            rotation[i] = rot_torque[i] / WHEEL_TORQUE_PER_AMP;
        }
    }

    // 当前/目标舵角（rad），目标/实测轮速（rad/s），输出按逻辑轮序排列的电流（A）。
    void Update(const float angle[4], const float target_angle[4],
                const float ik_wheel_speed[4], const float wheel_speed[4],
                float current_out_amps[4], bool limit_current = false, float yaw_delta = 0.0f)
    {
        float peak_current = MAX_CURRENT;
        for (unsigned i = 0; i < 4; ++i)
        {
            // 舵角余弦投影：避免舵向尚未转到位时驱动轮按目标全速向侧向硬顶。
            const float steer_cos = std::max(0.0f, std::cos(target_angle[i] - angle[i]));
            wheel_target_speed[i] = ik_wheel_speed[i] * steer_cos;

            const float w_err = wheel_target_speed[i] - wheel_speed[i];
            const float dw_err = has_previous_error_ ? (w_err - previous_wheel_error_[i]) : 0.0f;
            wheel_error[i] = previous_wheel_error_[i] = w_err;
            wheel_current[i] = wheel_kp[i] * ShapeError(w_err, wheel_soft_zone, soft_min_scale) + wheel_kd[i] * dw_err;
            // Project only the yaw increment onto the actual rolling axis. Keep
            // wheel reversal signs and evaluate the same nonlinear P law twice.
            yaw_correction_amps[i] = 0.0f;
            if (yaw_delta != 0.0f && !steer_locked[i] && steer_cos > 0.0f)
            {
                const float dw = yaw_delta * radius_ * std::sin(angle[i] - azimuth_[i]) / WHEEL_RADIUS;
                yaw_correction_amps[i] = wheel_kp[i] * (ShapeError(w_err, wheel_soft_zone, soft_min_scale)
                    - ShapeError(w_err - dw, wheel_soft_zone, soft_min_scale));
            }
            peak_current = std::fmax(peak_current, std::fabs(wheel_current[i]));
        }
        has_previous_error_ = true;

        const float current_scale = limit_current ? (MAX_CURRENT / peak_current) : 1.0f;
        for (unsigned i = 0; i < 4; ++i)
        {
            current_out_amps[i] = wheel_current[i] * current_scale;
        }
        output_scale = current_scale;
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

    void ApplyAllocationScale(float translation_scale, float rotation_scale)
    {
        output_scale = std::min(translation_scale, rotation_scale);
    }

    void Reset()
    {
        for (unsigned i = 0; i < 4; ++i)
        {
            wheel_target_speed[i] = wheel_error[i] = previous_wheel_error_[i] = 0.0f;
            wheel_current[i] = yaw_correction_amps[i] = 0.0f;
            locked_steer_angle_[i] = 0.0f;
            has_locked_steer_angle_[i] = false;
            steer_locked[i] = false;
        }
        has_previous_error_ = false;
        output_scale = 1.0f;
    }

private:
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
