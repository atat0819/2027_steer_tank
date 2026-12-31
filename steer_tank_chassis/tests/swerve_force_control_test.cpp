#define MECANUM_FORCE_CONTROL_HPP // 舵轮必须能在麦轮类不可用时独立编译。
#include "user/core/Alg/ChassisCalculation/SwerveForceControl.hpp"
#include <cassert>
#include <cmath>

using Alg::CalculationBase::SwerveForceControl;

static bool near(float a, float b, float tol = 0.001f) {
    return std::fabs(a - b) <= tol;
}

static void compute_wrench(const float currents[4], const float angles[4], float wrench[3]) {
    const float r = std::hypot(SwerveForceControl::HALF_LENGTH, SwerveForceControl::HALF_WIDTH);
    const float azimuth[4] = {
        std::atan2(SwerveForceControl::HALF_WIDTH, SwerveForceControl::HALF_LENGTH),
        std::atan2(-SwerveForceControl::HALF_WIDTH, SwerveForceControl::HALF_LENGTH),
        std::atan2(-SwerveForceControl::HALF_WIDTH, -SwerveForceControl::HALF_LENGTH),
        std::atan2(SwerveForceControl::HALF_WIDTH, -SwerveForceControl::HALF_LENGTH),
    };
    wrench[0] = wrench[1] = wrench[2] = 0.0f;
    for (int i = 0; i < 4; ++i) {
        const float f = currents[i] * SwerveForceControl::WHEEL_TORQUE_PER_AMP / SwerveForceControl::WHEEL_RADIUS;
        const float c = std::cos(angles[i]);
        const float s = std::sin(angles[i]);
        wrench[0] += f * c;
        wrench[1] += f * s;
        wrench[2] += f * r * (std::cos(azimuth[i]) * s - std::sin(azimuth[i]) * c);
    }
}

static void check_body_pid() {
    using C = SwerveForceControl;
    constexpr float r=C::WHEEL_RADIUS, b=C::HALF_WIDTH, dt=C::CONTROL_PERIOD;
    const float forward[]={1,0,0}, stop[3]={}, angle[4]={}, zero[4]={};
    const float measured[]={(.95f-.1f*b)/r,(.95f+.1f*b)/r,(.95f+.1f*b)/r,(.95f-.1f*b)/r};
    float tgt[4],fb[3],amps[4];
    C c;
    c.UpdateDrive(forward,angle,measured,tgt,fb,amps,2.5f);
    assert(near(fb[0],.95f) && near(fb[2],.1f));
    assert(near(c.integral[0],.05f*c.body_ki[0]*dt,1e-5f));
    assert(near(c.integral[2],-.1f*c.body_ki[2]*dt,1e-5f));
    assert(near(c.body_force[0],.05f*c.body_kp[0]+c.integral[0]));
    assert(near(c.body_force[2],-.1f*c.body_kp[2]+c.integral[2]));
    for (int i=0;i<4;++i) {
        const float side=(i==0 || i==3) ? -1.f : 1.f;
        const float tau=r*(c.body_force[0]+side*c.body_force[2]/b)/4;
        assert(near(tgt[i],0));
        assert(near(c.torque_feedforward[i],tau));
        assert(near(amps[i],c.wheel_current[i]+tau/C::WHEEL_TORQUE_PER_AMP));
    }
    // Only the common request was cut. The fully protected yaw integral must remain.
    c.ApplyAllocationScale(.1f,1.f);
    assert(near(c.integral[0],0,1e-7f));
    assert(c.integral[2]<-.001f);
    c.Reset();
    for (int j=0;j<1000;++j) {
        c.UpdateDrive(forward,angle,measured,tgt,fb,amps,1.25f);
        c.ApplyAllocationScale(.1f,.2f);
    }
    for (float value:c.integral) assert(near(value,0,1e-7f));
    for (int j=0;j<6000;++j) c.UpdateDrive(forward,angle,measured,tgt,fb,amps,1.25f);
    assert(near(c.integral[0],c.integral_limit[0]));
    assert(near(c.integral[2],-c.integral_limit[2]));
    // Opposite error can unwind a saturated integral even with power limiting.
    const float opposite[]={(1.001f+.001f*b)/r,(1.001f-.001f*b)/r,
                            (1.001f-.001f*b)/r,(1.001f+.001f*b)/r};
    c.UpdateDrive(forward,angle,opposite,tgt,fb,amps,1.25f);
    c.ApplyAllocationScale(.1f,.2f);
    assert(c.integral[0]<c.integral_limit[0] && c.integral[2]>-c.integral_limit[2]);
    // The P term can already have reversed while the previous I term is still unloading.
    const float old_x=c.integral[0], old_yaw=c.integral[2];
    const float stronger[]={(1.15f+.25f*b)/r,(1.15f-.25f*b)/r,(1.15f-.25f*b)/r,(1.15f+.25f*b)/r};
    c.UpdateDrive(forward,angle,stronger,tgt,fb,amps,1.25f);
    c.ApplyAllocationScale(.1f,.2f);
    assert(c.integral[0]<old_x && c.integral[2]>old_yaw);
    // All locked or invalid feedback reset clears force memory without releasing the wheel brakes.
    c.UpdateDrive(stop,angle,measured,tgt,fb,amps,1.25f);
    for (float value:c.integral) assert(value==0);
    for (float v:amps) assert(v<0);
    c.UpdateDrive(stop,angle,zero,tgt,fb,amps,1.25f);
    for (float v:amps) assert(v==0);
    c.UpdateDrive(forward,angle,measured,tgt,fb,amps,1.25f);
    c.Reset();
    for (float v:c.integral) assert(v==0);
    for (float v:c.torque_feedforward) assert(v==0);
    for (float v:c.priority_amps) assert(v==0);

    // A small command normal to four parallel wheels cannot build stored lateral force.
    const float lateral[]={0,.15f,0};
    for(int j=0;j<1000;++j) c.UpdateDrive(lateral,angle,zero,tgt,fb,amps,2.5f);
    assert(near(c.integral[1],0,1e-6f));
    for (float v:amps) assert(near(v,0,.00001f));
    // With no yaw arm even during translation, the yaw integrator cannot wind up.
    constexpr float pi=3.14159265359f;
    const float radial[]={pi/4,-pi/4,-3*pi/4,3*pi/4}, weak[]={1,0,.3f};
    for(int j=0;j<1000;++j) c.UpdateDrive(weak,radial,zero,tgt,fb,amps,2.5f);
    assert(near(c.integral[2],0,1e-6f));
    for (float v:c.rotation_amps) assert(near(v,0,.00001f));

    // Derivative uses measurements, with no command kick. A timing gap discards stale history.
    c.Reset();
    c.body_ki[0]=c.body_kp[0]=0;
    c.body_kd[0]=1;
    c.UpdateDrive(forward,angle,zero,tgt,fb,amps,1.25f);
    const float fast[]={2,0,0};
    c.UpdateDrive(fast,angle,zero,tgt,fb,amps,1.25f);
    assert(c.body_force[0]==0);
    c.UpdateDrive(fast,angle,measured,tgt,fb,amps,1.25f);
    assert(c.body_force[0]<0);
    c.UpdateDrive(fast,angle,zero,tgt,fb,amps,1.25f,false,.05f);
    assert(c.body_force[0]==0);
    // No extra current when neither feedback loop requests any.
    C off;
    for(float &k:off.body_kp) k=0;
    for(float &k:off.body_ki) k=0;
    for(float &k:off.wheel_kp) k=0;
    off.UpdateDrive(weak,angle,measured,tgt,fb,amps,2.5f);
    for(float v:amps) assert(v==0);
    for(float v:off.priority_amps) assert(v==0);
    // The diagnostic no-power-limit branch still respects the per-motor current limit.
    C bounded;
    bounded.UpdateDrive(fast,angle,zero,tgt,fb,amps,2.5f,true);
    assert(bounded.output_scale<1.f);
    for(float v:amps) assert(std::fabs(v)<=C::MAX_CURRENT+.00001f);
}

int main() {
    check_body_pid();
    constexpr float kPi = 3.14159265358979323846f;
    SwerveForceControl controller;
    float angles[4] = {}, speeds[4] = {}, velocity[3] = {}, target_angle[4] = {}, target_speed[4] = {};

    // 1. 运动学正逆解与就近过零连续性
    const float forward[3] = {1.0f, 0.0f, 0.0f};
    controller.InverseKinematics(forward, angles, target_angle, target_speed);
    for (int i = 0; i < 4; ++i) {
        assert(near(target_angle[i], 0.0f));
        assert(target_speed[i] > 0.0f);
        speeds[i] = target_speed[i];
    }
    controller.ForwardKinematics(speeds, angles, velocity);
    assert(near(velocity[0], 1.0f) && near(velocity[1], 0.0f) && near(velocity[2], 0.0f));

    const float left[3] = {0.0f, 1.0f, 0.0f};
    controller.InverseKinematics(left, angles, target_angle, target_speed);
    for (int i = 0; i < 4; ++i) {
        assert(near(std::cos(target_angle[i]) * target_speed[i], 0.0f));
        assert(target_speed[i] * std::sin(target_angle[i]) > 0.0f);
    }
    angles[0] = 6.20f;
    controller.InverseKinematics(forward, angles, target_angle, target_speed);
    assert(std::fabs(target_angle[0] - angles[0]) < 0.1f);

    // 验证顺时针逻辑轮序 [0]=左前, [1]=右前, [2]=右后, [3]=左后：逆时针自旋 (wz > 0) 时的轮缘切线方向
    for (float &a : angles) a = 0.0f;
    const float ccw_spin[3] = {0.0f, 0.0f, 1.0f};
    controller.InverseKinematics(ccw_spin, angles, target_angle, target_speed);
    const float sign_x[4] = {-1.0f, +1.0f, +1.0f, -1.0f};
    const float sign_y[4] = {+1.0f, +1.0f, -1.0f, -1.0f};
    for (int i = 0; i < 4; ++i) {
        assert(target_speed[i] * std::cos(target_angle[i]) * sign_x[i] > 0.0f);
        assert(target_speed[i] * std::sin(target_angle[i]) * sign_y[i] > 0.0f);
    }

    // Near-parallel steering: no torque jump across the former 1e-4 cutoff.
    {
        const float lateral[3] = {0, 1, 0};
        float previous = 0;
        for (int j = 0; j <= 400; ++j) {
            const float a = j * 0.0001f;
            const float headings[4] = {a, -a, a, -a};
            float torque[4];
            controller.AllocateTorque(lateral, headings, torque);
            assert(std::isfinite(torque[0]) && std::fabs(torque[0] - previous) < 0.005f);
            if (j == 70) assert(torque[0] > 0 && torque[0] < 0.15f);
            previous = torque[0];
        }
    }

    // 2. AllocateForce 按当前舵角正确分配平动与旋转电流
    float translation[4] = {}, rotation[4] = {}, coordination[4] = {};
    const float force[3] = {40.0f, 0.0f, 0.0f};
    for (float &a : angles) a = 0.0f;
    controller.AllocateForce(force, angles, translation, rotation);
    for (int i = 0; i < 4; ++i) {
        assert(translation[i] > 0.0f);
        assert(near(rotation[i], 0.0f));
    }
    for (float &a : angles) a = kPi * 0.5f;
    controller.AllocateForce(force, angles, translation, rotation);
    for (int i = 0; i < 4; ++i) assert(near(translation[i], 0.0f));

    // 3. C1 柔性死区 ShapeError：奇对称、连续性、切线斜率上/下界、关闭条件
    assert(near(SwerveForceControl::ShapeError(0.0f, 0.04f, 0.30f), 0.0f, 1e-6f));
    assert(near(SwerveForceControl::ShapeError(-0.025f, 0.04f, 0.30f),
                -SwerveForceControl::ShapeError(0.025f, 0.04f, 0.30f), 1e-6f));
    assert(near(SwerveForceControl::ShapeError(-0.12f, 0.04f, 0.30f),
                -SwerveForceControl::ShapeError(0.12f, 0.04f, 0.30f), 1e-6f));
    // zone 处连续
    const float left_val = SwerveForceControl::ShapeError(0.04f - 1e-5f, 0.04f, 0.30f);
    const float right_val = SwerveForceControl::ShapeError(0.04f + 1e-5f, 0.04f, 0.30f);
    assert(near(left_val, right_val, 5e-5f));
    // 数值导数 du/de 始终落在 [0.30, 1.0]，零点附近约为 0.30，区外为 1.0
    const float de = 1e-4f;
    const float slope0 = (SwerveForceControl::ShapeError(de, 0.04f, 0.30f) -
                          SwerveForceControl::ShapeError(0.0f, 0.04f, 0.30f)) / de;
    assert(near(slope0, 0.30f, 0.01f));
    const float slope_out = (SwerveForceControl::ShapeError(0.08f + de, 0.04f, 0.30f) -
                             SwerveForceControl::ShapeError(0.08f, 0.04f, 0.30f)) / de;
    assert(near(slope_out, 1.0f, 0.01f));
    for (int k = 0; k <= 120; ++k) {
        const float e = k * 0.001f;
        const float slope = (SwerveForceControl::ShapeError(e + de, 0.04f, 0.30f) -
                             SwerveForceControl::ShapeError(e, 0.04f, 0.30f)) / de;
        assert(slope >= 0.30f - 0.005f && slope <= 1.0f + 0.005f);
    }
    assert(near(SwerveForceControl::ShapeError(0.03f, 0.0f, 0.30f), 0.03f, 1e-6f));
    assert(near(SwerveForceControl::ShapeError(0.03f, 0.04f, 1.0f), 0.03f, 1e-6f));

    // 4. 零增益必须输出零电流
    for (float &a : angles) a = 0.0f;
    for (float &a : target_angle) a = 0.0f;
    const float zero_wheels[4] = {};
    float out[4] = {};
    {
        SwerveForceControl zero_ctrl;
        for (float &g : zero_ctrl.wheel_kp) g = 0.0f;
        for (float &g : zero_ctrl.wheel_kd) g = 0.0f;
        zero_ctrl.Update(angles, target_angle, target_speed, zero_wheels, out);
        for (int i = 0; i < 4; ++i) assert(near(out[i], 0.0f, 1e-6f));
    }

    // 轮速环与舵角余弦投影
    {
        SwerveForceControl wheel_only;
        wheel_only.wheel_soft_zone = 0.0f;
        const float ik_spd[4] = {10.0f, 10.0f, 10.0f, 10.0f};
        const float cur_ang[4] = {0.0f, 0.0f, 0.0f, 0.0f};
        // 0° 全速，60° 半速，90° 归零，120° 截断归零
        const float tgt_ang[4] = {0.0f, kPi / 3.0f, kPi * 0.5f, 2.0f * kPi / 3.0f};
        wheel_only.Update(cur_ang, tgt_ang, ik_spd, zero_wheels, out);
        assert(near(wheel_only.wheel_target_speed[0], 10.0f));
        assert(near(wheel_only.wheel_target_speed[1], 5.0f));
        assert(near(wheel_only.wheel_target_speed[2], 0.0f, 1e-5f));
        assert(near(wheel_only.wheel_target_speed[3], 0.0f, 1e-5f));
        for (int i = 0; i < 4; ++i) {
            const float expected_amps = wheel_only.wheel_kp[i] * wheel_only.wheel_target_speed[i];
            assert(near(out[i], expected_amps));
        }
    }

    // 各轮独立驱动、制动、复位及限流
    {
        SwerveForceControl drive;
        const float ik_spd[4] = {40.0f, 40.0f, 40.0f, 40.0f};
        const float measured[4] = {38.0f, 42.0f, 40.0f, 39.0f};
        drive.Update(angles, target_angle, ik_spd, measured, out);
        for (int i = 0; i < 4; ++i) {
            assert(near(out[i], drive.wheel_current[i]));
        }
        assert(out[0] > 0 && out[1] < 0 && out[2] == 0 && out[3] > 0);
        drive.Reset();
        for (float current : drive.wheel_current) assert(current == 0.0f);
        drive.Update(angles, target_angle, ik_spd, zero_wheels, out, true);
        float max_abs = 0.0f;
        for (int i = 0; i < 4; ++i) max_abs = std::fmax(max_abs, std::fabs(out[i]));
        assert(near(max_abs, SwerveForceControl::MAX_CURRENT, 1e-3f));
        assert(drive.output_scale < 1.0f && drive.output_scale > 0.0f);
    }

    // 8. GetCurrentComponents：在多组舵角（含秩亏并行与近平行病态舵角）与非对称轮速下验证三向正交性、零空间性及偏航力矩隔离
    {
        const float azimuth[4] = {
            std::atan2(SwerveForceControl::HALF_WIDTH, SwerveForceControl::HALF_LENGTH),
            std::atan2(-SwerveForceControl::HALF_WIDTH, SwerveForceControl::HALF_LENGTH),
            std::atan2(-SwerveForceControl::HALF_WIDTH, -SwerveForceControl::HALF_LENGTH),
            std::atan2(SwerveForceControl::HALF_WIDTH, -SwerveForceControl::HALF_LENGTH),
        };
        const float test_angles[7][4] = {
            {0.0f, 0.0f, 0.0f, 0.0f},
            {kPi * 0.5f, kPi * 0.5f, kPi * 0.5f, kPi * 0.5f},
            {kPi * 0.25f, kPi * 0.25f, kPi * 0.25f, kPi * 0.25f},
            {azimuth[0] + kPi * 0.5f, azimuth[1] + kPi * 0.5f, azimuth[2] + kPi * 0.5f, azimuth[3] + kPi * 0.5f},
            {0.3f, -0.5f, 1.1f, 2.2f},
            {0.1f, -0.1f, 0.1f, -0.1f},
            {-0.017f, -0.0092f, -0.0115f, 3.1453f},
        };
        const float v_req[3] = {1.2f, -0.4f, 0.8f};
        const float meas_wheel[4] = {-8.0f, 15.0f, -3.0f, 11.0f}; // 非对称实测轮速激励出非零 coordination

        for (int cfg = 0; cfg < 7; ++cfg) {
            SwerveForceControl c;
            float tgt_a[4] = {}, ik_s[4] = {};
            c.InverseKinematics(v_req, test_angles[cfg], tgt_a, ik_s);
            c.Update(test_angles[cfg], tgt_a, ik_s, meas_wheel, out, false);
            c.GetCurrentComponents(test_angles[cfg], translation, rotation, coordination);

            float max_coord = 0.0f;
            float dot_tr = 0.0f, dot_tc = 0.0f, dot_rc = 0.0f;
            float norm_t = 0.0f, norm_r = 0.0f, norm_c = 0.0f, norm_tot = 0.0f;
            for (int i = 0; i < 4; ++i) {
                assert(near(translation[i] + rotation[i] + coordination[i], c.wheel_current[i], 1e-4f));
                max_coord = std::fmax(max_coord, std::fabs(coordination[i]));
                dot_tr += translation[i] * rotation[i];
                dot_tc += translation[i] * coordination[i];
                dot_rc += rotation[i] * coordination[i];
                norm_t += translation[i] * translation[i];
                norm_r += rotation[i] * rotation[i];
                norm_c += coordination[i] * coordination[i];
                norm_tot += c.wheel_current[i] * c.wheel_current[i];
            }
            assert(max_coord > 0.01f);
            assert(std::fabs(dot_tr) <= 1e-2f + 2e-3f * std::sqrt(norm_t * norm_r));
            assert(std::fabs(dot_tc) <= 1e-2f + 2e-3f * std::sqrt(norm_t * norm_c));
            assert(std::fabs(dot_rc) <= 1e-2f + 2e-3f * std::sqrt(norm_r * norm_c));
            assert(near(norm_t + norm_r + norm_c, norm_tot, std::fmax(1e-2f, norm_tot * 1e-3f)));

            float w_coord[3] = {}, w_tot[3] = {}, w_trans[3] = {}, w_rot[3] = {};
            compute_wrench(coordination, test_angles[cfg], w_coord);
            compute_wrench(c.wheel_current, test_angles[cfg], w_tot);
            compute_wrench(translation, test_angles[cfg], w_trans);
            compute_wrench(rotation, test_angles[cfg], w_rot);

            // 协调分量必在瞬间舵角零空间内：合力/力矩全为零
            assert(near(w_coord[0], 0.0f, 1e-2f));
            assert(near(w_coord[1], 0.0f, 1e-2f));
            assert(near(w_coord[2], 0.0f, 1e-2f));
            // 衰减平动绝不改变净偏航力矩
            assert(near(w_trans[2], 0.0f, 1e-2f));
            assert(near(w_rot[2], w_tot[2], 1e-2f));
            assert(near(w_trans[0] + w_rot[0], w_tot[0], 1e-2f));
            assert(near(w_trans[1] + w_rot[1], w_tot[1], 1e-2f));
            assert(near(w_trans[2] + w_rot[2], w_tot[2], 1e-2f));

            // 对称/对齐舵角配置下，旋转分量本身也不产生平动合力
            if (cfg < 4) {
                assert(near(w_rot[0], 0.0f, 1e-2f));
                assert(near(w_rot[1], 0.0f, 1e-2f));
                assert(near(w_trans[0], w_tot[0], 1e-2f));
                assert(near(w_trans[1], w_tot[1], 1e-2f));
            }
        }
    }

    // 9. ApplyAllocationScale 只更新可观测量，不影响无积分增益
    controller.Reset();
    const auto gains_before = controller;
    controller.ApplyAllocationScale(0.35f, 0.80f);
    assert(near(controller.output_scale, 0.35f, 1e-6f));
    for (int i = 0; i < 4; ++i)
        assert(near(controller.wheel_kp[i], gains_before.wheel_kp[i], 1e-6f));

    // 10. 微速死区锁舵角：抗漂移保持、真实位置锁定、0<->2π 过圈连续、单轮 ICR 锁定与解锁再锁
    {
        SwerveForceControl lock_ctrl;
        const float init_angles[4] = {0.4f, -0.7f, 1.2f, -2.1f};
        float live_angles[4] = {0.4f, -0.7f, 1.2f, -2.1f};
        float tgt_ang[4] = {}, tgt_spd[4] = {};

        // 10.1 微速漂移（轮端角速度 < 0.35 rad/s）：四轮均锁定至初始角度且目标轮速清零，不随零漂方向乱转
        const float drift1[3] = {0.009f, -0.007f, 0.01f};
        const float drift2[3] = {-0.006f, 0.010f, -0.02f};
        lock_ctrl.InverseKinematics(drift1, live_angles, tgt_ang, tgt_spd);
        for (int i = 0; i < 4; ++i) {
            assert(lock_ctrl.steer_locked[i]);
            assert(near(tgt_spd[i], 0.0f, 1e-6f));
            assert(near(tgt_ang[i], init_angles[i], 1e-5f));
        }
        // 零速目标下，静止时无电流，滑行时各轮独立制动。
        lock_ctrl.Update(live_angles, tgt_ang, tgt_spd, zero_wheels, out);
        for (float current : out) assert(current == 0.0f);
        const float coasting[4] = {3, -2, 1, -4};
        lock_ctrl.Update(live_angles, tgt_ang, tgt_spd, coasting, out);
        for (int i = 0; i < 4; ++i) assert(out[i] * coasting[i] < 0);

        // 10.2 真实位置锁定：被外力扰动偏离后仍指向锁定瞬间舵角，不发生跟随漂移
        live_angles[0] = 0.48f;
        lock_ctrl.InverseKinematics(drift2, live_angles, tgt_ang, tgt_spd);
        assert(lock_ctrl.steer_locked[0]);
        assert(near(tgt_spd[0], 0.0f, 1e-6f));
        assert(near(tgt_ang[0] - live_angles[0], -0.08f, 1e-5f));

        // 10.3 单圈 0 <-> 2π 过圈连续性：锁定在 0.02 附近，即使受扰越过零点到 2π-0.03，仍只差 +0.05 rad
        lock_ctrl.Reset();
        float seam_angles[4] = {0.02f, 0.0f, 0.0f, 0.0f};
        lock_ctrl.InverseKinematics(drift1, seam_angles, tgt_ang, tgt_spd);
        assert(lock_ctrl.steer_locked[0] && near(tgt_ang[0], 0.02f, 1e-5f));
        seam_angles[0] = 2.0f * kPi - 0.03f;
        lock_ctrl.InverseKinematics(drift2, seam_angles, tgt_ang, tgt_spd);
        assert(lock_ctrl.steer_locked[0]);
        assert(near(tgt_ang[0] - seam_angles[0], 0.05f, 1e-4f));

        // 10.4 绕某轮中心紧弧转弯（ICR 落在 0 号轮附近）：仅 0 号轮进入微速死区锁舵，其余三轮正常解算
        lock_ctrl.Reset();
        const float icr_turn[3] = {
            SwerveForceControl::HALF_WIDTH * 1.0f,
            -SwerveForceControl::HALF_LENGTH * 1.0f + 0.005f,
            1.0f,
        };
        float icr_angles[4] = {0.5f, 0.0f, 0.0f, 0.0f};
        lock_ctrl.InverseKinematics(icr_turn, icr_angles, tgt_ang, tgt_spd);
        assert(lock_ctrl.steer_locked[0] && near(tgt_spd[0], 0.0f, 1e-6f));
        assert(near(tgt_ang[0], 0.5f, 1e-5f));
        for (int i = 1; i < 4; ++i) {
            assert(!lock_ctrl.steer_locked[i]);
            assert(std::fabs(tgt_spd[i]) > 1.0f);
        }

        // 10.5 正常行驶解锁，停下时按当前新舵角重新锁存
        const float drive_left[3] = {0.0f, 1.0f, 0.0f};
        float new_angles[4] = {0.0f, 0.0f, 0.0f, 0.0f};
        lock_ctrl.InverseKinematics(drive_left, new_angles, tgt_ang, tgt_spd);
        for (int i = 0; i < 4; ++i) {
            assert(!lock_ctrl.steer_locked[i]);
            assert(std::fabs(tgt_spd[i]) > 1.0f);
            new_angles[i] = tgt_ang[i];
        }
        lock_ctrl.InverseKinematics(drift1, new_angles, tgt_ang, tgt_spd);
        for (int i = 0; i < 4; ++i) {
            assert(lock_ctrl.steer_locked[i]);
            assert(near(tgt_spd[i], 0.0f, 1e-6f));
            assert(near(tgt_ang[i], new_angles[i], 1e-5f));
        }
    }

    return 0;
}

