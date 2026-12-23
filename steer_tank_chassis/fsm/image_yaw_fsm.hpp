#ifndef IMAGE_YAW_FSM_HPP
#define IMAGE_YAW_FSM_HPP

#include "../user/core/Alg/FSM/alg_fsm.hpp"
#include <cstdint>

namespace ImageYawConfig
{
    // 尚未实机标定：确认零偏、两个方向系数、增益和力矩上限后才可开启。
    constexpr bool CALIBRATED = false; // 为 false 时禁用图传 Yaw 控制，小陀螺也无法就绪。
    constexpr float HOME_RAD = 0.0f; // 图传朝向车头时的电机编码器角度（rad），用于计算相对车体的偏航角。
    constexpr float ENCODER_DIRECTION = 1.0f; // 编码器正转到图传相对车体左转的符号。
    constexpr float TORQUE_DIRECTION = 1.0f;  // 正力矩到HI12正Yaw的符号。
    constexpr float MOUSE_RAD_S_PER_COUNT = -0.01745329252f; // 自旋时鼠标 X 每计数对应的目标角速度（rad/s），负值反向。
}

enum Enum_Image_Yaw_State
{
    IMAGE_YAW_DISABLED = 0,
    IMAGE_YAW_HOME_HOLD,
    IMAGE_YAW_WORLD_CONTROL,
    IMAGE_YAW_STATE_COUNT
};

// 角度/角速度统一使用rad、rad/s；motor_enabled须包含反馈新鲜度检查。
struct ImageYawInput
{
    bool enabled = false; // 任务已检查标定参数和遥控安全门。
    bool gyro = false; // 底盘正在自旋时切换到世界坐标系控制。
    bool motor_enabled = false; // Yaw 电机驱动反馈为已使能。
    bool imu_online = false; // HI12 在线标志，世界坐标系控制需要有效姿态反馈。
    float motor_angle_rad = 0; // 电机编码器原始角度（rad），尚未扣除 HOME_RAD。
    float motor_speed_rad_s = 0; // 电机相对车体的角速度（rad/s）。
    float world_yaw_rad = 0; // HI12 测得的图传世界偏航角（rad）。
    float world_speed_rad_s = 0; // HI12 测得的图传绕 Z 轴角速度（rad/s）。
    float max_speed_rad_s = 0; // 任务传入的鼠标目标角速度上限。
    int16_t mouse_x = 0; // 鼠标水平输入计数，用于调整世界偏航目标。
    uint32_t tick = 0; // 当前系统时间（ms），用于计算目标角度的积分时间。
};

class Class_Image_Yaw_FSM : public Class_FSM
{
public:
    void Init(uint32_t now);
    void Update(const ImageYawInput &input);
    Enum_Image_Yaw_State Get_State() const { return static_cast<Enum_Image_Yaw_State>(Now_Status_Serial); }
    // 此处状态只管理运动闭环；驱动On/Off由MotorRecoveryFSM管理。
    bool Is_Ready() const { return ready_; }
    float Get_Relative_Angle() const { return relative_rad_; }
    bool Is_Target_Valid() const { return Get_State() != IMAGE_YAW_DISABLED; }
    // HOME_HOLD：相对车头的目标角0；WORLD_CONTROL：HI12世界航向目标，均为rad。
    float Get_Target_Angle() const { return target_angle_rad_; }

private:
    bool ready_ = false;
    float relative_rad_ = 0;
    float target_angle_rad_ = 0;
    uint32_t control_tick_ = 0;
};

#endif
