/**
 * @file chassis_fsm.hpp
 * @brief 底盘状态机 - 九种拨杆组合直接选择停车、遥控或键鼠
 *
 * 状态切换规则（基于遥控器拨杆 s1/s2）：
 *   - s1=2, s2=2 (或离线) -> STOP
 *   - s1=3, s2=3          -> Ctrl 切换 GYRO_SPIN / MOUSE_ROTATE（键鼠失效时 STOP）
 *   - 其余七种有效组合    -> JOYSTICK_ROTATE
 * FOLLOW_GIMBAL / NOT_FOLLOW 保留，当前拨杆映射不进入这两个模式。
 *
 * 使用方法：
 *   1. 调用 Init() 初始化
 *   2. 调用 StateUpdate(s1, s2, online, keyboard_valid, gyro_ready) 更新状态
 *   3. 调用 Get_wz_cmd(yaw_offset_rad, stick_x, mouse_x, max_wz) 获取角速度
 *   4. 定时调用 TIM_Calculate_PeriodElapsedCallback() 维护计时
 */

#ifndef CHASSIS_FSM_HPP
#define CHASSIS_FSM_HPP

#include "Alg/FSM/alg_fsm.hpp"
#include "Alg/PID/pid.hpp"
#include "main.h"

// 底盘标定与操作配置；切换状态时不重置。PID 参数由各控制环管理。
namespace ChassisConfig
{
    // 四轮顺序：前左(0/ID1)、前右(1/ID2)、后右(2/ID3)、后左(3/ID4)。方向系数只取 +1 或 -1。
    constexpr float steer_direction[4] = {-1, -1, -1, -1};
    constexpr float drive_direction[4] = {1, -1, -1, 1};
    // 物理电机 ID（1~4 对应 3508 的 0x201~0x204 与 6020 的 0x205~0x208）。
    constexpr uint8_t drive_motor_id[4] = {1, 2, 3, 4};
    constexpr uint8_t steer_motor_id[4] = {1, 2, 3, 4};
    constexpr float DEG_TO_RAD = 3.14159265358979323846f / 180.0f; // 角度（°）转弧度的乘数。
    // 轮子朝车体正前方时的 6020 原始编码器角度，rad（逻辑轮序：左前ID1、右前ID2、右后ID3、左后ID4）。
    constexpr float steer_zero_rad[4] = {
        133.989258f * DEG_TO_RAD, // 左前 (ID 1)
        225.615234f * DEG_TO_RAD, // 右前 (ID 2)
        132.802734f * DEG_TO_RAD, // 右后 (ID 3)
        278.481445f * DEG_TO_RAD  // 左后 (ID 4)
    };
    // 完成零位、方向和控制参数标定后才允许开启八电机输出。
    constexpr bool SWERVE_CALIBRATED = true;

    constexpr float CHASSIS_MAX_VX_M_S = 2.5f; // 前后速度上限，m/s
    constexpr float MAX_VY_M_S = 2.5f;          // 左右速度上限，m/s
    constexpr float MAX_WZ_RAD_S = 2.5f;        // 普通转向角速度上限，rad/s
    constexpr float GYRO_SPIN_WZ_RAD_S = 4.0f;  // 自旋角速度，rad/s
    // 图传旋转中心相对底盘中心的位置，mm，前 X、左 Y。
    constexpr float GYRO_CENTER_X_MM = -60.88f; // 图传相对底盘中心的纵向偏移（mm），前正后负，用于补偿横向速度。
    constexpr float GYRO_CENTER_Y_MM = 232.92f; // 图传相对底盘中心的横向偏移（mm），左正右负，用于补偿纵向速度。
    // 键鼠平移启动斜坡：每周期增加的 m/s；1 ms 下对应 8 m/s²。
    constexpr float KEYBOARD_SPEED_RAMP_STEP = 0.008f;
    // 普通键鼠边走边转。轮缘速度为规划参考值，电流只限制优先保留的部分。
    constexpr float MOUSE_TURN_WHEEL_SPEED_M_S = 2.5f;
    constexpr float MOUSE_TURN_PRIORITY_A = 2.5f; // 键鼠平移加转向的单轮偏航优先量上限。
    constexpr float YAW_PRIORITY_A = 1.25f;       // 其余工况的单轮偏航优先量上限，含直行纠偏。
    // 双环 Kp 分两段线性变化：0～10° 从 MIN 到 MID，10～20° 从 MID 到 MAX。
    constexpr float STEER_KP_RANGE_RAD = 10.0f * DEG_TO_RAD; // 舵向角误差达到此值（rad）时，双环 Kp 的第一段插值结束。
    constexpr float STEER_ANGLE_KP_MIN = 16.0f; // 舵向角误差为零时的舵向角度环比例增益。
    constexpr float STEER_ANGLE_KP_MID = 24.0f; // 第一段插值结束时的舵向角度环比例增益。
    constexpr float STEER_ANGLE_KP_MAX = 26.0f; // 达到全量前馈阈值后的舵向角度环比例增益。
    constexpr float STEER_SPEED_KP_MIN = 1.7f; // 舵向角误差为零时的舵向速度环比例增益。
    constexpr float STEER_SPEED_KP_MID = 2.4f; // 第一段插值结束时的舵向速度环比例增益。
    constexpr float STEER_SPEED_KP_MAX = 2.5f; // 达到全量前馈阈值后的舵向速度环比例增益。
    // 大角度增益与速度前馈共用第二段，20° 以上保持全量。
    constexpr float STEER_FF_START_RAD = STEER_KP_RANGE_RAD; // 舵向角误差超过此值（rad）后，开始增加速度前馈和第二段 Kp。
    constexpr float STEER_FF_FULL_RAD = 20.0f * DEG_TO_RAD; // 达到此角误差（rad）后使用全量前馈和最大 Kp，须大于起始阈值。
    constexpr float STEER_FF_V_PER_RAD_S = 0.15f; // V/(rad/s)
    constexpr float STEER_SPEED_RAMP_STEP = 1.0f; // 舵向加速步长，rad/s 每周期，1 ms 时为 1000 rad/s²。
    constexpr int MOUSE_TURN_DEADZONE_COUNTS = 6; // 鼠标 X 死区，含边界
    // 鼠标 X 每 count 对应的旋转角速度，rad/s；当前为 1°/s。
    constexpr float MOUSE_TURN_RAD_S_PER_COUNT = 1.0f * 3.14159265358979323846f / 180.0f;
}

/* 底盘状态枚举 */
enum Enum_Chassis_Mode
{
    CHASSIS_STOP = 0,        // 停止
    CHASSIS_FOLLOW_GIMBAL,   // 跟随云台
    CHASSIS_NOT_FOLLOW,      // 不跟随云台（独立运动）
    CHASSIS_JOYSTICK_ROTATE, // 右摇杆直接控制旋转
    CHASSIS_MOUSE_ROTATE,    // 鼠标 X 直接控制旋转
    CHASSIS_GYRO_SPIN,       // 偏轴自旋
    CHASSIS_MODE_COUNT       // 状态总数
};

/**
 * @brief 底盘状态机，继承自 Class_FSM
 */
class Chassis_FSM : public Class_FSM
{
public:
    /**
     * @brief 初始化状态机，默认进入 STOP 状态
     */
    void Init();

    /**
     * @brief 根据遥控器拨杆状态更新底盘模式
     * @param s1  左拨杆值 (1/2/3)
     * @param s2  右拨杆值 (1/2/3)
     * @param equipment_online  遥控器/云台是否在线
     */
    // 双中时键盘失效则停车；图传舵机到达 90° 且 Yaw 就绪才允许自旋。
    void StateUpdate(uint8_t s1, uint8_t s2, bool equipment_online,
                     bool keyboard_valid, bool gyro_ready = false,
                     bool ctrl_pressed = false);

    /**
     * @brief 获取当前底盘模式
     */
    inline Enum_Chassis_Mode Get_Mode();

    /**
     * @brief 获取当前模式下的旋转角速度指令 wz_cmd
     * @param yaw_offset_rad  云台与底盘的偏航角差（弧度）
     * @return float  旋转角速度指令
     *
     * FOLLOW_GIMBAL 模式下返回 PID 跟随输出；
     * JOYSTICK_ROTATE / MOUSE_ROTATE 分别返回摇杆 / 鼠标角速度；
     * GYRO_SPIN 返回固定自旋角速度；
     * STOP / NOT_FOLLOW 返回 0。
     */
    // 原始操作量统一在状态机内换算；任务保留车体目标的统一限幅。
    // 普通键鼠模式下，右键按住时鼠标X交给云台Yaw，底盘旋转目标为0；不影响小陀螺。
    float Get_wz_cmd(float yaw_offset_rad, float right_stick_x,
                     int16_t mouse_x, float max_wz_rad_s, bool yaw_mouse_active = false);

    // 任务读取当前模式的角速度上限，普通转向保持原有限幅。
    float Get_wz_limit(float normal_max_wz_rad_s) const;
    void Apply_Gyro_Offset(float target[3]) const;

    // 保留原跟随 PID 接口，当前 Z 键跟随停用。
    float Get_follow_wz_cmd(float yaw_offset_rad);

    /**
     * @brief 定时器回调，驱动内部计时
     */
    void TIM_Calculate_PeriodElapsedCallback();

    /**
     * @brief 获取跟随 PID 实例引用（便于外部调参）
     */
    ALG::PID::PID& Get_Follow_PID() { return follow_pid; }

    // 跟随模式最大旋转角速度 (rad/s)，放 public 便于 Keil 实时调试
    float max_follow_speed = 4.0f;

private:
    Enum_Chassis_Mode current_mode = CHASSIS_STOP;
    bool ctrl_was_pressed = false;
    bool was_keymouse = false;
    bool gyro_requested = false;
    // 跟随 PID，复用 ALG::PID::PID 库
    // 参数: kp, ki, kd, max_out, integral_limit, integral_separation
    ALG::PID::PID follow_pid;

    // 死区阈值（弧度）
    static constexpr float DEADZONE = 0.030f; // 仅用于云台跟随，偏航误差绝对值小于该值（rad）时输出零角速度。

public:
    Chassis_FSM(float kp = 0.0f, float ki = 0.0f, float kd = 0.0f,
                float max_out = 100.0f, float integral_limit = 25.0f, float integral_sep = 2.5f)
        : follow_pid(kp, ki, kd, max_out, integral_limit, integral_sep) {}
};

/* ---- 内联实现 ---- */

inline Enum_Chassis_Mode Chassis_FSM::Get_Mode()
{
    return current_mode;
}

#endif // CHASSIS_FSM_HPP
