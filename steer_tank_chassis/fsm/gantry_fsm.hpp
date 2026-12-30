#ifndef GANTRY_FSM_HPP
#define GANTRY_FSM_HPP

#include <cstdint>

namespace GantryTuning
{
constexpr float FINE_SPEED_RATIO = 0.2f; // 三组单键细调速度相对 Shift 快速挡的比例。
// 目标速度为 3508 减速箱输出轴 rpm；方向系数只填 +1 或 -1。
constexpr float SPEED_RPM = 360.0f; // Z/X 组同步纠偏前的输出轴基础转速（rpm）。
constexpr float MOTOR_DIRECTION[2] = {1.0f, 1.0f}; // Z/X 组两个电机的方向系数，按 Z 时采用该符号，按 X 时取反。
// 目标速度为 2006 减速箱输出轴 rpm；方向系数只填 +1 或 -1。
constexpr float M2006_CV_SPEED_RPM = 80.0f; // C/V 组同步纠偏前的输出轴基础转速（rpm）。
constexpr float M2006_CV_MOTOR_DIRECTION[2] = {-1.0f, 1.0f}; // C/V 组两个电机的方向系数，按 C 时采用该符号，按 V 时取反。
constexpr float M2006_FG_SPEED_RPM = 55.0f; // F/G 组同步纠偏前的输出轴基础转速（rpm）。
constexpr float M2006_FG_MOTOR_DIRECTION[2] = {-1.0f, 1.0f}; // F/G 组两个电机的方向系数，按 F 时采用该符号，按 G 时取反。
// 三组独立整定，单位 rpm/输出轴角度(deg)；填 0 可关闭对应组纠偏。
constexpr float M3508_SYNC_KP = 7.0f; // Z/X 组每超出死区 1° 对应的转速修正量（rpm）。
constexpr float M2006_CV_SYNC_KP = 8.0f; // C/V 组每超出死区 1° 对应的转速修正量（rpm）。
constexpr float M2006_FG_SYNC_KP = 7.0f; // F/G 组每超出死区 1° 对应的转速修正量（rpm）。
// 只纠正超出死区的角差；最大修正量为当前挡位基础速度的 25%，不会反转。
constexpr float SYNC_DEADZONE_DEG = 3.0f; // 两侧输出轴行程角差的死区（°），仅超出部分参与纠偏。
constexpr float SYNC_MAX_SPEED_RATIO = 0.25f; // 单侧修正转速上限占基础转速的比例，0.2 表示 20%。
}

// 由底盘任务发布，龙门架任务复制后使用；tick 为发布时的毫秒时间。
struct GantryCommand
{
    bool forward = false;
    bool reverse = false;
    bool valid = false;
    uint32_t tick = 0U;
    bool m2006_cv_forward = false;
    bool m2006_cv_reverse = false;
    bool m2006_fg_forward = false;
    bool m2006_fg_reverse = false;
    bool fast = false;
};

inline bool IsGantryCommandFresh(const GantryCommand& command, uint32_t now_tick)
{
    return command.valid && now_tick - command.tick < 100U;
}

class GantryFSM
{
public:
    enum class State : uint8_t { Stop, Forward, Reverse };

    constexpr GantryFSM(float speed_rpm = GantryTuning::SPEED_RPM,
                        float dir0 = GantryTuning::MOTOR_DIRECTION[0],
                        float dir1 = GantryTuning::MOTOR_DIRECTION[1],
                        float sync_kp = GantryTuning::M3508_SYNC_KP)
        : fast_speed_rpm_(speed_rpm), motor_direction_{dir0, dir1}, sync_kp_(sync_kp)
    {
    }

    void Update(bool z, bool x, bool enabled, float angle0_deg, float angle1_deg, bool fast = true);
    State GetState() const { return state_; }
    float TargetSpeed(uint8_t index) const;
private:
    float fast_speed_rpm_;
    float speed_rpm_ = 0.0f;
    float motor_direction_[2];
    float sync_kp_;
    // 首次允许控制时以当前两侧为相对起点，需保证机构大致齐平；启停/换向保留。
    float sync_origin_deg_[2] = {};
    bool sync_origin_recorded_ = false;
    float sync_correction_rpm_ = 0.0f;
    State state_ = State::Stop;
};

#endif
