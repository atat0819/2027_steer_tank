#ifndef TRANSFER_IMAGE_FSM_HPP
#define TRANSFER_IMAGE_FSM_HPP

#include "../user/core/Alg/FSM/alg_fsm.hpp"

enum Enum_Transfer_Image_Status
{
    TRANSFER_IMAGE_DISABLED = 0,
    TRANSFER_IMAGE_HOME_HOLD,
    TRANSFER_IMAGE_MOVING_TO_TARGET,
    TRANSFER_IMAGE_TARGET_HOLD,
    TRANSFER_IMAGE_RETURNING_HOME,
    TRANSFER_IMAGE_STATUS_COUNT
};

class Class_Transfer_Image_FSM : public Class_FSM
{
public:
    static constexpr float HOME_ANGLE_DEG = 0.0f; // 回收位置（°）。首次使能、退出键鼠模式或按 B 收回时使用。
    static constexpr float TARGET_ANGLE_DEG = 120.0f; // 展开位置（°）。双中挡按 B 请求展开，自旋期间忽略 B。
    // PWM 写入成功后的预计到位时间，无实际角度反馈。
    static constexpr uint16_t MOVE_TIME_MS = 1000; // 展开和回收共用的等待时间（ms）。到期后按目标位置保持，展开到期才允许申请自旋。

    void Init();
    // enabled由任务层的有效输入、双下和现有看门狗解锁状态决定。
    void Update(bool enabled, bool is_keymouse, bool b_pressed,
                uint32_t now, bool gyro_active = false);
    bool Is_Enabled() const { return Now_Status_Serial != TRANSFER_IMAGE_DISABLED; }
    float Get_Target_Angle() const { return target_requested_ ? TARGET_ANGLE_DEG : HOME_ANGLE_DEG; }
    uint8_t Get_State() const { return Now_Status_Serial; }

    // 判断是否有待发指令；任务在驱动发送成功后调用Mark_Command_Sent。
    bool Need_Send_Command() const;
    void Mark_Command_Sent(uint32_t now);

private:
    bool target_requested_ = false;
    bool was_keymouse_ = false;
    bool b_was_pressed_ = false;
    bool command_sent_ = false;
    uint32_t last_command_tick_ = 0;
};

#endif // TRANSFER_IMAGE_FSM_HPP
