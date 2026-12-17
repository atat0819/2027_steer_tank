#include "transfer_image_task.hpp"
#include "watchdog_heartbeat.h"
#include "remote_task.hpp"
#include "can_send_task.hpp"
#include "../fsm/motor_recovery_fsm.hpp"
#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "../user/core/HAL/UART/uart_hal.hpp"
#include "../user/core/Alg/PID/pid.hpp"
#include <cmath>

BSP::SERVO::FashionStarServo servo(
    HAL::UART::get_uart_bus_instance().get_uart10(), 1); // UART10，230400，舵机ID 1。
Class_Transfer_Image_FSM transfer_image_fsm;

// 参数顺序：Kp、Ki、Kd、输出上限、积分上限、积分分离阈值。
// 角度环：输入rad，输出rad/s；尚未标定，增益保持0。
ALG::PID::PID image_yaw_angle_pid = {
    0.0f, 0.0f, 0.0f, 4.0f, 0.0f, 0.0f
};
// 速度环：输入rad/s，输出N·m；输出上限不得超过H3510协议范围0.454 N·m。
ALG::PID::PID image_yaw_speed_pid = {
    0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f
};
Class_Image_Yaw_FSM image_yaw_fsm;

float servo_angle_deg = 0.0f;
// FDCAN3，反馈 CAN ID 0x1A，控制 CAN ID 0x0A；对象内逻辑槽位为1。
BSP::Motor::DM::H3510<1> dm3510_motor(
    0, {0x1A}, {0x0A}, HAL::FDCAN::FdcanDeviceId::HAL_Fdcan3);

namespace {
ImageYawFeedback image_yaw_feedback;

}

ImageYawFeedback GetImageYawFeedback()
{
    taskENTER_CRITICAL();
    ImageYawFeedback result = image_yaw_feedback;
    taskEXIT_CRITICAL();
    if (HAL_GetTick() - result.tick > 30U) result.ready = false;
    return result;
}

extern "C" void transfer_image_task(void *argument)
{
    (void)argument;

    transfer_image_fsm.Init();
    uint32_t servo_query_tick = HAL_GetTick();
    image_yaw_fsm.Init(HAL_GetTick());
    const bool yaw_calibrated = ImageYawConfig::CALIBRATED;
    Enum_Image_Yaw_State last_yaw_state = IMAGE_YAW_DISABLED;
    MotorRecoveryFSM image_yaw_recovery;
    using Remote = BSP::REMOTE_CONTROL::RemoteController;

    for (;;)
    {
        // 图传舵机：状态机提供判断接口，任务根据状态执行驱动调用。
        const ControlInputSnapshot input = GetControlInputSnapshot();
        const uint32_t now = HAL_GetTick();
        const bool valid_switches = input.s1 >= Remote::UP && input.s1 <= Remote::MIDDLE &&
                                    input.s2 >= Remote::UP && input.s2 <= Remote::MIDDLE;
        const bool double_down = input.s1 == Remote::DOWN && input.s2 == Remote::DOWN;
        const bool is_keymouse = input.s1 == Remote::MIDDLE && input.s2 == Remote::MIDDLE;
        const bool servo_feedback_valid = servo.GetAngle(servo_angle_deg);
        transfer_image_fsm.Update(input.keyboard_online && valid_switches && !double_down,
                                  is_keymouse, (input.keyboard & Remote::KEY_B) != 0,
                                  servo_feedback_valid, servo_angle_deg, chassis_gyro_active);

        const bool command_pending = transfer_image_fsm.Need_Send_Command(now);
        if (command_pending)
        {
            bool sent = false;
            if (!transfer_image_fsm.Is_Enabled())
            {
                sent = servo.Release();
            }
            else
            {
                sent = servo.SetAngle(transfer_image_fsm.Get_Target_Angle(),
                                      Class_Transfer_Image_FSM::MOVE_TIME_MS);
            }
            if (sent)
            {
                transfer_image_fsm.Mark_Command_Sent(now);
            }
        }
        else if (now - servo_query_tick >= 20U)
        {
            servo_query_tick = now;
            servo.RequestAngle();
        }

        // DM3510 Yaw：状态机提供目标，任务自行计算角度环、速度环和最终力矩。
        const bool motor_control_allowed = input.keyboard_online && valid_switches && !double_down;
        const float max_speed = image_yaw_angle_pid.getMax();
        const float torque_limit = image_yaw_speed_pid.getMax();
        const bool configured = yaw_calibrated && image_yaw_angle_pid.getKp() > 0 &&
            image_yaw_speed_pid.getKp() > 0 && max_speed > 0 &&
            torque_limit > 0 && torque_limit <= 0.454f;
        ImageYawInput yaw_input;
        yaw_input.enabled = motor_control_allowed && configured;
        yaw_input.max_speed_rad_s = max_speed;
        yaw_input.gyro = chassis_gyro_active;
        yaw_input.mouse_x = input.mouse_x;
        yaw_input.tick = now;
        uint8_t drive_status;
        taskENTER_CRITICAL();
        drive_status = dm3510_motor.getDriveStatus(1);
        yaw_input.motor_enabled = drive_status == 1U;
        yaw_input.motor_angle_rad = dm3510_motor.getAngleRad(1);
        yaw_input.motor_speed_rad_s = dm3510_motor.getVelocityRads(1);
        yaw_input.imu_online = imu.isConnected();
        yaw_input.world_yaw_rad = imu.GetAngle(2) * 0.01745329252f;
        yaw_input.world_speed_rad_s = imu.GetGyro(2) * 0.01745329252f;
        taskEXIT_CRITICAL();
        image_yaw_fsm.Update(yaw_input);
        taskENTER_CRITICAL();
        image_yaw_feedback = {image_yaw_fsm.Get_Relative_Angle(), image_yaw_fsm.Is_Ready(), now};
        taskEXIT_CRITICAL();
        const auto yaw_state = image_yaw_fsm.Get_State();
        if (yaw_state != last_yaw_state || yaw_state == IMAGE_YAW_DISABLED)
        {
            image_yaw_angle_pid.reset();
            image_yaw_speed_pid.reset();
        }
        last_yaw_state = yaw_state;
        float torque_command = 0.0f;
        if (image_yaw_fsm.Is_Target_Valid())
        {
            const bool world = yaw_state == IMAGE_YAW_WORLD_CONTROL;
            const float angle_feedback = world ? yaw_input.world_yaw_rad : image_yaw_fsm.Get_Relative_Angle();
            const float speed_feedback = world ? yaw_input.world_speed_rad_s :
                ImageYawConfig::ENCODER_DIRECTION * yaw_input.motor_speed_rad_s;
            const float angle_error = std::remainder(image_yaw_fsm.Get_Target_Angle() - angle_feedback,
                                                     6.28318530718f);
            const float speed_target = image_yaw_angle_pid.UpDate(angle_error, 0.0f);
            const float torque = image_yaw_speed_pid.UpDate(speed_target, speed_feedback);
            torque_command = torque * (world ? ImageYawConfig::TORQUE_DIRECTION : ImageYawConfig::ENCODER_DIRECTION);
        }
        // 驱动使能只由遥控安全门和新鲜驱动状态决定，独立于闭环标定。
        const auto request = image_yaw_recovery.Update(motor_control_allowed, drive_status, now);
        if (request == MotorRecoveryFSM::Request::Off)
            dm3510_motor.Off(1, BSP::Motor::DM::MIT);
        else if (request == MotorRecoveryFSM::Request::On)
            dm3510_motor.On(1, BSP::Motor::DM::MIT);
        else if (motor_control_allowed)
            // 未知/故障状态只发送零力矩以获取反馈，不盲目On；未标定时任务输出0。
            dm3510_motor.ctrl_Mit(1, 0, 0, 0, 0,
                                 drive_status == 1U ? torque_command : 0.0f);

        Watchdog_RecordHeartbeat(WATCHDOG_TASK_TRANSFER_IMAGE);
        osDelay(5);
    }
}
