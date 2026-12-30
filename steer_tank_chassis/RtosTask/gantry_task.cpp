#include "gantry_task.hpp"
#include "watchdog_heartbeat.h"
#include "FreeRTOS.h"
#include "task.h"
#include "cmsis_os.h"
#include "remote_task.hpp"

#include "../fsm/gantry_fsm.hpp"
#include "../user/core/BSP/switch/switch.hpp"
#include "../user/core/Alg/PID/pid.hpp"
#include "can_send_task.hpp"
#include <algorithm>
#include <cmath>

// FDCAN2：2006 物理 ID 1~4，反馈 ID 0x201~0x204，控制帧 0x200；减速比 36.0。
const uint8_t gantry_2006_motor_idxs[4] = {1, 2, 3, 4};
BSP::Motor::Dji::GM2006<4> gantry_2006_motor(
    0x200, gantry_2006_motor_idxs, 0x200, HAL::FDCAN::FdcanDeviceId::HAL_Fdcan2, 36.0);

// FDCAN2：3508 物理 ID 5、6，反馈 ID 0x205、0x206。
// 0x1FF 命令帧内槽位 1、2 对应物理 ID 5、6；setCAN() 传槽位 1、2。
// 最后一个参数 19.2 为电机减速比（转子转数/输出轴转数），须与实物匹配；累计角度/速度已换算为输出轴单位。
const uint8_t gantry_3508_motor_idxs[2] = {5, 6};
BSP::Motor::Dji::GM3508<2> gantry_3508_motor(
    0x200, gantry_3508_motor_idxs, 0x1FF, HAL::FDCAN::FdcanDeviceId::HAL_Fdcan2, 19.2);

GantryFSM gantry_fsm(GantryTuning::SPEED_RPM,
                     GantryTuning::MOTOR_DIRECTION[0],
                     GantryTuning::MOTOR_DIRECTION[1],
                     GantryTuning::M3508_SYNC_KP);
GantryFSM gantry_2006_cv_fsm(GantryTuning::M2006_CV_SPEED_RPM,
                             GantryTuning::M2006_CV_MOTOR_DIRECTION[0],
                             GantryTuning::M2006_CV_MOTOR_DIRECTION[1],
                             GantryTuning::M2006_CV_SYNC_KP);
GantryFSM gantry_2006_fg_fsm(GantryTuning::M2006_FG_SPEED_RPM,
                             GantryTuning::M2006_FG_MOTOR_DIRECTION[0],
                             GantryTuning::M2006_FG_MOTOR_DIRECTION[1],
                             GantryTuning::M2006_FG_SYNC_KP);
// 速度误差为输出轴 rpm，输出为 C620 电流指令；PID 参数需按实际负载整定。
ALG::PID::PID speed_pid[2] = {
    {220.0f, 2.0f, 0.0f, 16384.0f, 400.0f, 0.0f},
    {220.0f, 2.0f, 0.0f, 16384.0f, 400.0f, 0.0f}
};
// 2006 速度误差为输出轴 rpm，输出为 C610 电流指令（±10000 满量程）；初始增益与 3508 一致。
ALG::PID::PID speed_pid_2006_cv[2] = {
    {170.0f, 1.0f, 0.0f, 10000.0f, 400.0f, 0.0f},
    {170.0f, 1.0f, 0.0f, 10000.0f, 400.0f, 0.0f}
};
ALG::PID::PID speed_pid_2006_fg[2] = {
    {170.0f, 1.0f, 0.0f, 10000.0f, 400.0f, 0.0f},
    {170.0f, 1.0f, 0.0f, 10000.0f, 400.0f, 0.0f}
};

namespace
{
void UpdateGantry2006Pair(GantryFSM& fsm,
                          ALG::PID::PID* pair_pid,
                          uint8_t first_channel,
                          bool forward_cmd,
                          bool reverse_cmd,
                          bool fast,
                          bool control_allowed)
{
    const auto previous_state = fsm.GetState();
    taskENTER_CRITICAL();
    const float angle0_deg = gantry_2006_motor.getAddAngleDeg(first_channel);
    const float angle1_deg = gantry_2006_motor.getAddAngleDeg(first_channel + 1);
    taskEXIT_CRITICAL();
    fsm.Update(forward_cmd, reverse_cmd, control_allowed, angle0_deg, angle1_deg, fast);
    for (uint8_t i = 0; i < 2; ++i)
    {
        const uint8_t channel = static_cast<uint8_t>(first_channel + i);
        float output = 0.0f;
        if (!control_allowed)
        {
            pair_pid[i].reset();
        }
        else
        {
            // 松键后以零速闭环制动，进入 Stop 时清除运动阶段的积分。
            if (fsm.GetState() == GantryFSM::State::Stop &&
                previous_state != GantryFSM::State::Stop)
            {
                pair_pid[i].reset();
            }
            output = pair_pid[i].UpDate(fsm.TargetSpeed(i),
                                        gantry_2006_motor.getVelocityRpm(channel));
        }
        gantry_2006_motor.setCAN(static_cast<int16_t>(output), channel);
    }
}
} // namespace


extern "C" void gantry_task(void *argument)
{
    (void)argument;
    while (!gantry_fdcan_ready)
    {
        Watchdog_RecordHeartbeat(WATCHDOG_TASK_GANTRY);
        osDelay(2);
    }
    for (;;)
    {
        const ControlInputSnapshot input = GetControlInputSnapshot();
        taskENTER_CRITICAL();
        const auto command = gantry_command;
        const uint32_t now_tick = HAL_GetTick();
        taskEXIT_CRITICAL();
        const bool online1 = gantry_3508_motor.isConnected(1, 5);
        const bool online2 = gantry_3508_motor.isConnected(2, 6);
        // 双下断流，双中按键控制，其余在线挡位忽略按键并保持零速闭环。
        const bool keyboard_mode = input.s1 == 3U && input.s2 == 3U;
        const bool double_down = input.s1 == 2U && input.s2 == 2U;
        const bool base_allowed = input.keyboard_online && !double_down &&
                                  (!keyboard_mode || IsGantryCommandFresh(command, now_tick));
        const bool control_allowed = base_allowed && online1 && online2;
        const auto previous_state = gantry_fsm.GetState();
        taskENTER_CRITICAL();
        const float angle0_deg = gantry_3508_motor.getAddAngleDeg(1);
        const float angle1_deg = gantry_3508_motor.getAddAngleDeg(2);
        taskEXIT_CRITICAL();
        gantry_fsm.Update(keyboard_mode && command.forward, keyboard_mode && command.reverse,
                          control_allowed, angle0_deg, angle1_deg, command.fast);
        for (uint8_t i = 0; i < 2; ++i)
        {
            float output = 0.0f;
            if (!control_allowed)
                speed_pid[i].reset();
            else
            {
                // 松键后以零速闭环制动，进入 Stop 时清除运动阶段的积分。
                if (gantry_fsm.GetState() == GantryFSM::State::Stop &&
                    previous_state != GantryFSM::State::Stop)
                    speed_pid[i].reset();
                output = speed_pid[i].UpDate(gantry_fsm.TargetSpeed(i),
                                             gantry_3508_motor.getVelocityRpm(i + 1));
            }
            gantry_3508_motor.setCAN(static_cast<int16_t>(output), i + 1);
        }
        gantry_3508_motor.sendCAN();

        bool online_2006[4] = {};
        for (uint8_t i = 0; i < 4; ++i)
        {
            online_2006[i] = gantry_2006_motor.isConnected(i + 1, i + 1);
        }
        UpdateGantry2006Pair(gantry_2006_cv_fsm, speed_pid_2006_cv, 1,
                             keyboard_mode && command.m2006_cv_forward,
                             keyboard_mode && command.m2006_cv_reverse, command.fast,
                             base_allowed && online_2006[0] && online_2006[1]);
        UpdateGantry2006Pair(gantry_2006_fg_fsm, speed_pid_2006_fg, 3,
                             keyboard_mode && command.m2006_fg_forward,
                             keyboard_mode && command.m2006_fg_reverse, command.fast,
                             base_allowed && online_2006[2] && online_2006[3]);
        gantry_2006_motor.sendCAN();

        //vofa_send(gantry_2006_cv_fsm.TargetSpeed(0), gantry_2006_motor.getVelocityRpm(1),
                  //gantry_2006_cv_fsm.TargetSpeed(1), gantry_2006_motor.getVelocityRpm(2),
                  //0, 0);

        Watchdog_RecordHeartbeat(WATCHDOG_TASK_GANTRY);
        osDelay(2);
    }
}
