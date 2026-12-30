#include "gimbal_task.hpp"
#include "watchdog_heartbeat.h"
#include "FreeRTOS.h"
#include "queue.h"
#include "cmsis_os.h"
#include "main.h"
#include "remote_control_task.hpp"
#include "../communication_between_boards/input_dispatcher.hpp"
#include "../communication_between_boards/boards_communication_uart_485.hpp"
#include "../communication_between_boards/vision_target.hpp"
#include "../user/core/Alg/fire_control/single_shot_heat_limiter.hpp"
#include "../user/core/Alg/fire_control/friction_shot_detector.hpp"

const uint8_t feeder_motor_idxs[1] = {1};
BSP::Motor::Dji::GM3508<1> feeder_motor(0x200, feeder_motor_idxs, 0x200, HAL::FDCAN::FdcanDeviceId::HAL_Fdcan3);

const uint8_t friction_motor_idxs[3] = {2, 3, 4}; // 左轮 ID2、右轮 ID3、下轮 ID4
BSP::Motor::Dji::GM3508<3> friction_motor(0x200, friction_motor_idxs, 0x200, HAL::FDCAN::FdcanDeviceId::HAL_Fdcan2);

using Remote = BSP::REMOTE_CONTROL::RemoteController;

DJI3508_State_t dji3508_state[4];

float feeder_target_angle = 0.0f;
float feeder_current_angle = 0.0f;
float feeder_speed = 0.0f;
float feeder_iq = 0.0f;
float feeder_target_speed = 0.0f;
float feeder_out = 0.0f;

float friction_current_speed_left = 0.0f;
float friction_current_speed_right = 0.0f;
float friction_current_speed_bottom = 0.0f;

float left_out = 0.0f;
float right_out = 0.0f;
float bottom_out = 0.0f;

void DJI3508_feedback();
static float Brake_Friction_To_Stop(float speed);

Class_Feeder_FSM feeder_fsm;
Class_Friction_FSM friction_fsm;
ALG::FireControl::SingleShotHeatLimiter single_shot_heat_limiter;
ALG::FireControl::FrictionShotDetector friction_shot_detector;

ALG::PID::PID feeder_angle_pid(4.0f, 0.0f, 1.3f, 10000.0f, 1000.0f, 100.0f);
ALG::PID::PID feeder_speed_pid(4.0f, 0.01f, 0.6f, 16384.0f, 1000.0f, 100.0f);
ALG::PID::PID feeder_angle_pid_speed(2.5f, 0.00f, 0.0f, 5000.0f, 1000.0f, 100.0f);
ALG::PID::PID feeder_stop_pid(0.0f, 0.00f, 0.0f, 20000.0f, 1000.0f, 100.0f);

ALG::PID::PID feeder_speed_pid_speed(1.0f, 0.00f, 0.0f, 5000.0f, 1000.0f, 100.0f);
// 500 Hz (2 ms) 等效积分参数：原 200 Hz 下为 Ki=0.13, integral_limit=1000
ALG::PID::PID left_friction_pid(37.0f, 0.052f, 0.0f, 16384.0f, 2500.0f, 100.0f);
ALG::PID::PID right_friction_pid(37.0f, 0.052f, 0.0f, 16384.0f, 2500.0f, 100.0f);
ALG::PID::PID bottom_friction_pid(37.0f, 0.052f, 0.0f, 16384.0f, 2500.0f, 100.0f);

static constexpr float FRICTION_STOP_DEADBAND_RPM = 80.0f;
static constexpr float FRICTION_BRAKE_KP = 6.0f;
static constexpr float FRICTION_BRAKE_MAX_OUTPUT = 6000.0f;
static constexpr float FRICTION_REVERSE_BRAKE_LIMIT = 2500.0f;
static constexpr float FEEDER_STATIC_FF_OUTPUT = 3200.0f;
static constexpr float FEEDER_FF_MIN_ERROR_DEG = 275.0f;
static constexpr float FEEDER_FF_MAX_SPEED_RPM = 500.0f;
static constexpr float FEEDER_SINGLE_OUTPUT_LIMIT = 16384.0f;

float leijia = 0;

extern "C" void gimbal_task(void *argument)
{
    feeder_fsm.Init();
    friction_fsm.Init();
    single_shot_heat_limiter.Init();

    for(;;)
    {

uint8_t force_stop = 0;

 DJI3508_feedback();

RemoteData_t remote_snapshot{};
bool is_keymouse = false;
bool friction_on = false;
bool fire_triggered = false;
bool keymouse_vision_mode = false;
bool heat_limit_bypassed = false;
float scroll_value = 0.0f;
BSP::Vision::VisionTarget::Snapshot vision_snapshot{};
taskENTER_CRITICAL();
remote_snapshot = RemoteData;
is_keymouse = (input_dispatcher.GetSource() == InputSource::KeyMouse);
friction_on = input_dispatcher.IsFrictionOn();
fire_triggered = input_dispatcher.IsFireTriggered();
keymouse_vision_mode = input_dispatcher.IsVisionMode();
heat_limit_bypassed = input_dispatcher.IsHeatLimitBypassed();
scroll_value = remoteController.get_scroll_();
vision_snapshot = vision_target.GetSnapshot();
taskEXIT_CRITICAL();

const uint32_t now_tick_ms = HAL_GetTick();
Gimbal485RefereeData refree;
Gimbal485_GetRefereeData(refree);
single_shot_heat_limiter.UpdateJudgeData(
    (refree.referee_online && refree.age_ms < 100U),
    refree.received,
    refree.cooling_value,
    refree.heat_limit,
    refree.heat_42mm,
    now_tick_ms);

const bool remote_online = Gimbal485_RemoteOnline();
const bool vision_mode =
    remote_online && !g_watchdog_rearm_required &&
    (is_keymouse
         ? keymouse_vision_mode
         : (remote_snapshot.s1 == Remote::UP && remote_snapshot.s2 == Remote::UP));
const bool vision_fire = vision_mode && vision_snapshot.IsFireCommand();

Struct_Feeder_Input feeder_input = {};
feeder_input.s1             = remote_snapshot.s1;
feeder_input.s2             = remote_snapshot.s2;
feeder_input.friction_on    = friction_on;
feeder_input.fire_triggered = fire_triggered;
feeder_input.vision_mode    = vision_mode;
feeder_input.vision_fire    = vision_fire;
feeder_input.scroll_value   = scroll_value;
feeder_input.is_keymouse    = is_keymouse;
feeder_input.single_shot_allowed =
    single_shot_heat_limiter.CanStartShot(heat_limit_bypassed);

Struct_Friction_Input friction_input = {};
friction_input.s1          = remote_snapshot.s1;
friction_input.s2          = remote_snapshot.s2;
friction_input.friction_on = friction_on;
friction_input.is_keymouse = is_keymouse;

if (g_watchdog_rearm_required)
{
    feeder_input = {};
    feeder_input.s1 = feeder_input.s2 = Remote::DOWN;
    friction_input = {};
    friction_input.s1 = friction_input.s2 = Remote::DOWN;
}

force_stop = 0;
if (!Gimbal485_RemoteOnline() || g_watchdog_rearm_required)
{
    force_stop = 1;
}
else if (!is_keymouse)
{
    if ((remote_snapshot.s1 == Remote::DOWN   && remote_snapshot.s2 == Remote::DOWN)   ||
        (remote_snapshot.s1 == Remote::DOWN   && remote_snapshot.s2 == Remote::MIDDLE) ||
        (remote_snapshot.s1 == Remote::MIDDLE && remote_snapshot.s2 == Remote::DOWN)   ||
        (remote_snapshot.s1 == Remote::MIDDLE && remote_snapshot.s2 == Remote::UP)     ||
        (remote_snapshot.s1 == Remote::MIDDLE && remote_snapshot.s2 == Remote::MIDDLE))
    {
        force_stop = 1;
    }
}
else
{
    if (!friction_on)
    {
        force_stop = 1;
    }
}

    feeder_current_angle = dji3508_state[0].multi_angle;
    feeder_speed = dji3508_state[0].velocity_rpm;
    feeder_iq = dji3508_state[0].current_a;

    friction_current_speed_left = dji3508_state[1].velocity_rpm;
    friction_current_speed_right = dji3508_state[2].velocity_rpm;
    friction_current_speed_bottom = dji3508_state[3].velocity_rpm;

feeder_fsm.Update(feeder_input, feeder_current_angle, feeder_speed, feeder_iq, now_tick_ms);
leijia = feeder_fsm.Get_Accumulated_Angle();

    static uint8_t prev_control_type = FEEDER_CONTROL_STOP;
    uint8_t current_control_type = feeder_fsm.Get_Control_Type();

    if (force_stop)
{
    feeder_angle_pid.reset();
    feeder_speed_pid.reset();
    feeder_angle_pid_speed.reset();
    feeder_speed_pid_speed.reset();
    feeder_out = 0.0f;
    left_out = 0.0f;
    right_out = 0.0f;
    bottom_out = 0.0f;
    bottom_friction_pid.reset();
}
else if (current_control_type == FEEDER_CONTROL_ANGLE)
{
    const float feeder_angle_error =
        feeder_fsm.Get_Control_Output() - feeder_fsm.Get_Accumulated_Angle();
    const float feeder_abs_angle_error =
        (feeder_angle_error >= 0.0f) ? feeder_angle_error : -feeder_angle_error;
    const float feeder_abs_speed =
        (feeder_speed >= 0.0f) ? feeder_speed : -feeder_speed;
    const uint8_t feeder_status = feeder_fsm.Get_Now_Status_Serial();

    feeder_target_speed = feeder_angle_pid.UpDate(
        feeder_fsm.Get_Control_Output(),
        feeder_fsm.Get_Accumulated_Angle());

    feeder_out = feeder_speed_pid.UpDate(feeder_target_speed, feeder_speed);

    if ((feeder_status == FEEDER_SINGLE_SHOT ||
         feeder_status == FEEDER_SINGLE_COOLDOWN) &&
        feeder_abs_angle_error > FEEDER_FF_MIN_ERROR_DEG &&
        feeder_abs_speed < FEEDER_FF_MAX_SPEED_RPM)
    {
        if (feeder_target_speed > 0.0f && feeder_out > 0.0f)
        {
            feeder_out += FEEDER_STATIC_FF_OUTPUT;
        }
        else if (feeder_target_speed < 0.0f && feeder_out < 0.0f)
        {
            feeder_out -= FEEDER_STATIC_FF_OUTPUT;
        }

        if (feeder_out > FEEDER_SINGLE_OUTPUT_LIMIT)
        {
            feeder_out = FEEDER_SINGLE_OUTPUT_LIMIT;
        }
        else if (feeder_out < -FEEDER_SINGLE_OUTPUT_LIMIT)
        {
            feeder_out = -FEEDER_SINGLE_OUTPUT_LIMIT;
        }
    }
}

else if (current_control_type == FEEDER_CONTROL_SPEED)
{
    if (prev_control_type != FEEDER_CONTROL_SPEED)
    {
        feeder_target_angle = feeder_fsm.Get_Accumulated_Angle();
    }

    feeder_target_angle -= hz_to_rotor_angle_per_frame(3.0f);

    feeder_target_speed = feeder_angle_pid_speed.UpDate(
        feeder_target_angle,
        feeder_fsm.Get_Accumulated_Angle()
    );

    feeder_out = feeder_speed_pid_speed.UpDate(feeder_target_speed, feeder_speed);
}
else
{
    feeder_angle_pid.reset();
    feeder_speed_pid.reset();
    feeder_angle_pid_speed.reset();
    feeder_speed_pid_speed.reset();
    feeder_out = 0.0f;
}

    prev_control_type = current_control_type;

friction_fsm.Update(friction_input,
                    friction_current_speed_left,
                    friction_current_speed_right,
                    friction_current_speed_bottom,
                    now_tick_ms);

float left_friction_target = friction_fsm.Get_Left_Control_Output();
float right_friction_target = friction_fsm.Get_Right_Control_Output();
float bottom_friction_target = friction_fsm.Get_Bottom_Control_Output();

const bool friction_detection_enabled =
    !force_stop &&
    (left_friction_target != 0.0f ||
     right_friction_target != 0.0f ||
     bottom_friction_target != 0.0f);
friction_shot_detector.Update(dji3508_state[1].current_a,
                              friction_detection_enabled,
                              now_tick_ms);
const bool friction_shot_confirmed =
    friction_shot_detector.ConsumeShotConfirmed();
if (!single_shot_heat_limiter.IsRefereeOnline() && friction_shot_confirmed)
{
    single_shot_heat_limiter.NotifyShotFired(heat_limit_bypassed, now_tick_ms);
}

if (force_stop ||
    (left_friction_target == 0.0f &&
     right_friction_target == 0.0f &&
     bottom_friction_target == 0.0f))
{
    left_friction_pid.reset();
    right_friction_pid.reset();
    bottom_friction_pid.reset();
    left_out = Brake_Friction_To_Stop(friction_current_speed_left);
    right_out = Brake_Friction_To_Stop(friction_current_speed_right);
    bottom_out = Brake_Friction_To_Stop(friction_current_speed_bottom);
}
else
{
    left_out = left_friction_pid.UpDate(
        left_friction_target,
        friction_current_speed_left);

    right_out = right_friction_pid.UpDate(
        right_friction_target,
        friction_current_speed_right);

    bottom_out = bottom_friction_pid.UpDate(
        bottom_friction_target,
        friction_current_speed_bottom);

    if ((left_friction_target < 0.0f && left_out > 0.0f) ||
        (left_friction_target > 0.0f && left_out < 0.0f))
    {
        if (left_out > FRICTION_REVERSE_BRAKE_LIMIT)
        {
            left_out = FRICTION_REVERSE_BRAKE_LIMIT;
        }
        else if (left_out < -FRICTION_REVERSE_BRAKE_LIMIT)
        {
            left_out = -FRICTION_REVERSE_BRAKE_LIMIT;
        }
    }

    if ((right_friction_target < 0.0f && right_out > 0.0f) ||
        (right_friction_target > 0.0f && right_out < 0.0f))
    {
        if (right_out > FRICTION_REVERSE_BRAKE_LIMIT)
        {
            right_out = FRICTION_REVERSE_BRAKE_LIMIT;
        }
        else if (right_out < -FRICTION_REVERSE_BRAKE_LIMIT)
        {
            right_out = -FRICTION_REVERSE_BRAKE_LIMIT;
        }
    }

    if ((bottom_friction_target < 0.0f && bottom_out > 0.0f) ||
        (bottom_friction_target > 0.0f && bottom_out < 0.0f))
    {
        if (bottom_out > FRICTION_REVERSE_BRAKE_LIMIT)
        {
            bottom_out = FRICTION_REVERSE_BRAKE_LIMIT;
        }
        else if (bottom_out < -FRICTION_REVERSE_BRAKE_LIMIT)
        {
            bottom_out = -FRICTION_REVERSE_BRAKE_LIMIT;
        }
    }
}
feeder_motor.setCAN((int16_t)feeder_out, 1);
feeder_motor.sendCAN();

friction_motor.setCAN((int16_t)left_out, 2);
friction_motor.setCAN((int16_t)right_out, 3);
friction_motor.setCAN((int16_t)bottom_out, 4);

friction_motor.sendCAN();
Watchdog_RecordHeartbeat(WATCHDOG_TASK_GIMBAL);
vTaskDelay(2);
    }
}

void DJI3508_feedback() {
    dji3508_state[0].multi_angle   = feeder_motor.getAddAngleDeg(1);
    dji3508_state[0].angle_deg     = feeder_motor.getAngleDeg(1);
    dji3508_state[0].angle_rad     = feeder_motor.getAngleRad(1);
    dji3508_state[0].velocity_rpm  = feeder_motor.getVelocityRpm(1);
    dji3508_state[0].velocity_rads = feeder_motor.getVelocityRads(1);
    dji3508_state[0].current_a     = feeder_motor.getCurrent(1);
    dji3508_state[0].temperature   = feeder_motor.getTemperature(1);

    for (int i = 1; i < 4; i++) {
        uint8_t slot = static_cast<uint8_t>(i); // 逻辑槽 1/2/3 对应左 ID2、右 ID3、下 ID4
        dji3508_state[i].multi_angle   = friction_motor.getAddAngleDeg(slot);
        dji3508_state[i].angle_deg     = friction_motor.getAngleDeg(slot);
        dji3508_state[i].angle_rad     = friction_motor.getAngleRad(slot);
        dji3508_state[i].velocity_rpm  = friction_motor.getVelocityRpm(slot);
        dji3508_state[i].velocity_rads = friction_motor.getVelocityRads(slot);
        dji3508_state[i].current_a     = friction_motor.getCurrent(slot);
        dji3508_state[i].temperature   = friction_motor.getTemperature(slot);
    }
}

float hz_to_rotor_angle_per_frame(float fire_hz)
{
    const float slots_per_rotation = 6.0f;
    const float angle_per_slot = 360.0f / slots_per_rotation;
    const float reduction_ratio = 51.0f;
    const float control_period = 0.002f;

    return fire_hz * angle_per_slot * reduction_ratio * control_period;
}

static float Brake_Friction_To_Stop(float speed)
{
    if (speed > -FRICTION_STOP_DEADBAND_RPM && speed < FRICTION_STOP_DEADBAND_RPM)
    {
        return 0.0f;
    }

    float output = -FRICTION_BRAKE_KP * speed;

    if (output > FRICTION_BRAKE_MAX_OUTPUT)
    {
        output = FRICTION_BRAKE_MAX_OUTPUT;
    }
    else if (output < -FRICTION_BRAKE_MAX_OUTPUT)
    {
        output = -FRICTION_BRAKE_MAX_OUTPUT;
    }

    return output;
}
