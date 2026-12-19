#ifndef GIMBAL_TASK_HPP
#define GIMBAL_TASK_HPP

#ifdef __cplusplus
#include "FreeRTOS.h"
#include "queue.h"
#include "cmsis_os.h"
#include "../user/core/BSP/Motor/Dji/DjiMotor.hpp"
#include "../user/core/BSP/Motor/LK/Lk_motor.hpp"
#include "../feeder_fsm/feeder_fsm.hpp"
#include "../feeder_fsm/friction_fsm.hpp"
#include "Alg/PID/pid.hpp"
#include "remote_control_task.hpp"
#include "can_send_task.hpp"
extern "C" {

typedef struct
{
    float angle_deg;
    float angle_rad;
    float velocity_rpm;
    float velocity_rads;
    float current_a;
    float delta_angle;
    uint8_t temperature;
    float multi_angle;
} DJI3508_State_t;
extern DJI3508_State_t dji3508_state[4];

extern BSP::Motor::Dji::GM3508<1> feeder_motor;
extern BSP::Motor::Dji::GM3508<3> friction_motor;
extern float feeder_current_angle;

extern float friction_current_speed_left;
extern float friction_current_speed_right;
extern float friction_current_speed_bottom;

#endif

void gimbal_task(void *argument);

#ifdef __cplusplus
void DJI3508_feedback();
float hz_to_rotor_angle_per_frame(float fire_hz);

}
#endif

#endif
