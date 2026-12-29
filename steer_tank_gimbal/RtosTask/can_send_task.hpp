#ifndef CAN_SEND_TASK_HPP
#define CAN_SEND_TASK_HPP

#ifdef __cplusplus
#include "cmsis_os.h"
#include "remote_control_task.hpp"
#include "Alg/PID/pid.hpp"
#include "gimbal_task.hpp"
#include "Alg/Filter/Filter.hpp"
extern "C" {



typedef struct {
    float angle_deg;      // 实时角度 (度)
    float angle_rad;      // 实时角度 (rad)
    float velocity_rpm;   // 输出轴转速 (RPM)
    float velocity_rads;   // 输出轴转速 (RADS)   
    float current_a;      // DM 解析未更新此字段，不代表实测电流
    float torque_nm;      // 反馈扭矩 (N*m)
    float delta_angle;    // 累计角度 (度)
    uint8_t temperature;  // 电机温度

} DM4340_State_t;
extern DM4340_State_t dm4340_state[2]; // 0=Yaw ID7，1=Pitch ID8

extern RemoteData_t RemoteData;
extern volatile uint8_t gimbal_remote_offline;
extern volatile uint8_t g_pitch_id_enable;

void PitchId_HandleUsbRx(const uint8_t *buf, uint32_t len);

#endif

void can_send_task(void *argument);

#ifdef __cplusplus

extern float pitch_target_angle ; // 来自遥控器的目标角度
extern float pitch_target_speed ; // 来自pid计算的目标速度


void vofa_sendN(const float *data, uint8_t count);
// USB JustFloat 四通道，按参数顺序发送。
void vofa_send_usb_sample(float x0, float x1, float x2, float x3);
// USB JustFloat 15 通道 Pitch 参数辨识采样，按 CH0–14 顺序发送。
void vofa_send_pitch_id_sample(float timestamp_s,
                               float current_angle,
                               float current_speed,
                               float cmd_torque_nm,
                               float fb_torque_nm,
                               float encoder_angle_rad,
                               float encoder_speed_rads,
                               float imu_angle_rad,
                               float imu_speed_rads,
                               float target_angle_rad,
                               float target_speed_rads,
                               bool imu_online,
                               bool using_encoder,
                               bool motor_enabled,
                               uint8_t id_state);
void vofa_send(float x1, float x2, float x3, float x4, float x5, float x6);


}
#endif

#endif // CAN_SEND_TASK_HPP
