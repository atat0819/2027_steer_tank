#ifndef TRANSFER_IMAGE_TASK_HPP
#define TRANSFER_IMAGE_TASK_HPP

#ifdef __cplusplus
#include "../user/core/BSP/Servo/FashionStarServo.hpp"
#include "../user/core/BSP/Motor/DM/DmMotor.hpp"
#include "../fsm/transfer_image_fsm.hpp"
#include "../fsm/image_yaw_fsm.hpp"

extern "C" {
#endif

void transfer_image_task(void *argument);

#ifdef __cplusplus
}

extern BSP::SERVO::FashionStarServo servo;
extern Class_Transfer_Image_FSM transfer_image_fsm;
extern Class_Image_Yaw_FSM image_yaw_fsm;
extern float servo_angle_deg;
extern BSP::Motor::DM::H3510<1> dm3510_motor;

struct ImageYawFeedback
{
    float relative_rad = 0.0f;
    bool ready = false;
    uint32_t tick = 0;
};
ImageYawFeedback GetImageYawFeedback();
#endif

#endif // TRANSFER_IMAGE_TASK_HPP
