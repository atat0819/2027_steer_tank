#ifndef GANTRY_TASK_HPP
#define GANTRY_TASK_HPP

#include "../user/core/BSP/Motor/Dji/DjiMotor.hpp"
#include "../fsm/gantry_fsm.hpp"

extern BSP::Motor::Dji::GM2006<4> gantry_2006_motor;
extern BSP::Motor::Dji::GM3508<2> gantry_3508_motor;
extern GantryCommand gantry_command;
extern volatile bool gantry_fdcan_ready;
extern "C" void gantry_task(void *argument);

#endif
