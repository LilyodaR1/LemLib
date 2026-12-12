#include "api.h"
#include "lemlib/api.hpp"

#ifndef _PROS_ROBOT_CONFIG_H_
#define _PROS_ROBOT_CONFIG_H_

extern pros::MotorGroup left_motor_group;
extern pros::MotorGroup right_motor_group;
extern pros::MotorGroup lift_motor_group;
extern lemlib::Chassis chassis;
extern pros::Motor Pick;
extern pros::ADIDigitalOut Claw;

#endif
