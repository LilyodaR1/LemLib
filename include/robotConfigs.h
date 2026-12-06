#include "api.h"
#include "lemlib/api.hpp"
#include "main.h"

#ifndef _PROS_ROBOT_CONFIG_H_
#define _PROS_ROBOT_CONFIG_H_

// Drive train stuff
extern pros::MotorGroup left_motor_group;
extern pros::MotorGroup right_motor_group;
extern pros::MotorGroup lift_motor_group;
extern lemlib::Chassis chassis;

// Extra Motors
extern pros::Motor Pick;

#endif
