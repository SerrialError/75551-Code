#pragma once

#include "EZ-Template/api.hpp"
#include "api.h"
#include "claw.hpp"
#include "lift.hpp"

extern Drive chassis;
inline Lift lift({11, -20}, pros::MotorGears::red);

inline Claw claw(10, pros::MotorGears::green);