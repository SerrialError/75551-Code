#pragma once

#include "EZ-Template/api.hpp"
#include "api.h"
#include "claw.hpp"
#include "lift.hpp"

extern Drive chassis;
// AI credit: the lift and claw objects were added by Claude Opus 5.5 (PR #21);
// the port numbers are student-set.
inline Lift lift({11, -20}, pros::MotorGears::red);

inline Claw claw(10, pros::MotorGears::green);
