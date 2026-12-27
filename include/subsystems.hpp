// Note: AI credit in part written by Claude Opus 5.5 in
// PR #21, PR #22

#pragma once

#include "EZ-Template/api.hpp"
#include "api.h"
#include "claw.hpp"
#include "lift.hpp"

extern ez::Drive chassis;
inline Lift lift({11, -20}, pros::MotorGears::red);

inline Claw claw(10, pros::MotorGears::green);
