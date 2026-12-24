// Note: AI credit in part written by Claude Opus 5.5 in 
// PR #21: the lift and claw objects (the port numbers are student-set)
// PR #22 (EZ-Template 4.0.0-beta.7 upgrade): extern ez::Drive

#pragma once

#include "EZ-Template/api.hpp"
#include "api.h"
#include "claw.hpp"
#include "lift.hpp"

extern ez::Drive chassis;
inline Lift lift({11, -20}, pros::MotorGears::red);

inline Claw claw(10, pros::MotorGears::green);
