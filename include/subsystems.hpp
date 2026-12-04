#pragma once

#include "EZ-Template/api.hpp"
#include "api.h"
#include "claw.hpp"
#include "lift.hpp"

extern Drive chassis;

// TODO: set the real lift ports (negative reverses) and cartridge.
// Positive motor direction must raise the lift.
inline Lift lift({4, -14}, pros::MotorGears::green);

// TODO: set the real claw port (negative reverses) and cartridge.
// Positive motor direction must close the claw.
inline Claw claw(8, pros::MotorGears::green);
