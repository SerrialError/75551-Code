#pragma once

#include "EZ-Template/api.hpp"
#include "api.h"
#include "lift.hpp"

extern Drive chassis;

// TODO: set the real lift ports (negative reverses) and cartridge.
// Positive motor direction must raise the lift.
inline Lift lift({11, -20}, pros::MotorGears::green);