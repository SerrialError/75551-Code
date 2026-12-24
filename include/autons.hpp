// Note: AI credit in part written by Claude Opus 5.5 in 
// PR #21 (cadde1a): the SKILLS_* constants and the custom auton declarations

#pragma once

const int SKILLS_DRIVE_SPEED = 75;
const int SKILLS_TURN_SPEED = 65;
const int DRIVE_SPEED = 92;
const int TURN_SPEED = 90;
const int SWING_SPEED = 70;

void default_constants();
void drive_example();
void measure_imu_offset();
void turn_example();
void drive_and_turn();
void wait_until_change_speed();
void swing_example();
void motion_chaining();
void combining_movements();
void interfered_example();
void odom_drive_example();
void odom_pure_pursuit_example();
void odom_pure_pursuit_wait_until_example();
void odom_boomerang_example();
void odom_boomerang_injected_pure_pursuit_example();
void measure_offsets();


// custom autons
void move_slight();
void nothing();
void toggle_manipulate();
