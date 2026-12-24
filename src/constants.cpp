// Note: AI credit in part written by Claude Opus 5.5 in 
// PR #22 (EZ-Template 4.0.0-beta.7 upgrade): the IMU scaler conversion,
// swing slew in degrees, the three stop-speed lines, and the v4 defaults for values
// that were still on the 3.x defaults. PID gains and tuned exit conditions are student-set.

#include "main.h"

///
// Constants
///
void default_constants() {
	// P, I, D, and Start I
	chassis.pid_drive_constants_set(12.4, 0.01, 73.5, 0.7);         // Fwd/rev constants, used for odom and non odom motions
	chassis.pid_heading_constants_set(11.0, 0.0, 21.0);        // Holds the robot straight while going forward without odom
	// chassis.pid_turn_constants_set(4.2, 0.36, 34, 5.0);     // Turn in place constants
	chassis.pid_turn_constants_set(4.2, 0.175, 29.75, 10.0);     // Turn in place constants
	chassis.pid_swing_constants_set(6.0, 0.0, 65.0);           // Swing constants
	chassis.pid_odom_angular_constants_set(6.5, 0.0, 52.5);    // Angular control for odom motions
	chassis.pid_odom_boomerang_constants_set(5.8, 0.0, 32.5);  // Angular control for boomerang motions

	// Exit conditions
	chassis.pid_turn_exit_condition_set(100_ms, 2.25_deg, 300_ms, 3_deg, 400_ms, 500_ms);
	chassis.pid_swing_exit_condition_set(30_ms, 3_deg, 100_ms, 7_deg, 500_ms, 750_ms);
	chassis.pid_drive_exit_condition_set(80_ms, 0.9_in, 170_ms, 3_in, 270_ms, 340_ms);
	chassis.pid_odom_turn_exit_condition_set(90_ms, 1_deg, 200_ms, 7_deg, 400_ms, 700_ms);
	chassis.pid_odom_drive_exit_condition_set(30_ms, 1_in, 100_ms, 3_in, 500_ms, 750_ms);

	// New in EZ-Template v4 (4.0.0-beta.7 defaults)
	// How long the robot's speed is measured over for every exit
	chassis.pid_exit_speed_window_set(30_ms);
	// How slow the robot has to be moving to count as stopped (the small and big exits only count time while it is under these)
	// If a slow drive ends too early, lower the distance one until it is under your drive speed
	chassis.pid_distance_exit_stop_speed_set(8_in / 1000_ms);  // For drives and odom moves
	chassis.pid_angle_exit_stop_speed_set(13_deg / 1000_ms);   // For turns, swings, and the heading of odom moves

	chassis.pid_turn_chain_constant_set(3_deg);
	chassis.pid_swing_chain_constant_set(5_deg);
	chassis.pid_drive_chain_constant_set(3_in);

	// Slew constants
	chassis.slew_turn_constants_set(5_deg, 70);
	chassis.slew_drive_constants_set(1.5_in, 60);
	chassis.slew_swing_constants_set(5_deg, 70);  // v4: swing slew is in degrees now, inches no longer build

	// The amount that turns are prioritized over driving in odom motions
	// - if you have tracking wheels, you can run this higher.  1.0 is the max
	chassis.odom_turn_bias_set(0.9);

	chassis.odom_look_ahead_set(16_in);          // This is how far ahead in the path the robot looks at
	chassis.odom_boomerang_distance_set(16_in);  // This sets the maximum distance away from target that the carrot point can be
	chassis.odom_boomerang_dlead_set(0.625);     // This handles how aggressive the end of boomerang motions are


	chassis.slew_drive_set(true);
	// v4 takes what the IMU read after a real 3600 deg turn instead of a multiplier.
	// This is the old 3.x multiplier (1.00329482382) converted: 3600 / 1.00329482382 = 3588.18
	chassis.drive_imu_scaler_3600_set(3600.0 / 1.00329482382);
	chassis.pid_angle_behavior_set(ez::shortest);  // Changes the default behavior for turning, this defaults it to the shortest path there
}
