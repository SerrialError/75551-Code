// AI credit (GRSF Student-Centered Policy, outside code from a generative AI tool):
// written by Claude Opus 5.5 (Anthropic) in T3 Code, Dec 2026, and edited by a
// student before it was committed (cadde1a, PR #21). move_slight() and nothing()
// bring back the team's earlier autons; toggle_manipulate() is new.

#include "main.h"

void move_slight() {
  chassis.pid_drive_set(9.311_in, DRIVE_SPEED);
  chassis.pid_wait();
}

void nothing() {
}

// TODO: distances are placeholders, set them on the field
void toggle_manipulate() {
  // Back up a bit
  chassis.pid_drive_set(-6_in, DRIVE_SPEED);
  chassis.pid_wait();

  // Lift all the way up
  lift.preset_set(Lift::Preset::High);
  lift.wait();

  // Forward, back, forward
  chassis.pid_drive_set(7_in, DRIVE_SPEED);
  chassis.pid_wait();
  chassis.pid_drive_set(-6_in, DRIVE_SPEED);
  chassis.pid_wait();
  chassis.pid_drive_set(7_in, DRIVE_SPEED);
  chassis.pid_wait();
}
