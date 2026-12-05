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
