#include "main.h"

void move_slight() {
  chassis.pid_drive_set(9.311_in, DRIVE_SPEED);
  chassis.pid_wait();
}

void nothing() {
}

// TODO: distances are placeholders, set them on the field
void toggle_manipulate() {
  chassis.pid_drive_set(6_in, DRIVE_SPEED);
  chassis.pid_wait();
  
  chassis.pid_turn_set(90_deg, TURN_SPEED);
  chassis.pid_wait();

  lift.preset_set(Lift::Preset::Mid);
  lift.wait();
  
  chassis.pid_drive_set(6_in, DRIVE_SPEED);
  chassis.pid_wait();
  
  lift.preset_set(Lift::Preset::Down);
  lift.wait();

  claw.open();
}
