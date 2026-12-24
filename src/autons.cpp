#include "main.h"

/* rigid code gen jerryio: 
path: `// ${name}

${code}
`
forward: `chassis.pid_drive_set(${distance}_in, DRIVE_SPEED);
chassis.pid_wait();`
backward: `chassis.pid_drive_set(-${distance}_in, DRIVE_SPEED);
chassis.pid_wait();`
turnLeft: `chassis.pid_turn_relative_set(-${heading}_deg, TURN_SPEED);
chassis.pid_wait();`
turnRight: `chassis.pid_turn_relative_set(${heading}_deg, TURN_SPEED);
chassis.pid_wait();`
turnTo: `chassis.pid_turn_set(${heading}_deg, TURN_SPEED);
chassis.pid_wait();`

move to point code gen jerryio:
path: `// ${name}

chassis.pid_odom_set({
${code}}, true);
chassis.pid_wait();
`
moveToPoint: `  {{${x}_in, ${y}_in}, fwd, ${speed}},`
*/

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
