// AI credit (GRSF Student-Centered Policy, outside code from a generative AI tool):
// written by Claude Opus 5.5 (Anthropic) in T3 Code, Dec 2026, in PR #21: the
// motorized claw (ff21733), simplified to timed spins (8247d56) at a student's
// direction.

#include "claw.hpp"

#include "EZ-Template/api.hpp"

Claw::Claw(std::int8_t port, pros::MotorGears gearset) : motor(port, gearset) {}

void Claw::initialize() {
  if (task != nullptr) return;
  task = new pros::Task([this] {
    while (true) {
      std::uint32_t t = stop_at;
      if (t != 0 && pros::millis() >= t) {
        motor.brake();  // Uses the brake mode set by close()/open()
        stop_at = 0;
      }
      pros::delay(ez::util::DELAY_TIME);
    }
  }, "Claw");
}

void Claw::spin(int power, pros::MotorBrake brake) {
  motor.set_brake_mode(brake);
  motor.move(power);
  stop_at = pros::millis() + spin_ms;
}

void Claw::close() {
  closed = true;
  spin(127, pros::MotorBrake::hold);
}

void Claw::open() {
  closed = false;
  spin(-127, pros::MotorBrake::coast);
}

void Claw::toggle() { closed ? open() : close(); }

bool Claw::is_closed() const { return closed; }

void Claw::wait() {
  while (stop_at != 0) pros::delay(ez::util::DELAY_TIME);
}

void Claw::opcontrol() {
  if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_B)) toggle();
}
