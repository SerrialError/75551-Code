#include "claw.hpp"

#include <cmath>

#include "EZ-Template/api.hpp"

Claw::Claw(std::int8_t port, pros::MotorGears gearset)
    : motor(port, gearset, pros::MotorEncoderUnits::degrees) {}

void Claw::initialize() {
  motor.set_brake_mode(pros::MotorBrake::hold);
  motor.tare_position();
  if (task == nullptr) task = new pros::Task([this] { task_fn(); }, "Claw");
}

void Claw::open() {
  state_start = pros::millis();
  state = State::Opening;
}

void Claw::close() {
  if (state == State::Closing || state == State::Holding) return;
  state_start = pros::millis();
  state = State::Closing;
}

void Claw::toggle() { is_closed() ? open() : close(); }

bool Claw::is_closed() const { return state == State::Closing || state == State::Holding; }

void Claw::wait(int timeout_ms) {
  std::uint32_t start = pros::millis();
  pros::delay(ez::util::DELAY_TIME);
  while ((state == State::Closing || state == State::Opening) && pros::millis() - start < static_cast<std::uint32_t>(timeout_ms))
    pros::delay(ez::util::DELAY_TIME);
}

void Claw::opcontrol() {
  if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_B)) toggle();
}

void Claw::task_fn() {
  std::uint32_t stalled_since = 0;
  while (true) {
    std::uint32_t now = pros::millis();
    switch (state.load()) {
      case State::Opening:
        motor.move_absolute(open_position, open_velocity);
        if (std::abs(motor.get_position() - open_position) < open_tolerance) state = State::Open;
        break;

      case State::Open:
        motor.move_absolute(open_position, open_velocity);  // Keep it pinned open
        break;

      case State::Closing: {
        motor.move(close_power);
        // Ignore the stall check briefly while the motor spins up
        bool stalled = now - state_start > 150 && std::abs(motor.get_actual_velocity()) < stall_velocity;
        if (!stalled)
          stalled_since = now;
        if (now - stalled_since >= static_cast<std::uint32_t>(stall_time_ms) || now - state_start >= static_cast<std::uint32_t>(close_timeout_ms))
          state = State::Holding;
        break;
      }

      case State::Holding:
        motor.move(hold_power);
        break;
    }
    pros::delay(ez::util::DELAY_TIME);
  }
}
