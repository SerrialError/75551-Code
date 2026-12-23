// AI credit (GRSF Student-Centered Policy, outside code from a generative AI tool):
// written by Claude Opus 5.5 (Anthropic) in T3 Code, Dec 2026, in PR #21: the PID
// lift (94457ff), preset-only controls (49fb988) and manual UP/DOWN control
// (1e832c6). A student remapped the buttons (204ce39) and added the up/down
// comments (cadde1a).

#include "lift.hpp"

#include <algorithm>
#include <vector>

Lift::Lift(std::initializer_list<std::int8_t> ports, pros::MotorGears gearset)
    : motors(ports, gearset, pros::MotorEncoderUnits::degrees),
      pid(0.45, 0.0, 2.0, 0.0, "Lift") {
  // Placeholder constants, tune these on the robot (start with P, then D).
  pid.exit_condition_set(80, 5, 250, 15, 500, 500);
}

void Lift::initialize() {
  motors.set_brake_mode_all(pros::MotorBrake::hold);
  reset_position();
  if (task == nullptr) task = new pros::Task([this] { task_fn(); }, "Lift");
}

void Lift::target_set(double degrees) {
  std::lock_guard<pros::Mutex> lock(mutex);
  manual = false;
  pid.target_set(std::clamp(degrees, min_position, max_position));
}

double Lift::target_get() { return pid.target_get(); }

void Lift::preset_set(Preset preset) { target_set(preset_positions[static_cast<std::size_t>(preset)]); }

double Lift::position_get() const { return motors.get_position(); }

void Lift::reset_position() {
  motors.tare_position_all();
  target_set(0.0);
}

void Lift::wait() {
  pros::delay(ez::util::DELAY_TIME);
  pid.timers_reset();
  // ez::PID takes MotorGroup by value, which is not copyable, so pass the motors individually
  std::vector<pros::Motor> sensors;
  for (std::int8_t port : motors.get_port_all()) sensors.emplace_back(port);
  while (pid.exit_condition(sensors) == ez::RUNNING) pros::delay(ez::util::DELAY_TIME);
}

void Lift::opcontrol() {
  bool up = master.get_digital(pros::E_CONTROLLER_DIGITAL_UP);
  bool down = master.get_digital(pros::E_CONTROLLER_DIGITAL_DOWN);

  // Manual: hold UP / DOWN, the lift holds wherever it's released
  if (up || down) {
    std::lock_guard<pros::Mutex> lock(mutex);
    manual = true;
    manual_power = up ? manual_speed : -manual_speed;
    return;
  }
  if (manual) target_set(position_get());

  // Presets step from the current target, so they still work after manual moves
  double target = target_get();
  if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_R2)) {
    // up 1
    double next = preset_positions.back();
    for (double p : preset_positions)
      if (p > target + 1.0) { next = p; break; }
    target_set(next);
  } else if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_L2)) {
    // down 1
    double next = preset_positions.front();
    for (double p : preset_positions)
      if (p < target - 1.0) next = p;
    target_set(next);
  } else if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_R1)) {
    // fully up
    target_set(preset_positions.back());
  } else if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_L1)) {
    // fully down
    target_set(preset_positions.front());
  }
}

void Lift::task_fn() {
  while (true) {
    double pos = position_get();
    int power;
    {
      std::lock_guard<pros::Mutex> lock(mutex);
      if (manual) {
        // Stop at the soft limits even while a button is held
        bool at_limit = (manual_power > 0 && pos >= max_position) || (manual_power < 0 && pos <= min_position);
        power = at_limit ? 0 : manual_power;
      } else {
        power = static_cast<int>(std::clamp(pid.compute(pos), -127.0, 127.0));
      }
    }
    motors.move(power);
    pros::delay(ez::util::DELAY_TIME);
  }
}
