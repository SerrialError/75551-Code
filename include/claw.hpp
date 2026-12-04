#pragma once

#include <atomic>
#include <cstdint>

#include "api.h"

/**
 * Motorized claw. Closing drives the motor until it stalls on a game piece
 * (or hits a timeout), then holds with a lower voltage so the motor doesn't
 * overheat. Opening drives back to the zero position.
 *
 * Positive motor direction must close the claw. The claw zeros at startup,
 * so start the robot with it fully open.
 */
class Claw {
 public:
  Claw(std::int8_t port, pros::MotorGears gearset);

  /** Starts the background control task. Call once from initialize(). */
  void initialize();

  void open();
  void close();
  void toggle();
  bool is_closed() const;

  /** Blocks until the claw has gripped or reached open, or `timeout_ms` passes. */
  void wait(int timeout_ms = 1000);

  /** Driver controls, call every opcontrol loop: B toggles open/closed. */
  void opcontrol();

  // Tunables, placeholders until tested on the robot.
  int close_power = 127;        // -127..127 while closing
  int hold_power = 25;          // -127..127 while gripping, keep low to avoid overheating
  double open_position = 0.0;   // motor degrees
  double open_tolerance = 10.0; // motor degrees
  int open_velocity = 200;      // rpm while opening, max for the cartridge
  double stall_velocity = 5.0;  // rpm, below this the claw is considered stalled
  int stall_time_ms = 100;      // must stay stalled this long to count as gripped
  int close_timeout_ms = 1000;  // give up and hold after this long

 private:
  enum class State { Opening, Open, Closing, Holding };

  void task_fn();

  pros::Motor motor;
  std::atomic<State> state{State::Open};
  std::atomic<std::uint32_t> state_start{0};
  pros::Task* task = nullptr;
};
