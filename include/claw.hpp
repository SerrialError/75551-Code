// AI credit (GRSF Student-Centered Policy, outside code from a generative AI tool):
// written by Claude Opus 5.5 (Anthropic) in T3 Code, Dec 2026, in PR #21
// (ff21733, 8247d56).

#pragma once

#include <atomic>
#include <cstdint>

#include "api.h"

/**
 * Motorized claw. close() spins in for `spin_ms` then holds,
 * open() spins out for `spin_ms` then coasts.
 *
 * Positive motor direction must close the claw.
 */
class Claw {
 public:
  Claw(std::int8_t port, pros::MotorGears gearset);

  /** Starts the background task that stops the motor. Call once from initialize(). */
  void initialize();

  void close();
  void open();
  void toggle();
  bool is_closed() const;

  /** Blocks until the current open/close finishes spinning. */
  void wait();

  /** Driver controls, call every opcontrol loop: B toggles open/closed. */
  void opcontrol();

  int spin_ms = 5000;

 private:
  void spin(int power, pros::MotorBrake brake);

  pros::Motor motor;
  std::atomic<bool> closed{false};
  std::atomic<std::uint32_t> stop_at{0};  // 0 = not spinning
  pros::Task* task = nullptr;
};
