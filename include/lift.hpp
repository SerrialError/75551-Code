#pragma once

#include <array>
#include <cstddef>
#include <initializer_list>

#include "EZ-Template/api.hpp"
#include "api.h"

/**
 * Motor-driven lift held in place by an EZ-Template PID.
 *
 * Positions are in motor degrees (encoder units), measured from wherever the
 * lift was when the program started or `reset_position()` was last called.
 * Start the robot with the lift all the way down.
 */
class Lift {
 public:
  /** Preset heights, lowest to highest. Index into `preset_positions`. */
  enum class Preset { Down = 0, Mid, High };

  Lift(std::initializer_list<std::int8_t> ports, pros::MotorGears gearset);

  /** Starts the background PID task. Call once from initialize(). */
  void initialize();

  /** Sets a target in motor degrees (clamped to [min_position, max_position]). */
  void target_set(double degrees);
  double target_get();
  void preset_set(Preset preset);

  double position_get() const;
  /** Zeros the encoders at the current position and targets it. */
  void reset_position();

  /** Blocks until the lift settles at its target or an exit condition times out. */
  void wait();

  /**
   * Driver controls, call every opcontrol loop:
   *  - R1 / R2: one preset up / down
   *  - L1 / L2: all the way up / down
   */
  void opcontrol();

  // Tunables. Preset heights are placeholders until measured on the robot.
  std::array<double, 3> preset_positions = {0.0, 300.0, 600.0};
  double min_position = 0.0;
  double max_position = 650.0;

 private:
  void task_fn();
  void preset_index_set(std::size_t index);

  pros::MotorGroup motors;
  ez::PID pid;
  std::size_t preset_index = 0;
  pros::Mutex mutex;
  pros::Task* task = nullptr;
};
