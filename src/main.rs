// AI credit (GRSF Student-Centered Policy): this file mixes student and AI code.
// The base Robot / Compete / tracking setup and the ports and drivetrain constants
// are student-written. Blocks written by a generative AI tool (Claude, by
// Anthropic, in T3 Code) are marked below with "AI credit".

use std::{cell::RefCell, rc::Rc, time::Duration};

use evian::prelude::*;
use vexide::prelude::*;

use evian::{
    control::loops::{MotorFeedforward, Pid, PidMode},
    drivetrain::model::Arcade,
    motion::{Basic, Seeking},
    tracking::wheeled::{TrackingWheel, WheeledTracking},
};

// AI credit: module wiring added alongside each AI-written module (Claude Opus
// 4.8, 5 and 5.5; see each module's header).
mod desmos;
mod filters;
mod motor_velocity;
mod sensor;
mod velocity_estimator;

mod motion_profile;
use motion_profile::ProfileConfig;

mod profiles;

mod velocity_differential;
use velocity_differential::{MotorGroupVelocity, VelocityDifferential, VelocityDifferentialConfig};

mod sysid;
use sysid::{MotorGroup, SysIdConfig};

// AI credit: RUN_SYSID written by Claude Opus 4.8 (7899150); docs updated by
// Claude Opus 5.5 (6d17072).
/// Set to `true` to run the feedforward system-identification collector
/// (`sysid::collect`) instead of the normal competition code. It drives a
/// forward-then-reverse voltage staircase and, when done, prints the data as
/// Desmos expressions; paste each side's block into its own Desmos graph to
/// fit `Ks`, `Kv`, and `Ka` (see `sysid.rs`). Flip back to `false` afterwards.
const RUN_SYSID: bool = true;

// AI credit: LOG_PROFILE written by Claude Opus 5 (PR #20, 7cb7497).
/// Set to `true` to log the motion-profile replay in autonomous. The robot
/// drives the same path either way; the logged run additionally samples the
/// tracking system's measured linear and angular velocity every tick and, once
/// the profile ends, prints them as Desmos lists (`L` and `A`, see
/// `motion_profile.rs`). Plot those against the profile's own velocities to see
/// how well the velocity loop tracked it.
const LOG_PROFILE: bool = false;

struct Robot {
    drivetrain:
        Drivetrain<VelocityDifferential<MotorFeedforward, Pid, MotorGroupVelocity>, WheeledTracking>,
    controller: Controller,
}

impl Robot {
    // AI credit: the TODO notes and zeroed placeholder values in this impl were
    // written by Claude Opus 4.8 (PR #16, 2a716b8); MAX_LINEAR_VELOCITY and
    // MAX_ANGULAR_VELOCITY by Claude Opus 4.8 (de883b6).
    // TODO: tune the outer linear position PID (kp, ki, kd) for this robot.
    const LINEAR_PID: Pid = Pid::new(0.0, 0.0, 0.0, None);
    // TODO: tune the outer angular (heading) PID (kp, ki, kd) for this robot.
    const ANGULAR_PID: Pid = Pid::new(0.0, 0.0, 0.0, None);
    // TODO: set the linear settling tolerances — error (inches), velocity
    // (in/s), and settle duration.
    const LINEAR_TOLERANCES: Tolerances = Tolerances::new()
        .error(0.0)
        .velocity(0.0)
        .duration(Duration::from_millis(0));
    // TODO: set the angular settling tolerances — error (radians), velocity
    // (rad/s), and settle duration.
    const ANGULAR_TOLERANCES: Tolerances = Tolerances::new()
        .error(f64::to_radians(0.0))
        .velocity(0.0)
        .duration(Duration::from_millis(0));

    /// Full-stick linear velocity for teleop, in inches / second.
    // TODO: set the teleop full-stick linear velocity (in/s).
    const MAX_LINEAR_VELOCITY: f64 = 0.0;
    /// Full-stick angular velocity for teleop, in radians / second.
    // TODO: set the teleop full-stick angular velocity (rad/s).
    const MAX_ANGULAR_VELOCITY: f64 = 0.0;
}

impl Compete for Robot {
    async fn autonomous(&mut self) {
        let dt = &mut self.drivetrain;
        let mut seeking = Seeking {
            linear_controller: Pid::new(0.0, 0.0, 0.0, None),
            lateral_controller: Pid::new(0.0, 0.0, 0.0, None),
            tolerances: Self::LINEAR_TOLERANCES,
            timeout: Some(Duration::from_secs(10)),
        };
        let mut basic = Basic {
            linear_controller: Self::LINEAR_PID,
            angular_controller: Self::ANGULAR_PID,
            linear_tolerances: Self::LINEAR_TOLERANCES,
            angular_tolerances: Self::ANGULAR_TOLERANCES,
            timeout: Some(Duration::from_secs(10)),
        };

        // AI credit: placeholder values and this TODO by Claude Opus 4.8 (2a716b8).
        // TODO: this is a placeholder demonstration path — replace it with the
        // real autonomous routine. Every distance (inches), heading, point, and
        // per-call override below is zeroed and needs to be set.
        basic
            .drive_distance(dt, 0.0)
            .with_linear_output_limit(0.0)
            .await;

        basic.turn_to_heading(dt, 0.0.deg()).await;

        seeking.move_to_point(dt, (0.0, 0.0)).await;

        basic
            .drive_distance_at_heading(dt, 0.0, 0.0.deg())
            .with_linear_kd(0.0)
            .with_angular_tolerance_duration(Duration::from_millis(0))
            .with_angular_error_tolerance(f64::to_radians(0.0))
            .with_linear_error_tolerance(0.0)
            .await;

        // AI credit: motion-profile replay written by Claude Opus 5 (PR #17 28e2015,
        // PR #20 7cb7497).
        // Replay a vmplib motion profile. `profiles::example` is placeholder
        // data; point this at the module generated for the real path.
        //
        // This is open loop in position: the only feedback is the drivetrain's
        // per-side velocity loop, so the `VelocityDifferentialConfig`
        // feedforward and feedback gains below are what determine whether the
        // robot ends up where the profile said it would.
        let profile_config = ProfileConfig::default();
        _ = if LOG_PROFILE {
            motion_profile::follow_logged(dt, profiles::example::SAMPLES, &profile_config).await
        } else {
            motion_profile::follow(dt, profiles::example::SAMPLES, &profile_config).await
        };
    }

    async fn driver(&mut self) {
        loop {
            let state = self.controller.state().unwrap_or_default();

            // AI credit: velocity-based arcade teleop by Claude Opus 4.8 (de883b6);
            // steer sign fix by Claude Opus 5 (PR #17, 28e2015).
            // Sticks scale to a target velocity, driven through the same
            // cascade as autonomous.
            //
            // The x-axis is negated because `drive_arcade`'s `steer` is
            // counterclockwise-positive while a stick pushed right (positive x)
            // is the driver asking to turn right, which is clockwise.
            let linear_velocity = state.left_stick.y() * Self::MAX_LINEAR_VELOCITY;
            let angular_velocity = -state.left_stick.x() * Self::MAX_ANGULAR_VELOCITY;

            _ = self
                .drivetrain
                .model
                .drive_arcade(linear_velocity, angular_velocity);
            println!("{}", self.drivetrain.tracking.position());

            sleep(Motor::WRITE_INTERVAL).await;
        }
    }
}

#[vexide::main]
async fn main(peripherals: Peripherals) {
    let forwards_enc = RotationSensor::new(peripherals.port_1, Direction::Forward);
    let sideways_enc = RotationSensor::new(peripherals.port_2, Direction::Forward);
    let left_motors = [
        Motor::new(peripherals.port_10, Gearset::Blue, Direction::Reverse),
        Motor::new(peripherals.port_20, Gearset::Blue, Direction::Reverse),
    ];
    let right_motors = [
        Motor::new(peripherals.port_11, Gearset::Blue, Direction::Forward),
        Motor::new(peripherals.port_19, Gearset::Blue, Direction::Forward),
    ];

    // AI credit: shared motor ownership written by Claude Opus 4.8 (PR #16, 2a716b8).
    // Shared ownership of each side's motors: the sysid collector and the
    // drivetrain's background velocity trackers both drive these through the
    // same `Rc<RefCell<..>>`.
    let left: Rc<RefCell<dyn AsMut<[Motor]>>> = Rc::new(RefCell::new(left_motors));
    let right: Rc<RefCell<dyn AsMut<[Motor]>>> = Rc::new(RefCell::new(right_motors));

    // AI credit: sysid wiring written by Claude Opus 4.8 (7899150); motor groups by
    // Claude Opus 5.5 (0eb2975). The gear_ratio value is student-set.
    // System-identification collector: raw-voltage staircase, no drivetrain
    // model or IMU needed. Runs to completion, prints Desmos lists, then exits.
    if RUN_SYSID {
        // Each side is fitted as one motor: one set of constants per side.
        sysid::collect(
            &[
                MotorGroup {
                    name: "left",
                    motors: left.clone(),
                },
                MotorGroup {
                    name: "right",
                    motors: right.clone(),
                },
            ],
            Gearset::Blue,
            &SysIdConfig {
                gear_ratio: 0.75,
                ..SysIdConfig::default()
            },
        )
        .await;
        return;
    }

    let mut imu = InertialSensor::new(peripherals.port_15);
    imu.calibrate().await.unwrap();

    Robot {
        drivetrain: Drivetrain::new(
            // AI credit: VelocityDifferential setup written by Claude Opus 4.8 (de883b6,
            // 2a716b8); PidMode::Velocity feedback by Claude Opus 5.5 (f26469c).
            // The wheel_diameter, track_width and gear ratio values are student-set.
            VelocityDifferential::new(
                left.clone(),
                right.clone(),
                // gear_ratio: wheel revs per motor output-shaft rev; 1.0 for
                // direct drive.
                0.75,
                Gearset::Blue,
                // TODO: characterize the drivetrain and fill these in. Tune the
                // feedforward first, then the velocity feedback, then the outer
                // position PIDs above. Gains are in radians / second.
                VelocityDifferentialConfig {
                    left_velocity_feedforward: Some(MotorFeedforward::new(0.0, 0.0, 0.0)),
                    right_velocity_feedforward: Some(MotorFeedforward::new(0.0, 0.0, 0.0)),
                    // Velocity mode: the error sign flips constantly while
                    // tracking, which would keep resetting a position-mode
                    // integral.
                    left_velocity_feedback: Some(
                        Pid::new(0.0, 0.0, 0.0, None).with_mode(PidMode::Velocity),
                    ),
                    right_velocity_feedback: Some(
                        Pid::new(0.0, 0.0, 0.0, None).with_mode(PidMode::Velocity),
                    ),
                    wheel_diameter: 3.25,
                    track_width: 10.297218,
                    max_velocity: 0.0,
                },
            ),
            // TODO: set the tracking-wheel geometry (wheel diameter and offset, in inches).
            WheeledTracking::new(
                (0.0, 0.0),
                0.0.deg(),
                [TrackingWheel::new(forwards_enc, 0.0, 0.0, None)],
                [TrackingWheel::new(sideways_enc, 0.0, 0.0, None)],
                Some(imu),
            ),
        ),
        controller: peripherals.primary_controller,
    }
    .compete()
    .await;
}
