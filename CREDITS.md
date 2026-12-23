# Credit Summary

This file is the Credit Summary that the
[GRSF Student-Centered Policy](https://library.globalrobotics.org/hc/en-us/articles/51372675292820-Student-Centered-Policy)
asks for. The policy treats code from a generative AI tool as **outside code**.
The team has to adapt it, test it and understand it, and credit it where it
appears in the code and again here. Each AI-written file or block also has an
`AI credit` comment in the source.

All AI work on this branch was done with Claude (made by Anthropic) through
T3 Code. The model for each commit comes from its `Co-Authored-By` trailer
and the T3 Code thread it was made in.

## AI-written code on `vexide-evian`

| Commit(s) | Date | Model | What the AI wrote |
|---|---|---|---|
| 3951be9 | 2026-08-23 | Claude Opus 4.8 | Nix devenv shell: `devenv.nix`, `devenv.yaml`, `.envrc`, `.gitignore`, `rust-toolchain.toml` |
| de883b6 | 2026-08-29 | Claude Opus 4.8 | `src/velocity_differential.rs` (cascaded velocity controller), the feedback/feedforward renames and comment trimming, and its wiring in `main.rs` |
| 7899150 | 2026-09-02 | Claude Opus 4.8 | `src/sysid.rs` voltage-staircase collector with Desmos output, and its wiring in `main.rs` |
| 5591971 (part) | 2026-09-02 | Claude Opus 4.8 | sysid: run each level forward then reverse, 1000 ms default hold |
| 2a716b8 (PR #16), 30ea535 | 2026-09-12 | Claude Opus 4.8 | sylib-style velocity estimator: `filters.rs`, `velocity_estimator.rs`, `sensor.rs`, `motor_velocity.rs`, plus the drivetrain, sysid and `main.rs` wiring |
| 727d5e0, b768ef7, 644ee19 | 2026-09-19 | Claude Opus 5 | Removed `DRIVE_GEARSET`; GitHub Actions CI (`.github/workflows/ci.yml`) |
| 28e2015 (PR #17) | 2026-09-20 | Claude Opus 5 | `motion_profile.rs` `follow`, `profiles.rs`, `profiles/example.rs`, `TankVelocity` / `drive_sides` in `velocity_differential.rs`, and the steer sign fix in teleop |
| 7cb7497 (PR #20) | 2026-09-20 | Claude Opus 5 | `follow_logged` with Desmos velocity output; the `desmos.rs` module; `LOG_PROFILE` |
| c57e808, 0d62464, 0eb2975, fc550a5, 6d17072 | 2026-09-30 | Claude Opus 5.5 | Paced Desmos printing, list-length headers, sysid for any number of motor groups, `int_list`, combined-list Desmos template |
| f26469c | 2026-11-08 | Claude Opus 5.5 | Update to the latest evian `integration` (`PidMode`, `AngularPid` removed) |

## Student-written code

Student-written: the vexide/evian project setup (fcb65f4, 404337c), the
starting evian config in `main.rs` (2f51c2c), the drive cleanup (3462010), the
ports, gear ratio, wheel and track-width constants (f5b4e5d, 0bf0ca7), the
direction-probe removal (fa6e26d), the CI concurrency settings (a36c61c), and
other commits that have no `Co-Authored-By: Claude` trailer.

## Other outside sources

- [evian](https://github.com/SerrialError/evian) and [vexide](https://vexide.dev/): libraries the code is built on.
- [sylib velocity estimation write-up](https://sylvie.fyi/sylib/docs/db/d8e/md_module_writeups__velocity__estimation.html): the design the velocity estimator follows.
- vmplib: generates the motion profiles in `src/profiles/`.
