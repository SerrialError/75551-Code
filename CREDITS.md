# Credit Summary

This file is the Credit Summary that the
[GRSF Student-Centered Policy](https://library.globalrobotics.org/hc/en-us/articles/51372675292820-Student-Centered-Policy)
asks for. The policy treats code from a generative AI tool as **outside code**.
The team has to adapt it, test it and understand it, and credit it where it
appears in the code and again here. Each AI-written file or block also has an
`AI credit` comment in the source.

All AI work on this branch was done with Claude Opus 5.5 (made by Anthropic)
through T3 Code. The model for each commit comes from its `Co-Authored-By`
trailer and the T3 Code thread it was made in.

## AI-written code on `main`

| Commit(s) | Date | Model | What the AI wrote |
|---|---|---|---|
| c9b64f3 | 2026-12-02 | Claude Opus 5.5 | Added missing `#include`s to `intake.hpp`. That file was later deleted. |
| 96186b0 | 2026-12-02 | Claude Opus 5.5 | Ran the PROS kernel 4.2.3 / liblvgl 8.3.9 upgrade with `pros c upgrade` and removed okapilib. The vendored PROS and liblvgl files are official PROS code, not AI-written. |
| b4d2c6a | 2026-12-02 | Claude Opus 5.5 | `.github/workflows/build.yml` and the pinned ARM toolchain in `devenv.nix` |
| 94457ff, 49fb988, 1e832c6 (PR #21) | 2026-12-04 | Claude Opus 5.5 | `include/lift.hpp`, `src/lift.cpp`: PID lift with presets and manual control; intake and pneumatics removed |
| ff21733, 8247d56 (PR #21) | 2026-12-04 | Claude Opus 5.5 | `include/claw.hpp`, `src/claw.cpp`: motorized claw, later simplified to timed spins |
| cadde1a, AI part (PR #21) | 2026-12-04 | Claude Opus 5.5 | `src/autons.cpp` (`move_slight`, `nothing`, `toggle_manipulate`), the auton selector entries, `SKILLS_*` constants, the LF line-ending conversion, `.editorconfig`, and the `scan-build` / `compile_commands.json` changes in `devenv.nix`. A student edited this work before committing it. |

## Student-written code

Student-written: the port numbers (a30b324, 56fbc0f), the lift button remap
(204ce39), the comments in `lift.cpp` (cadde1a), the README (fef28f6), and
other commits that have no `Co-Authored-By: Claude` trailer.

## Other outside sources

- [EZ-Template](https://ez-robotics.github.io/EZ-Template/) 3.2.2: library
  and example project. Most of `src/main.cpp`, `src/auton-examples.cpp`,
  `src/constants.cpp` and `include/autons.hpp` come from its example code.
- PROS kernel 4.2.3 and liblvgl 8.3.9: official PROS starting point.
- `include/okapi/api/units/`: unit headers from OkapiLib, kept because
  EZ-Template needs them.
