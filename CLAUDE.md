This is a project made for a V5RC Robot for the team 75551A under GRSF (global robotics and science foundation) https://library.globalrobotics.org/hc/en-us/categories/51338081311764-General
This branch (vexide-evian) is written in Rust and uses vexide 0.8.0 https://github.com/vexide/vexide with the tutorials found here https://vexide.dev/docs/ and the API documentation found here https://docs.rs/vexide/0.8.0/vexide/
It also uses evian 0.3.0-rc.1 from the `integration` branch of the fork https://github.com/SerrialError/evian (upstream: https://github.com/vexide/evian). docs.rs only has evian 0.2.0, which is out of date for this branch, so read the fork's source or run `cargo doc --open` for the version actually in Cargo.lock
It also uses autons 0.2.0 https://crates.io/crates/autons (docs.rs failed to build 0.2.0, so `cargo doc --open` is the reliable reference)
The Rust toolchain is pinned in rust-toolchain.toml (nightly-2025-11-26, matching vexide 0.8.0) and everything is built inside the devenv shell: `devenv shell -- cargo v5 build --release`, `cargo clippy`, `cargo test` (host-only tests), `cargo v5 upload`

Follow the aphorisms measure twice cut once, belt and suspenders, KISS (keep it simple stupid), RTFM (read the f*cking manual), etc.
For any contributions you make ensure you are following the GRSF Student-Centered Policy https://library.globalrobotics.org/hc/en-us/articles/51372675292820-Student-Centered-Policy

To do that at the top of any file which you make changes of note that you made changes with which commit and/or PR as well as your model in the form

```rust
// Note: AI credit in part written by MODEL in 
// PRs/commits
```

The note only needs to say that AI was used (the model and the PRs/commits). It does not need to describe how much of the file was changed or written by AI, or what parts. If more than one model was used, give each model its own note.

You should only make this note in files that "matter" and represent code that will be used on the robot itself. For example something like devenv.nix or the CI workflow does not need AI attribution. Similarly this document: CLAUDE.md does not require attribution.

Ensure that any time the project is updated or any libraries or anything change this is kept up to date and ensured that everything is correct
