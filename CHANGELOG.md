# Changelog

All notable changes to this project will be documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.1.0/),
and this project adheres to [Semantic Versioning](https://semver.org/spec/v2.0.0.html).

Releases are available on the [github repository](https://github.com/loco-3d/linear-feedback-controller/releases).

## [Unreleased]

- PDController: fix the error on continuous joints
- fix the introspection of the base orientation and angular velocity
- fix compiler warnings, build the tests as C++20

## [4.1.0] - 2026-10-30

- add optional MPC command-delay compensation
- fix compatibility with ros2_control 6.12.0
- CI: add lyrical in ROS & Nix
- CI: drop kilted in Nix

## [4.0.4] - 2026-07-28

- add missing include for `std::cerr`

## [4.0.3] - 2026-07-17

- fix changelog

## [4.0.2] - 2026-07-17

- add release script
- fix compatibility with ament_index 1.14.1

## [4.0.1] - 2026-06-02

- fix 4.0.0 release (missing merge)

## [4.0.0] - 2026-06-02

- PDController: use pinocchio::difference in pd controller to handle SO2 joint
- drop removed parameter_traits, add missing libexpected_dev

## [3.2.0] - 2026-04-09

- implement continuous joint support
- add JointModelRevoluteUnalignedb for tiago pro

## [3.1.0] - 2026-03-11

- add support for rolling

## [3.0.1] - 2025-11-04

- add jrl_cmakemodules to package.xml

## [3.0.0] - 2025-10-23

## added

- A passthrough_controller to simulate controllers on partial interface sets.
  Example in a certain robot there is one controller per joint on the robot
  but not in simulation. This passthrough controller helps the user to create
  a seemless interface for both the real robot and the simulation.

## changed

- Breaking API! The in and out interfaces can now be twicked interface by interface.

## [2.0.0] - 2025-04-14

### Changed

- Breaking change: migration ROS2
- Splitting the ROS vs none ROS part of the code.

### Added

- Added unit-test for the math.

## [1.0.2] - 2023-04-03

### Added

- pal_statistics introspection.
- computation of the ZMP in the controller for debugging
- computation of the position of the pendulum base fro debugging.
- computation of the CoM acceleration from the measured forces.

## [1.0.1] - 2023-03-21

### Fixed

- Fix the averaging filter implementation.

### Changed

- Update the usage of the Eigen API to save some code lines.

## [1.0.0] - 2023-03-17

### Changed

Remove the msgs package and mv the lfc at the root of the git repository.
msgs are now here: https://github.com/loco-3d/linear-feedback-controller-msgs

## [0.1.0] - 2023-03-17

Implementation of linear-feedback-controller in ROS1 for Talos PAL-Robotics robot.

## Git changelogs

[Unreleased]: https://github.com/loco-3d/linear-feedback-controller/compare/v4.1.0...HEAD
[4.1.0]: https://github.com/loco-3d/linear-feedback-controller/compare/v4.0.1...v4.1.0
[4.0.1]: https://github.com/loco-3d/linear-feedback-controller/compare/v4.0.0...v4.0.1
[4.0.0]: https://github.com/loco-3d/linear-feedback-controller/compare/v3.2.0...v4.0.0
[3.2.0]: https://github.com/loco-3d/linear-feedback-controller/compare/v3.1.0...v3.2.0
[3.1.0]: https://github.com/loco-3d/linear-feedback-controller/compare/v3.0.1...v3.1.0
[3.0.1]: https://github.com/loco-3d/linear-feedback-controller/compare/v3.0.0...v3.0.1
[3.0.0]: https://github.com/loco-3d/linear-feedback-controller/compare/v2.0.0...v3.0.0
[2.0.0]: https://github.com/loco-3d/linear-feedback-controller/compare/v1.0.2...v2.0.0
[1.0.2]: https://github.com/loco-3d/linear-feedback-controller/compare/v1.0.1...v1.0.2
[1.0.1]: https://github.com/loco-3d/linear-feedback-controller/compare/v1.0.0...v1.0.1
[1.0.0]: https://github.com/loco-3d/linear-feedback-controller/compare/v0.1.0...v1.0.0
[0.1.0]: https://github.com/loco-3d/linear-feedback-controller/releases/tag/v0.1.0
