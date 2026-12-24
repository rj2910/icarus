# Changelog

Releases are git tags on rj2910/icarus. Each one says which Daedalus commit the robot model comes from
and which kokalos commit the `real` ros2_control block comes from (both also in `PROVENANCE.json`).

## 0.4.0 (unreleased)

Model from Daedalus `1ba3c66`, from Daedalus PR #51 (build round 2): the power board, the brake
resistor on its plate, pre-charge, the pelvis leg board and cable drum, the torso trim, the NVIDIA
computer turned (layout C), the bus adapters on the panel and tray, the IMU bracket and new
converters. The ros2_control block is unchanged (kokalos `36dfae4`). Daedalus PRs #45 and #49–57,
also since 0.3.0, don't touch the model.

- **Mass:** 41.65 kg of drawn parts (was 41.29). The spec estimate is 45.3 kg (was 44.9).
- **Model:** only three links change: pelvis 4.943 → 5.087 kg (+144 g), waist_frame (the torso)
  8.103 → 8.301 kg (+198 g) and waist_bracket 0.187 → 0.202 kg (+15 g). Their inertias and centres of
  mass change with them.
- **Unchanged:** joint names, order, limits and efforts; the motor order; `joints.yaml`; the
  ros2_control xacro.
- **Sim gains:** kd follows the new inertias; kp is unchanged.
- **Meshes:** 2391 STL files (was 2176): 219 new and 4 removed (`driver_board`, `driver_board_hull`,
  `electronics_tray_c31`, `waist_bracket_c31`).
- **checks.json is now regenerated, not copied.** Daedalus's copy was last written at `f5e5b5f` and
  still said 41.18 kg; so did the one in 0.3.0. `tools/sync_from_daedalus.py` now runs Daedalus's
  own `sim/checks.py` on the synced commit and imports what it writes: 41.645 kg, spec estimate
  45.3, and all of load, sweep, stand and mass pass. The sweep and stand results now describe this
  model too.
- **New check:** `tools/check_models.py` fails if checks.json's mass isn't the MJCF's mass or its
  spec estimate isn't the spec's, or if any of its checks failed.
- **Version 0.4.0.**

## 0.3.0 (`df1237a`)

Model from Daedalus `571175e` (Daedalus PR #42: shin covers, battery straps, board spacers and screws).
The ros2_control block is unchanged (kokalos `36dfae4`).

- **Mass:** 41.29 kg of drawn parts (was 41.18). The spec estimate is 44.9 kg (was 45.3): drawn
  parts +10 % for fasteners, bearings and wiring. The flat 0.5 kg cover allowance is gone, because
  the shin covers are now drawn.
- **Model:** the shank links get heavier, 3.727 → 3.769 kg each, and the torso 8.080 → 8.103 kg.
  Their inertias change with them; nothing else in the model changed.
- **Unchanged:** joint names, order, limits and efforts; the motor order; `joints.yaml`;
  the ros2_control xacro. Pins need no other change.
- **Sim gains:** kd changes in the fourth significant figure, because it follows the link inertia;
  kp is unchanged.
- **Meshes:** 2176 STL files (was 2143): 33 new meshes for the shin covers, battery straps and
  board spacers, and others re-exported.
- The package version is now 0.3.0 in `pyproject.toml`, both `package.xml` files and `setup.py`.
  Until now they said 0.1.0.

## 0.2.0 (`7c26c91`)

- **ros2_control:** kokalos's block gains `kp` and `kd` command interfaces on the 23 MyActuator
  motors: per-cycle MIT gains, where NaN keeps the configured gains. It was copied at kokalos
  `36dfae4` and is identical at `24f9b75`. `hardware:=mock` mirrors them.
- **Model:** unchanged from 0.1.0.

## 0.1.0 (`4bab530`)

First release.

- **Model:** from Daedalus `f5e5b5f`, with the motor peaks from MyActuator's parameter sheets and
  Daedalus PRs #18 and #27. 41.18 kg drawn, spec estimate 45.3 kg.
- **ros2_control:**
  - `mock` and `real` work in motor space; `real` is kokalos `f5180d7`'s block (`reply_age` state
    interface).
  - `mujoco` works in joint space.
  - Everything runs at 500 Hz.
