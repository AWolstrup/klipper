# Klipper — Virtual PQR Motion Planning

## Objective

Implement virtual PQR motion-planning coordinates in Klipper for externally calculated multi-axis 3D printing.

Example G-code:

```
G1 X100 Y100 Z50 A30 C45 P20 Q30 R10 E5 F1200
```

- XYZAC represent physical machine-axis positions.
- PQR represent the Cartesian nozzle-tip position relative to the workpiece.
- E represents extrusion.
- F represents the desired nozzle velocity in PQR space.

PQR must exist entirely in software, without associated steppers, motor drivers or pins. Inverse kinematics are performed externally by the G-code generator.

## Implementation constraints

- Make the implementation as small and simple as possible.
- Modify as few existing files and lines as possible.
- Reuse existing Klipper functionality wherever possible.
- Avoid unrelated refactoring, formatting changes and new dependencies.
- Preserve normal Klipper behaviour when the feature is disabled.
- Do not modify MCU firmware or C-based step generation unless absolutely necessary.
- Inspect the actual repository source before implementing changes.

## Functional requirements

### 1. G-code parsing

Add an optional `pqr_motion_planning: True` setting under `[printer]`, disabled by default.

When enabled:

- Parse PQR separately from the physical axis map.
- Treat PQR as absolute coordinates, independent of G90/G91.
- Require all three coordinates when specifying PQR.
- Support `G92 P... Q... R...` to initialise or reset the virtual position without affecting physical coordinates.
- Reject conflicting physical PQR axis registrations.
- Reject malformed or non-finite PQR values.
- Update virtual position only after a move is successfully accepted.

Moves without PQR should retain standard Klipper behaviour. Invalidate the stored PQR position following untracked physical movements, homing or other operations that invalidate its correspondence with machine position. Require reinitialisation before resuming PQR moves.

### 2. Distance calculation

For PQR-controlled moves, replace the standard XYZ planning distance with:

```
move_d = sqrt(dP**2 + dQ**2 + dR**2)
```

Maintain two separate vectors:

```
planning_r = [dP, dQ, dR] / move_d
axes_r = physical_axis_displacements / move_d
```

Use `planning_r` for nozzle-space junction calculations and `axes_r` for existing physical motor interpolation.

Allow nozzle translation generated entirely by rotary-axis movement.

### 3. Junction velocity

Modify `Move.calc_junction()` to use the normalised PQR vectors instead of physical XYZ vectors when calculating junction angles between PQR moves.

Reuse Klipper's existing junction deviation, square corner velocity and lookahead algorithms.

Force zero junction velocity when transitioning between standard and PQR-controlled motion.

### 4. Physical machine limits

Preserve physical position, velocity, acceleration and junction constraints.

For physical XYZ, account for the ratio between machine displacement and PQR distance when enforcing velocity and acceleration limits.

Also constrain junction velocity according to changes in physical displacement ratios, using the existing square corner velocity setting as a conservative physical XYZ instantaneous velocity-change limit.

Reuse upstream `MANUAL_STEPPER GCODE_AXIS` functionality and its velocity, acceleration and instantaneous corner velocity limits for A and C.

Do not assume a straight PQR trajectory necessarily corresponds to smooth physical motor motion.

### 5. Extrusion

Calculate extrusion ratios using PQR distance.

Review extrusion-only move detection and pressure advance eligibility so that genuine nozzle translation is correctly recognised even when physical XY displacement is zero.

Preserve existing extrusion safety checks and synchronisation.

### 6. Edge cases and scope

For the initial implementation:

- Target Cartesian XYZ kinematics with additional A/C motor axes.
- Reject PQR-controlled moves with active movement transforms, such as bed mesh.
- Preserve standard extrusion-only moves and retractions.
- Reject nonzero PQR displacement without corresponding physical machine motion.
- Reject zero-distance PQR moves involving physical machine motion. Such moves should use standard motion planning followed by PQR reinitialisation.
- Avoid division by zero and invalid motion profiles.

Do not implement internal inverse kinematics, orientation interpolation or additional coordinate transformations.

## Expected files

Aim to limit firmware modifications to:

- `klippy/extras/gcode_move.py`
- `klippy/toolhead.py`
- `klippy/kinematics/extruder.py`

Only modify additional files when strictly necessary, with justification.

## Testing

Run existing relevant Klipper tests and add minimal regression tests covering:

- Unchanged standard XYZ behaviour.
- PQR-based distance and move timing.
- Straight and angled PQR junctions.
- Physical axis limits.
- Synchronous XYZAC and extrusion movement.
- Invalid PQR input and position initialisation.
- Transitions between standard and PQR motion.

Verify that the existing step-generation implementation correctly handles non-unit physical XYZ displacement ratios.

Do not claim successful tests that have not been run.

## Documentation

Create a `changes.md` file in the repository root containing:

- A concise implementation summary.
- Every modified file and function.
- What was changed and why it was necessary.
- Configuration and G-code usage examples.
- Testing performed and results.
- Known limitations and assumptions.
- Justification for modifications outside the expected files.

## Final requirement

Implement the changes directly in the repository. Prioritise the smallest correct, maintainable implementation over a more general or feature-rich architecture.

Review the final Git diff and remove all unnecessary modifications.