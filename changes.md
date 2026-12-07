# Virtual PQR motion planning

## Summary

Added opt-in, software-only PQR coordinates for externally calculated Cartesian
XYZ machines with additional motor axes. PQR never enter the physical axis map
and have no steppers, pins or MCU resources. Existing moves remain unchanged
when the option is omitted or false.

For a translating PQR move, `move_d = sqrt(dP*dP + dQ*dQ + dR*dR)`.
`planning_r` contains its normalised PQR direction; `axes_r` contains physical
XYZ, extrusion and extra-axis displacements divided by that distance. Existing
lookahead, junction deviation, trapezoid queues and step generation are reused.
No MCU firmware or C source was changed.

Reviewed against upstream `f7e0207c` and `prompt.md`. Corrected acceptance of
malformed coordinate suffixes such as `P0foo`, overflow of squared XYZ/E/A/C
junction limits for tiny displacement ratios, and position updates before
junction acceptance. Physical ratio-change norms now avoid underflow, including
when square corner velocity is zero. Removed a redundant speed clamp and skipped
physical-correspondence checks when PQR planning is disabled.

## Modified files and functions

### `klippy/extras/gcode_move.py`

- `GCodeMove.__init__`: reads the optional printer setting for parsing and
  reserved-axis validation.
- `GCodeMove._parse_pqr` (new): requires a complete, finite PQR triplet; rejects
  malformed tokens, including alphabetic values and numeric suffixes split into
  multi-letter parameter names by the existing parser.
- `GCodeMove.cmd_G1`: parses PQR separately and passes the absolute virtual
  endpoint to the toolhead. Ordinary moves still use the existing transform path.
- `GCodeMove.cmd_G92`: initialises/resets PQR. A PQR-only reset leaves physical
  G-code offsets unchanged; explicitly supplied XYZE retain their usual meaning.

### `klippy/toolhead.py`

- `Move.__init__`: accepts optional PQR displacement, calculates the separate
  planning vector, keeps rotary-only nozzle translation kinematic, and limits
  physical XYZ velocity/acceleration using their displacement ratio magnitude.
  Rejects unusable distances and non-finite physical ratios.
- `Move.limit_speed`: guards PQR limits against zero/invalid speeds. Squares
  limits by multiplication, so excessively large, nonbinding limits become
  infinity and leave the existing finite cruise limit intact. This removes the
  need to clamp and square-root that limit on each call.
- `Move.calc_junction`: uses PQR directions between PQR moves and forces a stop
  at standard/PQR transitions. Also bounds the magnitude of the physical XYZ
  velocity change by square corner velocity, including changes in physical
  displacement magnitude or direction on straight nozzle paths. Retains the
  lower square corner velocity across a runtime setting change. Existing
  extruder/manual-stepper junction constraints still apply. Uses a stable
  physical ratio-change norm and overflow-safe squaring of the resulting limit.
- `ToolHead.__init__`: reads the disabled-by-default option, initialises virtual
  state, rejects unsupported kinematics/dual carriage, and registers homing and
  motor-off invalidation callbacks.
- `ToolHead.invalidate_pqr_position` (new): clears the virtual correspondence.
- `ToolHead.move`: checks initialisation, rejects active G-code movement
  transforms, validates finite endpoints/feedrate and physical/PQR displacement
  correspondence, runs the existing physical/extruder/extra-axis checks, and
  commits virtual position only after lookahead junction acceptance.
  Correspondence checks are skipped when the option is disabled. Standard
  physical movements invalidate PQR; pure extrusion/retraction preserves it.
  Rejected moves do not advance virtual position.
- `ToolHead.set_position`, `ToolHead.drip_move`, `ToolHead.set_extruder`,
  `ToolHead.add_extra_axis`, `ToolHead.remove_extra_axis`,
  `ToolHead._handle_shutdown`: invalidate correspondence on machine-position,
  homing, active-extruder or axis-registration changes and shutdown. Axis addition
  also rejects physical P/Q/R registrations before changing the axis list.

### `klippy/kinematics/extruder.py`

- `PrinterExtruder.check_move`: recognises PQR translation even with no physical
  XY displacement. Extrusion ratios/cross-section checks use PQR distance;
  temperature protection and retraction/extrude-only limits remain active.
- `PrinterExtruder.process_move`: permits pressure advance during positive
  extrusion accompanying PQR translation, including rotary-only movement.
  Uses the existing synchronous motion queue.
- `PrinterExtruder.calc_junction`: squares the existing instantaneous velocity
  limit by multiplication, allowing a nonbinding limit to overflow to infinity
  instead of raising an exception for a tiny extrusion ratio change.

### Necessary changes outside the three expected source files

- `klippy/extras/manual_stepper.py`: `ManualStepper.command_with_gcode_axis`
  rejects P/Q/R before setting registration state, so a rejected registration
  does not leave a partially registered manual stepper. `do_set_position` and
  `_submit_move` invalidate PQR for standalone manual position changes/movement.
  These operations bypass `ToolHead.move`; its checks cannot catch them.
  `calc_junction` uses the same overflow-safe multiplication as the extruder.
  Existing A/C velocity, acceleration, range and instantaneous corner velocity
  formulas are retained. This small numeric correction is needed to keep
  finite PQR moves with almost stationary rotary axes from failing in lookahead.
- `klippy/extras/force_move.py`: `ForceMove.manual_move` invalidates PQR before
  direct stepper movement, including `FORCE_MOVE` and `STEPPER_BUZZ`, which also
  bypass the normal toolhead move path.
- `klippy/extras/stepper_enable.py`:
  `PrinterStepperEnable.set_motors_enable` invalidates PQR when disabling motors.
  The existing global motor-off event does not cover individual
  `SET_STEPPER_ENABLE` commands. Invalidation is conservative, including an
  extruder-only disable.
- `test/test_pqr_motion.py` (new): `PQRTest.setUp`, `run_gcode` and `move` provide
  small host fixtures around the actual parser, planner, Cartesian checks,
  extruder and manual-stepper methods. Twelve regression methods cover:
  `test_standard_motion_and_disabled_parsing`,
  `test_pqr_distance_timing_and_absolute_coordinates`,
  `test_junctions_and_mode_transitions`,
  `test_physical_limits_and_discontinuous_ratios`,
  `test_rotary_translation_extrusion_and_synchronisation`,
  `test_extrusion_only_and_retractions`,
  `test_tiny_junction_ratios`,
  `test_feed_extrusion_scaling_and_offsets`,
  `test_invalid_input_and_initialisation`,
  `test_untracked_moves_transforms_and_axis_reservation`,
  `test_position_homing_forced_moves_and_motor_disable`, and
  `test_c_step_generation_nonunit_ratios`.
- `test/klippy/pqr_motion.cfg`, `test/klippy/pqr_motion.test` (new): an existing
  Cartesian/extruder fixture extended with A/C steppers and PQR commands, for
  the standard Klippy file-output regression runner.
- `changes.md` (new): this requested implementation and validation record.

## Configuration and usage

Use existing Cartesian XYZ, extruder and `[manual_stepper rotary_a]` /
`[manual_stepper rotary_c]` hardware configurations, with their own real pins:

```ini
[printer]
kinematics: cartesian
max_velocity: 100
max_accel: 1000
max_z_velocity: 5
max_z_accel: 100
square_corner_velocity: 5
pqr_motion_planning: True
```

```gcode
G28
MANUAL_STEPPER STEPPER=rotary_a GCODE_AXIS=A LIMIT_VELOCITY=30 LIMIT_ACCEL=300 INSTANTANEOUS_CORNER_VELOCITY=1
MANUAL_STEPPER STEPPER=rotary_c GCODE_AXIS=C LIMIT_VELOCITY=20 LIMIT_ACCEL=200 INSTANTANEOUS_CORNER_VELOCITY=1
G90
G1 X90 Y90 Z45 A20 C35 F1200
G92 P0 Q0 R0
G1 X100 Y100 Z50 A30 C45 P20 Q30 R10 E0.5 F1200
# PQR remain absolute even with relative physical coordinates:
G91
G1 X1 A1 P21 Q30 R10 E0.01
G90
G1 E0.4                     ; ordinary retraction preserves PQR
G1 X110                     ; ordinary physical movement invalidates PQR
G92 P25 Q30 R10             ; externally known nozzle position at this point
G1 X120 P35 Q30 R10 F1200
```

Extrusion in the example assumes a heated, enabled extruder with appropriate
filament/nozzle settings. Feedrate uses the normal mm/min convention and M220
scaling, interpreted as PQR nozzle speed on translating PQR moves. Physical A/C
units and limits remain those of their manual steppers. Configure explicit A/C
limits as above; their upstream default registration limits are very large.

Always initialise all three virtual coordinates after homing, standalone
machine movement, position resets, motor disabling, extruder changes or axis
registration changes. `G92 P... Q... R...` declares a known correspondence; it
does not move or home any motors.

## Testing performed

Review validation ran on Python 3.12 in `/tmp/klipper-pqr-venv`, using the
existing MCU dictionary at `/tmp/klipper-pqr-dict/atmega2560.dict` and the actual
C helper library. Commands below use that environment's Python interpreter.

```sh
python -m unittest discover -s test -p test_pqr_motion.py -v
```

Result: all 12 tests passed. Checks include exact planning distances and timing,
straight/90-degree/reversing junctions, standard/PQR stops, XYZ/Z/A limits,
physical ratio discontinuities, extrusion safety/pressure advance,
initialisation and invalid input, failed-move state preservation, and invalidation
through normal, manual, forced, homing and motor-disable paths. Added review
regressions cover malformed suffixes, tiny XYZ/E/C ratios and zero square corner
velocity, physical P-axis registration with the feature disabled, M220/M221 and
G92 offsets, and integrated XYZAC/extruder trapezoid displacements.

The C regression sends physical XYZ ratios `(2, 0.5, 0)` through the unchanged
trapq, Cartesian iterative solver and step compressor. It verifies final
positions `(20, 5, 0)` and step counts `(2000, 500, 0)` at 0.01 mm/step.

```sh
python scripts/test_klippy.py -d /tmp/klipper-pqr-dict \
  test/klippy/pqr_motion.test test/klippy/commands.test \
  test/klippy/manual_stepper.test test/klippy/extruders.test \
  test/klippy/pressure_advance.test test/klippy/out_of_bounds.test \
  test/klippy/bed_mesh.test test/klippy/input_shaper.test \
  test/klippy/dual_carriage.test test/klippy/delta_calibrate.test \
  test/klippy/gcode_arcs.test
```

Result: all 11 test files passed, including the new synchronous XYZAC/extrusion
case and existing feature-disabled motion, transforms and other kinematics.
`python klippy/klippy.py --import-test`, the repository whitespace checker and
`git diff --check` also passed.

## Limitations and assumptions

- Only `kinematics: cartesian` without dual carriage is supported when enabled.
  PQR moves reject any installed `gcode_move` movement transform, including a
  bed-mesh transform even if its current correction would be zero.
- The external generator supplies consistent, adequately segmented physical
  coordinates. Each segment interpolates physical XYZAC linearly over a common
  scalar profile; no inverse kinematics, orientation interpolation or internal
  coordinate transformations are performed.
- Existing printer maximum velocity/acceleration bound the nozzle-space profile
  as well as imposing the additional ratio-scaled physical XYZ limits. XYZ
  junctions use the magnitude of physical ratio change, so they can be more
  conservative than normal Cartesian cornering. This does not model machine
  torque, rotary geometry, collisions or nonlinear limits within a segment.
- Nonzero PQR displacement without physical machine displacement is rejected.
  Zero PQR displacement with physical machine movement is also rejected: use
  standard motion, then reinitialise PQR. Zero PQR displacement with only E
  movement uses ordinary extrusion/retraction planning.
- Nonzero PQR distances below 1e-9 mm are rejected to avoid unusable profiles,
  consistent with the existing XYZ motion threshold. Numeric overflow and
  unusable motion limits are rejected; use physically meaningful coordinates.
- PQR are absolute and independent of G90/G91, G-code offsets and saved G-code
  coordinate state. They are not additional M114/GET_POSITION motor axes.
  `RESTORE_GCODE_STATE MOVE=1` invalidates PQR if it moves the machine.
- G-code numeric spelling follows the existing traditional parser: use decimal
  notation, not scientific notation. No parser-wide syntax changes were made.
- Validation used host/file-output motion and actual C step generation. No
  physical printer or Python 2 runtime was tested; the complete MCU build matrix
  and full repository regression suite were not run.
