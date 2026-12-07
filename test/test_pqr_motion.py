# Regression tests for virtual PQR planning. Run with the Klippy Python env:
# python -m unittest discover -s test -p test_pqr_motion.py -v
import math
import os
import sys
import tempfile
import unittest
from types import SimpleNamespace
from unittest.mock import Mock

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'klippy'))
import chelper
import gcode
import toolhead
from extras.gcode_move import GCodeMove
from extras.force_move import ForceMove
from extras.manual_stepper import ManualStepper
from extras.stepper_enable import PrinterStepperEnable
from kinematics.cartesian import CartKinematics
from kinematics.extruder import PrinterExtruder


class PQRTest(unittest.TestCase):
    def setUp(self):
        self.events = {}
        self.printer = Mock()
        self.printer.command_error = gcode.CommandError
        self.printer.config_error = gcode.CommandError
        self.printer.get_start_args.return_value = {}
        self.printer.register_event_handler.side_effect = (
            lambda e, cb: self.events.setdefault(e, []).append(cb))
        self.printer.send_event.side_effect = (
            lambda e, *args: [cb(*args) for cb in self.events.get(e, [])])
        self.th = th = toolhead.ToolHead.__new__(toolhead.ToolHead)
        th.printer = self.printer
        th.max_velocity, th.max_accel = 100., 1000.
        th.square_corner_velocity, th.min_cruise_ratio = 5., .5
        th._calc_junction_deviation()
        th.pqr_motion_planning, th.pqr_position = True, None
        th.commanded_pos = [0.] * 6
        th.print_time, th.need_check_pause = 0., 1.e30
        th.lookahead = toolhead.LookAheadQueue()
        th.lookahead.set_flush_time(1.e30)
        th._flush_lookahead = Mock()
        th.kin = CartKinematics.__new__(CartKinematics)
        th.kin.limits = [(0., 200.)] * 3
        th.kin.max_z_velocity, th.kin.max_z_accel = 5., 100.
        self.extruder = ex = PrinterExtruder.__new__(PrinterExtruder)
        ex.name = 'extruder'
        ex.printer, ex.heater = self.printer, SimpleNamespace(can_extrude=True)
        ex.max_e_dist, ex.max_e_velocity, ex.max_e_accel = 50., 20., 500.
        ex.max_extrude_ratio, ex.nozzle_diameter = .2, .4
        ex.filament_area, ex.instant_corner_v = 2.4, 1.
        ex.trapq, ex.trapq_append = None, Mock()
        th.extra_axes = [ex]
        for axis in 'AC':
            ea = ManualStepper.__new__(ManualStepper)
            ea.printer, ea.name = self.printer, 'manual_stepper ' + axis
            ea.commanded_pos = 0.
            ea.axis_gcode_id = axis
            ea.pos_min, ea.pos_max = -180., 180.
            ea.gaxis_limit_velocity, ea.gaxis_limit_accel = 30., 300.
            ea.instant_corner_v, ea.accel = 1., 500.
            ea.trapq, ea.trapq_append = None, Mock()
            th.extra_axes.append(ea)
        self.gc = gcode.GCodeDispatch(self.printer)
        objects = {'gcode': self.gc, 'toolhead': th}
        self.printer.lookup_object.side_effect = lambda n, *a: objects[n]
        config = Mock()
        config.get_printer.return_value = self.printer
        config.getsection.return_value.getboolean.return_value = True
        self.gm = objects['gcode_move'] = GCodeMove(config)
        self.gm._handle_ready()
        self.gm._update_extra_axes()
        self.gc.gcode_handlers = self.gc.ready_gcode_handlers

    def run_gcode(self, line):
        self.gc.run_script_from_command(line)

    def move(self, physical, pqr=None, speed=100.):
        return toolhead.Move(self.th, [0.] * 6, physical, speed, pqr)

    def test_standard_motion_and_disabled_parsing(self):
        self.gm.pqr_motion_planning = self.th.pqr_motion_planning = False
        self.run_gcode('G1 X30 Y40 P99 F600')
        move = self.th.lookahead.get_last()
        self.assertEqual(move.move_d, 50.)
        self.assertEqual(move.axes_r[:3], [.6, .8, 0.])
        self.assertIsNone(move.planning_r)
        self.assertEqual(move.min_move_t, 5.)
        self.run_gcode('G91\nG1 X1 Y2\nG90\nG92 X0')
        self.assertEqual(self.th.commanded_pos[:2], [31., 42.])
        self.assertEqual(self.gm.base_position[0], 31.)
        self.th.lookahead.flush()
        # P remains available as an ordinary motor axis when disabled.
        ea = self.th.extra_axes[-1]
        ea.command_with_gcode_axis(self.gc.create_gcode_command(
            'MANUAL_STEPPER', '', {'GCODE_AXIS': ''}))
        ea.command_with_gcode_axis(self.gc.create_gcode_command(
            'MANUAL_STEPPER', '', {'GCODE_AXIS': 'P'}))
        self.run_gcode('G1 P10')
        self.assertEqual(self.th.commanded_pos[-1], 10.)
        self.assertIsNone(self.th.lookahead.get_last().planning_r)

    def test_pqr_distance_timing_and_absolute_coordinates(self):
        self.run_gcode('G92 P0 Q0 R0\nG91\nG1 X6 P3 Q4 R0 F600')
        move = self.th.lookahead.get_last()
        self.assertEqual(move.move_d, 5.)
        self.assertEqual(move.planning_r, [.6, .8, 0.])
        self.assertAlmostEqual(move.axes_r[0], 1.2)
        self.assertEqual(move.min_move_t, .5)
        moves = self.th.lookahead.flush()
        # No minimum cruise ratio restriction at this low requested speed.
        self.assertAlmostEqual(sum((moves[0].accel_t, moves[0].cruise_t,
                                    moves[0].decel_t)), .512)
        self.run_gcode('G1 X2 P6 Q8 R0')
        self.assertEqual(self.th.commanded_pos[0], 8.)
        self.assertEqual(self.th.pqr_position, (6., 8., 0.))
        base = list(self.gm.base_position)
        self.run_gcode('G92 P10 Q20 R30')
        self.assertEqual(self.gm.base_position, base)
        self.assertEqual(self.th.commanded_pos[0], 8.)

    def test_junctions_and_mode_transitions(self):
        prev = self.move([100., 0., 0., 0., 0., 0.], [100., 0., 0.])
        straight = self.move([100., 0., 0., 0., 0., 0.], [100., 0., 0.])
        straight.calc_junction(prev)
        self.assertEqual(straight.max_start_v2, 100.**2)
        angled = self.move([100., 0., 0., 0., 0., 0.], [0., 100., 0.])
        angled.calc_junction(prev)
        self.assertAlmostEqual(angled.max_start_v2, 5.**2)
        reverse = self.move([100., 0., 0., 0., 0., 0.], [-100., 0., 0.])
        reverse.calc_junction(prev)
        self.assertEqual(reverse.max_start_v2, 0.)
        standard = self.move([100., 0., 0., 0., 0., 0.])
        standard.calc_junction(prev)
        self.assertEqual(standard.max_start_v2, 0.)
        transition = self.move([100., 0., 0., 0., 0., 0.], [100., 0., 0.])
        transition.calc_junction(standard)
        self.assertEqual(transition.max_start_v2, 0.)

    def test_physical_limits_and_discontinuous_ratios(self):
        move = self.move([60., 80., 0., 0., 0., 0.], [10., 0., 0.])
        self.assertAlmostEqual(move.max_cruise_v2, 10.**2)
        self.assertAlmostEqual(move.accel, 100.)
        zmove = self.move([0., 0., 10., 0., 0., 0.], [2., 0., 0.])
        self.th.kin.check_move(zmove)
        self.assertEqual(zmove.max_cruise_v2, 1.)
        self.assertEqual(zmove.accel, 20.)
        prev = self.move([100., 0., 0., 0., 0., 0.], [100., 0., 0.])
        ratio_change = self.move([-100., 0., 0., 0., 0., 0.], [100., 0., 0.])
        ratio_change.calc_junction(prev)
        self.assertEqual(ratio_change.max_start_v2, (5. / 2.)**2)
        self.th.square_corner_velocity = 100.
        changed_limit = self.move([-100., 0., 0., 0., 0., 0.], [100., 0., 0.])
        changed_limit.calc_junction(prev)
        self.assertEqual(changed_limit.max_start_v2, (5. / 2.)**2)
        rotary = self.move([0., 0., 0., 0., 100., 0.], [10., 0., 0.])
        self.th.extra_axes[1].check_move(rotary, 4)
        self.assertEqual(rotary.max_cruise_v2, 3.**2)
        self.assertEqual(rotary.accel, 30.)
        rotary2 = self.move([0., 0., 0., 0., -100., 0.], [10., 0., 0.])
        rotary2.calc_junction(rotary)
        self.assertAlmostEqual(rotary2.max_start_v2, (1. / 20.)**2)

    def test_rotary_translation_extrusion_and_synchronisation(self):
        self.run_gcode('G92 P0 Q0 R0\nG1 A20 C10 E1 P10 Q0 R0 F600')
        move = self.th.lookahead.get_last()
        self.assertTrue(move.is_kinematic_move)
        self.assertEqual(move.axes_r, [0., 0., 0., .1, 2., 1.])
        self.th.lookahead.flush()
        for i, ea in enumerate(self.th.extra_axes, 3):
            ea.process_move(1., move, i)
            args = ea.trapq_append.call_args[0]
            self.assertEqual(args[1:5], (1., move.accel_t, move.cruise_t,
                                         move.decel_t))
        self.assertTrue(self.extruder.trapq_append.call_args[0][9])
        self.extruder.max_extrude_ratio = .05
        with self.assertRaises(gcode.CommandError):
            self.extruder.check_move(move, 3)
        self.extruder.heater.can_extrude = False
        with self.assertRaises(gcode.CommandError):
            self.extruder.check_move(move, 3)

    def test_extrusion_only_and_retractions(self):
        self.run_gcode('G92 P0 Q0 R0\nG1 E1\nG1 E0 P0 Q0 R0')
        move = self.th.lookahead.get_last()
        self.assertFalse(move.is_kinematic_move)
        self.assertEqual(self.th.pqr_position, (0., 0., 0.))
        self.assertLessEqual(move.max_cruise_v2, 20.**2)
        self.assertLessEqual(move.accel, 500.)
        move.set_junction(0., 10.**2, 0.)
        self.extruder.process_move(1., move, 3)
        self.assertFalse(self.extruder.trapq_append.call_args[0][9])
        with self.assertRaises(gcode.CommandError):
            self.run_gcode('G1 E100')

    def test_tiny_junction_ratios(self):
        self.run_gcode('G92 P0 Q0 R0')
        self.th.move([0., 0., 0., 0., 1., 0.], 10., (1., 0., 0.))
        # Small, finite XYZ/E/C changes must not overflow squared limits.
        for index, axis in enumerate((0, 3, 5), 2):
            pos = self.th.get_position()
            pos[axis] = 1.e-160
            pos[4] += 1.
            self.th.move(pos, 10., (float(index), 0., 0.))
            self.assertEqual(self.th.lookahead.get_last().max_start_v2, 100.)
            self.assertEqual(self.th.pqr_position, (float(index), 0., 0.))
        for move in self.th.lookahead.flush():
            self.assertTrue(all(math.isfinite(t) and t >= 0. for t in
                                (move.accel_t, move.cruise_t, move.decel_t)))
        # A zero physical corner limit still detects tiny ratio changes.
        self.th.square_corner_velocity = 0.
        prev = self.move([0., 0., 0., 0., 1., 0.], [1., 0., 0.])
        move = self.move([1.e-200, 0., 0., 0., 1., 0.], [1., 0., 0.])
        move.calc_junction(prev)
        self.assertEqual(move.max_start_v2, 0.)

    def test_feed_extrusion_scaling_and_offsets(self):
        self.run_gcode('M220 S50\nM221 S50\n'
                       'G92 X100 E10 P100 Q100 R100\n'
                       'G1 X110 A10 C5 E11 P110 Q100 R100 F1200')
        move = self.th.lookahead.get_last()
        self.assertEqual(move.move_d, 10.)
        self.assertEqual(move.axes_d, [10., 0., 0., .5, 10., 5.])
        self.assertEqual(move.axes_r[3], .05)
        self.assertEqual(move.min_move_t, 1.)
        self.th.lookahead.flush()
        for i, ea in enumerate(self.th.extra_axes, 3):
            ea.process_move(1., move, i)
            args = ea.trapq_append.call_args[0]
            distance = ((args[11] + args[12]) * args[2] * .5
                        + args[12] * args[3]
                        + args[12] * args[4] * .5)
            self.assertAlmostEqual(distance, move.axes_d[i])

    def test_invalid_input_and_initialisation(self):
        for line in ('G1 X1 P1 Q0 R0', 'G92 P0 Q0', 'G92 Pbad Q0 R0',
                     'G92 PQR0', 'G92 PQ0 R0',
                     'G92 P0foo Q0 R0', 'G92 P0mm Q0 R0',
                     'G92 P0 Q0garbage R0', 'G1 X1 P1 Q0 R0junk',
                     'G92 Pnan Qnan Rnan', 'G92 Pinf Q0 R0',
                     'G92 P1.2.3 Q0 R0', 'G92 P' + '9'*400 + ' Q0 R0'):
            with self.subTest(line=line), self.assertRaises(gcode.CommandError):
                self.run_gcode(line)
            self.assertIsNone(self.th.pqr_position)
        self.run_gcode('G92 P0 Q0 R0')
        for pos, pqr in (([0.]*6, (1., 0., 0.)),
                         ([1., 0., 0., 0., 0., 0.], (0., 0., 0.)),
                         ([1., 0., 0., 0., 0., 0.], (1.e-320, 0., 0.)),
                         ([1., 0., 0., 0., 0., 0.], (math.inf, 0., 0.)),
                         ([201., 0., 0., 0., 0., 0.], (1., 0., 0.)),
                         ([0., 0., 0., 0., 181., 0.], (1., 0., 0.))):
            with self.subTest(pos=pos, pqr=pqr):
                with self.assertRaises(gcode.CommandError):
                    self.th.move(pos, 10., pqr)
                self.assertEqual(self.th.pqr_position, (0., 0., 0.))
                self.assertEqual(self.th.commanded_pos, [0.]*6)
        with self.assertRaises(gcode.CommandError):
            self.run_gcode('G1 X201 P1 Q0 R0')
        self.assertEqual(self.th.pqr_position, (0., 0., 0.))
        self.assertEqual(self.gm.last_position, [0.]*6)

    def test_untracked_moves_transforms_and_axis_reservation(self):
        for line in ('G1 X1', 'G1 A1', 'SET_GCODE_OFFSET X=1 MOVE=1',
                     'SAVE_GCODE_STATE\nG1 X2\nG92 P0 Q0 R0\n'
                     'RESTORE_GCODE_STATE MOVE=1'):
            self.run_gcode('G92 P0 Q0 R0\n' + line)
            self.assertIsNone(self.th.pqr_position)
        self.run_gcode('G92 P0 Q0 R0')
        self.gm.move_transform = object()
        with self.assertRaises(gcode.CommandError):
            self.run_gcode('G1 X3 P1 Q0 R0')
        self.gm.move_transform = None
        self.run_gcode('G92 P0 Q0 R0')
        self.th.manual_move([4., None, None], 10.)
        self.assertIsNone(self.th.pqr_position)
        for axis in 'PQR':
            ea = self.th.extra_axes[1]
            ea.axis_gcode_id = None
            ea.printer = self.printer
            cmd = self.gc.create_gcode_command('MANUAL_STEPPER', '',
                                               {'GCODE_AXIS': axis})
            with self.assertRaises(gcode.CommandError):
                ea.command_with_gcode_axis(cmd)
            self.assertIsNone(ea.axis_gcode_id)
            with self.assertRaises(gcode.CommandError):
                self.th.add_extra_axis(SimpleNamespace(
                    get_axis_gcode_id=lambda: axis), 0.)

    def test_position_homing_forced_moves_and_motor_disable(self):
        ffi, lib = chelper.get_ffi()
        self.th.trapq = ffi.gc(lib.trapq_alloc(), lib.trapq_free)
        self.th.flush_step_generation = Mock()
        self.th.get_last_move_time = Mock(return_value=1.)
        self.th.dwell = Mock()
        self.th.kin.set_position = Mock()
        self.run_gcode('G92 P0 Q0 R0')
        self.th.set_position([0.] * 6)
        self.assertIsNone(self.th.pqr_position)
        self.run_gcode('G92 P0 Q0 R0')
        self.th.motion_queuing = Mock()
        self.th._process_lookahead = Mock()
        self.th._drip_load_trapq = Mock(return_value=(1., 2.))
        self.th.drip_move([1., 0., 0., 0.], 10., Mock())
        self.assertIsNone(self.th.pqr_position)
        self.run_gcode('G92 P0 Q0 R0')
        force = SimpleNamespace(printer=self.printer, stepper_kinematics=None,
                                trapq=None, trapq_append=Mock(),
                                motion_queuing=Mock())
        ForceMove.manual_move(force, Mock(), 1., 10.)
        self.assertIsNone(self.th.pqr_position)
        self.run_gcode('G92 P0 Q0 R0')
        ea = self.th.extra_axes[1]
        ea.printer, ea.rail = self.printer, Mock()
        ea.do_set_position(0.)
        self.assertIsNone(self.th.pqr_position)
        self.run_gcode('G92 P0 Q0 R0')
        ea.trapq_append, ea.motion_queuing = Mock(), Mock()
        ea._submit_move(1., 1., 10., 100.)
        self.assertIsNone(self.th.pqr_position)
        self.run_gcode('G92 P0 Q0 R0')
        enable = PrinterStepperEnable.__new__(PrinterStepperEnable)
        enable.printer = self.printer
        motor = Mock()
        motor.is_motor_enabled.return_value = True
        enable.enable_lines = {'stepper_x': motor}
        enable.set_motors_enable(['stepper_x'], False)
        self.assertIsNone(self.th.pqr_position)

    def test_c_step_generation_nonunit_ratios(self):
        ffi, lib = chelper.get_ffi()
        tq = ffi.gc(lib.trapq_alloc(), lib.trapq_free)
        move = self.move([20., 5., 0., 0., 0., 0.], [10., 0., 0.], 10.)
        move.set_junction(0., 100., 0.)
        lib.trapq_append(tq, 1., move.accel_t, move.cruise_t, move.decel_t,
                         0., 0., 0., *move.axes_r[:3],
                         move.start_v, move.cruise_v, move.accel)
        parts = ffi.new('struct pull_move[3]')
        self.assertEqual(lib.trapq_extract_old(tq, parts, 3, 0., 3.), 3)
        for axis, expected in (('x', 20.), ('y', 5.), ('z', 0.)):
            # trapq_extract_old returns segments in reverse time order.
            part = parts[0]
            dist = (part.start_v + .5*part.accel*part.move_t)*part.move_t
            end = getattr(part, 'start_' + axis) + getattr(part, axis+'_r')*dist
            self.assertAlmostEqual(end, expected)
        # Run the unchanged iterative solver and step compressor as well.
        with tempfile.TemporaryFile() as output:
            sq = lib.serialqueue_alloc(output.fileno(), b'f', 0, b'pqr')
            mgr = lib.steppersyncmgr_alloc()
            try:
                ss = lib.steppersyncmgr_alloc_steppersync(mgr)
                lib.steppersync_setup_movequeue(ss, sq, 32)
                steppers = []
                for i in range(3):
                    coeffs = [float(i == j) for j in range(3)]
                    sk = ffi.gc(lib.cartesian_stepper_alloc(*coeffs), lib.free)
                    lib.itersolve_set_trapq(sk, tq, .01)
                    se = lib.steppersync_alloc_syncemitter(ss, b'pqr', 1)
                    lib.syncemitter_set_stepper_kinematics(se, sk)
                    sc = lib.syncemitter_get_stepcompress(se)
                    lib.stepcompress_fill(sc, i, 0, 1, 2)
                    lib.stepcompress_set_last_position(sc, 0, 0)
                    steppers.append((sk, sc))
                lib.steppersync_set_time(ss, 0., 1000000.)
                self.assertEqual(lib.steppersyncmgr_gen_steps(mgr, 3., 3., 0.),
                                 ffi.NULL)
                for (sk, sc), expected in zip(steppers, [20., 5., 0.]):
                    self.assertAlmostEqual(
                        lib.itersolve_get_commanded_pos(sk), expected)
                    self.assertEqual(lib.stepcompress_find_past_position(
                        sc, 3000000), round(expected / .01))
            finally:
                lib.steppersyncmgr_free(mgr)
                lib.serialqueue_free(sq)


if __name__ == '__main__':
    unittest.main()
