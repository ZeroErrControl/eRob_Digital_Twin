"""Start confirmation and same-target resend for job set-points (V2.1.0-rc4, 2026-11-04).

10-29 hardware signature: the drive acknowledges a PP set-point (bit12) but the trajectory never starts;
0x6062 stays at the previous target and the joint does not move. Jobs now confirm the start of every
segment and resend the same absolute target at most twice. Memory SDO plant (fake clock) plus the
offline virtual drive; never opens hardware."""
import contextlib
import io
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

from test_pp_discrete import Clock, fixture, run_mover, co, jobs
import virtual_drive

CRITERIA = {'position_window_count': 1, 'stable_tolerance_count': 1, 'stable_seconds': .2,
            'timeout_s': 10., 'speed_tolerance_count_s': 1}


def mover(s, node=11, points=(1500,), **criteria):
    m = jobs.Mover(s, node, [jobs.parse_point(str(p)) for p in points], 1, dict(CRITERIA, **criteria), 1000.)
    m.q0 = 1000
    m.profile = {}
    return m


def controls(plant):
    return [v for _, i, v in plant.writes if i == 0x6040]


def targets(plant):
    return [v for _, i, v in plant.writes if i == 0x607a]


class StartCheckTests(unittest.TestCase):
    def test_jobs_default_to_immediate_handshake_and_confirm_start(self):
        c = Clock(); s, p = fixture(c)
        with patch.object(co, 'time', c), patch.object(jobs, 'time', c):
            m = mover(s); run_mover(m, c)
        segment = m.segments[0]
        self.assertTrue(m.done)
        self.assertEqual(segment['pp_update_mode'], 'immediate')
        self.assertEqual(controls(p[11]), [47, 63, 47])
        self.assertEqual(targets(p[11]), [1500])
        self.assertEqual(segment['pp_retriggers'], [])
        self.assertTrue(segment['start_check']['required'])
        self.assertEqual(segment['start_check']['signal'], 'demand')
        self.assertLess(segment['start_check']['confirmed_after_setpoint_s'], .2)
        self.assertEqual(m.summary(1)['pp_retriggers'], 0)

    def test_acknowledged_but_not_started_setpoint_is_resent_once(self):
        c = Clock(); s, p = fixture(c); p[11].stall_at = {1}
        with patch.object(co, 'time', c), patch.object(jobs, 'time', c):
            m = mover(s); run_mover(m, c)
        segment = m.segments[0]
        self.assertTrue(m.done)
        self.assertEqual(segment['result'], 'ok')
        self.assertEqual(targets(p[11]), [1500, 1500])
        self.assertEqual(controls(p[11]), [47, 63, 47, 47, 63, 47])
        self.assertEqual([r['attempt'] for r in segment['pp_retriggers']], [1])
        resend = segment['pp_retriggers'][0]
        self.assertGreaterEqual(resend['since_accepted_s'], jobs.PP_START_CHECK_S)
        self.assertLess(resend['since_accepted_s'], jobs.PP_START_CHECK_S + .2)
        self.assertEqual((resend['demand'], resend['position']), (1000, 1000))
        self.assertIn('setpoint_acknowledged', resend)
        self.assertEqual(segment['actual_at_arrival'], 1500)
        self.assertLess(segment['arrival_s'], CRITERIA['timeout_s'])
        self.assertEqual(m.summary(1)['pp_retriggers'], 1)

    def test_two_stalls_recover_on_the_second_resend(self):
        c = Clock(); s, p = fixture(c); p[11].stall_at = {1, 2}
        with patch.object(co, 'time', c), patch.object(jobs, 'time', c):
            m = mover(s); run_mover(m, c)
        self.assertTrue(m.done)
        self.assertEqual(targets(p[11]), [1500, 1500, 1500])
        self.assertEqual([r['attempt'] for r in m.segments[0]['pp_retriggers']], [1, 2])
        self.assertEqual(m.segments[0]['actual_at_arrival'], 1500)

    def test_never_started_fails_only_at_the_original_deadline_and_halts(self):
        c = Clock(); s, p = fixture(c); p[11].stall_at = {1, 2, 3}
        with patch.object(co, 'time', c), patch.object(jobs, 'time', c):
            m = mover(s); m.start_segment(); sent = m.t_command
            with self.assertRaises(jobs.JobFailure) as caught:
                run_mover(m, c)
            self.assertEqual((caught.exception.kind, caught.exception.can_id), ('pp_not_started', 11))
            self.assertEqual(caught.exception.details['retriggers'], 2)
            self.assertGreaterEqual(c.now - sent, CRITERIA['timeout_s'])  # no new, earlier failure deadline
            self.assertLess(c.now - sent, CRITERIA['timeout_s'] + .2)
            self.assertFalse(m.done)
            jobs.halt_axes(s, [11])
        self.assertEqual(targets(p[11]), [1500, 1500, 1500])
        self.assertTrue(p[11].values[0x6040] & 0x100)
        self.assertTrue(all(v & 0xf == 0xf for v in controls(p[11])))  # never disabled or re-enabled

    def test_slow_long_move_is_never_resent(self):
        c = Clock(); s, p = fixture(c)
        with patch.object(co, 'time', c), patch.object(jobs, 'time', c):
            m = mover(s, points=(5000,)); run_mover(m, c)  # 4000 count at 500 count/s
        segment = m.segments[0]
        self.assertTrue(m.done)
        self.assertEqual(segment['pp_retriggers'], [])
        self.assertGreater(segment['arrival_s'], 7)
        self.assertEqual(targets(p[11]), [5000])

    def test_moves_within_the_window_skip_the_start_check(self):
        for target in (1000, 1001, 999):
            c = Clock(); s, p = fixture(c); p[11].stall_at = {1}
            with self.subTest(target=target), patch.object(co, 'time', c), patch.object(jobs, 'time', c):
                m = mover(s, points=(target,)); run_mover(m, c)
                segment = m.segments[0]
                self.assertTrue(m.done)
                self.assertFalse(segment['start_check']['required'])
                self.assertEqual(segment['start_check']['signal'], 'not_required')
                self.assertEqual(segment['pp_retriggers'], [])

    def test_only_the_stalled_segment_is_resent(self):
        c = Clock(); s, p = fixture(c); p[11].stall_at = {2}
        with patch.object(co, 'time', c), patch.object(jobs, 'time', c):
            m = mover(s, points=(1500, 1000)); run_mover(m, c)
        self.assertEqual(targets(p[11]), [1500, 1000, 1000])
        self.assertEqual([len(x['pp_retriggers']) for x in m.segments], [0, 1])
        self.assertTrue(all(x['result'] == 'ok' for x in m.segments))

    def test_unreadable_demand_falls_back_to_position(self):
        c = Clock(); s, p = fixture(c); p[11].no_demand = True; p[11].stall_at = {1}
        with patch.object(co, 'time', c), patch.object(jobs, 'time', c):
            m = mover(s, stable_tolerance_count=50); run_mover(m, c)
        segment = m.segments[0]
        self.assertTrue(m.done)
        self.assertIsNone(segment['start_check']['demand_before'])
        self.assertEqual(segment['start_check']['signal'], 'position')
        self.assertEqual(len(segment['pp_retriggers']), 1)

    def test_two_axes_one_stalled_the_other_unaffected(self):
        c = Clock(); s, p = fixture(c, (10, 11)); p[10].stall_at = {1}
        with patch.object(co, 'time', c), patch.object(jobs, 'time', c):
            a, b = mover(s, 10), mover(s, 11)
            jobs.drive([a, b], .02)
        self.assertTrue(a.done and b.done)
        self.assertEqual(len(a.segments[0]['pp_retriggers']), 1)
        self.assertEqual(b.segments[0]['pp_retriggers'], [])
        self.assertEqual(controls(p[11]), [47, 63, 47])
        self.assertEqual(targets(p[11]), [1500])

    def test_no_resend_without_a_full_check_window_left(self):
        for timeout in (1.5, 1.9):
            c = Clock(); s, p = fixture(c); p[11].stall_at = {1, 2, 3}
            with self.subTest(timeout=timeout), patch.object(co, 'time', c), patch.object(jobs, 'time', c):
                m = mover(s, timeout_s=timeout); m.start_segment(); sent = m.t_command
                with self.assertRaises(jobs.JobFailure) as caught:
                    run_mover(m, c)
                self.assertEqual(caught.exception.kind, 'pp_not_started')
                self.assertEqual(caught.exception.details['retriggers'], 0)
                self.assertLess(c.now - sent, timeout + .3)
                self.assertEqual(targets(p[11]), [1500])
                self.assertTrue(all(t <= sent + timeout for t, i, v in p[11].writes if i == 0x6040 and v & 0x10))

    def test_resend_with_enough_time_left_still_lands_before_a_short_deadline(self):
        c = Clock(); s, p = fixture(c); p[11].stall_at = {1}
        with patch.object(co, 'time', c), patch.object(jobs, 'time', c):
            m = mover(s, timeout_s=3.0); m.start_segment(); sent = m.t_command
            run_mover(m, c)
        self.assertTrue(m.done)
        self.assertEqual(targets(p[11]), [1500, 1500])
        edges = [t for t, i, v in p[11].writes if i == 0x6040 and v & 0x10]
        self.assertEqual(len(edges), 2)
        self.assertLess(edges[-1] - sent, 3.0 - jobs.PP_START_CHECK_S + .3)

    def test_bit4_is_never_raised_after_the_deadline(self):
        c = Clock(); s, p = fixture(c)
        with patch.object(co, 'time', c):
            with self.assertRaisesRegex(TimeoutError, 'bit4 was not raised'):
                s.pp_setpoint(1500, 1, deadline=c.now)
        self.assertNotIn(63, controls(p[11]))
        self.assertEqual(p[11].target, 1000)

    def test_resend_without_acknowledgement_fails_as_pp_not_started(self):
        c = Clock(); s, p = fixture(c); p[11].stall_at = {1}; p[11].no_ack_at = {2}
        with patch.object(co, 'time', c), patch.object(jobs, 'time', c):
            m = mover(s); m.start_segment(); sent = m.t_command
            with self.assertRaises(jobs.JobFailure) as caught:
                run_mover(m, c)
            self.assertEqual((caught.exception.kind, caught.exception.can_id), ('pp_not_started', 11))
            self.assertIn('TimeoutError', caught.exception.details['resend_error']['error'])
            self.assertLess(c.now - sent, CRITERIA['timeout_s'])
            jobs.halt_axes(s, [11])
        attempt = m.segments[0]['pp_retriggers'][0]
        self.assertIn('error', attempt)
        self.assertNotIn('setpoint_acknowledged', attempt)
        self.assertTrue(p[11].values[0x6040] & 0x100)

    def test_external_halt_is_never_cleared_by_a_resend(self):
        c = Clock(); s, p = fixture(c); p[11].stall_at = {1, 2, 3}
        with patch.object(co, 'time', c), patch.object(jobs, 'time', c):
            m = mover(s); m.start_segment()
            s.send_halt(); halted = len(p[11].writes)
            with self.assertRaises(jobs.JobFailure) as caught:
                run_mover(m, c)
        self.assertEqual(caught.exception.kind, 'halted')
        self.assertEqual(targets(p[11]), [1500])
        self.assertTrue(all(v & 0x100 for _, i, v in p[11].writes[halted - 1:] if i == 0x6040))
        self.assertIn('controlword_before', m.segments[0]['pp_retriggers'][0])

    def test_external_halt_with_the_target_inside_the_window_is_never_cleared(self):
        # The pp_setpoint stale-target guard alone would allow 0x2F here (|0x607A-Pos| <= window).
        c = Clock(); s, p = fixture(c); p[11].stall_at = {1}; p[11].no_demand = True
        with patch.object(co, 'time', c), patch.object(jobs, 'time', c):
            m = mover(s, points=(1030,), position_window_count=20, stable_tolerance_count=20, stable_seconds=1.5)
            m.start_segment()
            p[11].position = 1015.; p[11].stuck_motion = True  # moved 15 count and stopped
            s.send_halt(); halted = len(p[11].writes)
            run_mover(m, c)
        self.assertEqual(targets(p[11]), [1030])
        self.assertTrue(all(v & 0x100 for _, i, v in p[11].writes[halted - 1:] if i == 0x6040))
        self.assertEqual(m.segments[0]['pp_retriggers'], [])

    def test_controlword_changed_outside_the_job_is_not_overwritten(self):
        c = Clock(); s, p = fixture(c); p[11].stall_at = {1}
        with patch.object(co, 'time', c), patch.object(jobs, 'time', c):
            m = mover(s); m.start_segment()
            p[11].values[0x6040] = 0x07; n = len(p[11].writes)
            with self.assertRaises(jobs.JobFailure) as caught:
                m.retrigger(1000, 1000, 0x237)
        self.assertEqual(caught.exception.kind, 'control_changed')
        self.assertEqual(len(p[11].writes), n)

    def test_standstill_jitter_of_a_stalled_joint_is_not_taken_as_a_start(self):
        c = Clock(); s, p = fixture(c); p[11].stall_at = {1}; original = s.read; flip = [1]
        def read(ref):
            value = original(ref)
            if ref == 'Pos' and p[11].stalled:
                flip[0] = -flip[0]
                return value + 7 * flip[0]
            return value
        with patch.object(co, 'time', c), patch.object(jobs, 'time', c), patch.object(s, 'read', read):
            m = mover(s, stable_tolerance_count=2); run_mover(m, c)
        self.assertTrue(m.done)
        self.assertEqual(len(m.segments[0]['pp_retriggers']), 1)
        self.assertEqual(m.segments[0]['start_check']['signal'], 'demand')

    def test_position_only_fallback_can_resend_a_slow_move_harmlessly(self):
        # Known limitation, documented: with 0x6062 refused, a slow healthy start may be resent (same absolute target).
        c = Clock(); s, p = fixture(c); p[11].no_demand = True; p[11].speed = 100.
        with patch.object(co, 'time', c), patch.object(jobs, 'time', c):
            m = mover(s, points=(1500,), stable_tolerance_count=291); run_mover(m, c)
        segment = m.segments[0]
        self.assertTrue(m.done)
        self.assertEqual(segment['start_check']['signal'], 'position')
        self.assertGreaterEqual(len(segment['pp_retriggers']), 1)
        self.assertEqual(set(targets(p[11])), {1500})
        self.assertEqual(segment['actual_at_arrival'], 1500)

    def test_timing_report_marks_resent_axes(self):
        c = Clock(); s, p = fixture(c, (10, 11)); p[10].stall_at = {1}
        with patch.object(co, 'time', c), patch.object(jobs, 'time', c):
            a, b = mover(s, 10), mover(s, 11)
            jobs.drive([a, b], .02)
        row = jobs.timing_report([a.summary(1), b.summary(1)])[0]
        self.assertEqual(row['pp_retriggers'], {'10': 1})
        self.assertIn('note', row)

    def test_jobs_never_send_the_discrete_trigger(self):
        c = Clock(); s, p = fixture(c); p[11].stall_at = {2}
        with patch.object(co, 'time', c), patch.object(jobs, 'time', c):
            m = mover(s, points=(1500, 1000, 1500, 1000)); run_mover(m, c)
        self.assertTrue(m.done)
        self.assertTrue(all(v & 0x20 for v in controls(p[11])))  # bit5 set on every job controlword
        self.assertNotIn(0x1F, controls(p[11]))
        self.assertTrue(all(x['pp_update_mode'] == 'immediate' for x in m.segments))
        self.assertTrue(any(bytes.fromhex(r)[1:3] == bytes.fromhex('6260') for r, _ in p[11].frames))


class VirtualStallOptionTests(unittest.TestCase):
    def test_parse_stall_option(self):
        spec = virtual_drive.parse_channel('10,11;stall=11@2,11@3,10@1')
        self.assertEqual(spec.stalls, {11: {2, 3}, 10: {1}})
        for bad in ('10;stall=11@1', '10;stall=10@0', '10;stall=10', '10;stall=10@x'):
            with self.subTest(bad=bad), self.assertRaises(ValueError):
                virtual_drive.parse_channel(bad)

    def run_cli(self, channel, action, *extra, wait_timeout='5'):
        with tempfile.TemporaryDirectory(dir=Path(__file__).parent) as directory:
            output = Path(directory) / 'result.json'
            argv = ['--interface', 'virtual', '--channel', channel, '--can-ids', '10,11', action,
                    '--point', 'q0+3000', '--point', 'q0', *extra,
                    '--speed', '60000', '--accel', '600000', '--decel', '600000',
                    '--position-window', '20', '--stable-seconds', '0.05', '--wait-timeout', wait_timeout,
                    '--after', 'stop', '--stop-timeout', '2', '--stop-speed-tolerance', '100',
                    '--stop-position-tolerance', '20', '--stop-stable-seconds', '0.05', '--output', str(output)]
            with contextlib.redirect_stdout(io.StringIO()):
                code = co.main(argv)
            return code, json.loads(output.read_text(encoding='utf-8'))

    def test_queue_recovers_from_an_injected_stall(self):
        code, result = self.run_cli('10,11;stall=11@2', 'queue', '--rounds', '2')
        self.assertEqual(code, 0, result.get('error'))
        self.assertTrue(result['ok'], result.get('error'))
        self.assertTrue(result.get('simulated'))
        self.assertEqual(result['pp_retriggers_total'], 1)
        node11 = next(a for a in result['axes'] if a['can_id'] == 11)
        self.assertEqual([len(s['pp_retriggers']) for s in node11['segments']], [0, 1, 0, 0])
        self.assertEqual(result['completed_segments'], result['total_segments'])

    def test_multi_move_reports_pp_not_started_and_halts_every_axis(self):
        code, result = self.run_cli('10,11;stall=11@1,11@2,11@3', 'multi-move', wait_timeout='4')
        self.assertNotEqual(code, 0)
        self.assertFalse(result['ok'])
        self.assertEqual((result['failure']['kind'], result['failure']['can_id']), ('pp_not_started', 11))
        self.assertEqual(result['failure']['details']['retriggers'], 2)
        self.assertTrue(result['stop']['halt_sent'])
        self.assertEqual(sorted(a['can_id'] for a in result['stop']['axes']), [10, 11])


if __name__ == '__main__':
    unittest.main()
