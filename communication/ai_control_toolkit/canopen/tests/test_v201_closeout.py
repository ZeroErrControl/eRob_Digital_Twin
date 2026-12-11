"""V2.0.1 closeout regressions: memory CAN / stub sessions only; no adapter access."""
import contextlib
import logging
import sys
import unittest
from pathlib import Path
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
sys.path.insert(0, str(Path(__file__).resolve().parent))
import motion_jobs as jobs
from test_motion_jobs import Bench, parse, WAIT, STOP

logging.getLogger('canopen').setLevel(logging.CRITICAL)


class StubSession:
    def __init__(self, failed_read=None, failed_halt=None, failed_confirm=None):
        self.command_log, self.selected = [], None
        self.failed_read, self.failed_halt, self.failed_confirm = failed_read, failed_halt, failed_confirm

    @contextlib.contextmanager
    def focus(self, node):
        previous, self.selected = self.selected, node
        try:
            yield
        finally:
            self.selected = previous

    def final_state(self):
        if self.selected == self.failed_read:
            raise TimeoutError('injected final SDO timeout')
        return {'Statusword': 39, 'ErrorCode': 0, 'SpdActual': 100}

    def send_halt(self):
        self.command_log.append({'can_id': self.selected, 'kind': 'halt'})
        if self.selected == self.failed_halt:
            raise TimeoutError('injected Halt timeout')
        return {'value': 0x10F}

    def confirm_stop(self, poll=None):
        if self.selected == self.failed_confirm:
            raise TimeoutError('injected confirmation timeout')
        return {'stopped': True}

    def error_context(self):
        return {'can_id': self.selected}


class CloseoutTests(unittest.TestCase):
    def test_partial_final_snapshot_fails_and_halts_every_axis(self):
        session = StubSession(failed_read=2)
        result = jobs.run_job(session, {'ok': True}, [1, 2, 3], 'preserve', lambda: None)
        self.assertFalse(result['ok'])
        self.assertEqual(result['failure']['kind'], 'final_state')
        self.assertEqual(len(result['final_state']), 3)
        self.assertIn('error', result['final_state'][1])
        self.assertEqual([r['can_id'] for r in session.command_log], [1, 3, 2])
        self.assertTrue(result['stop']['stopped'])

    def test_final_poll_interrupt_halts_all_targets(self):
        session = StubSession()
        def cancel():
            raise KeyboardInterrupt()
        result = jobs.run_job(session, {'ok': True}, [1, 2], 'preserve', lambda: None, cancel)
        self.assertFalse(result['ok'])
        self.assertTrue(result['cancelled'])
        self.assertEqual(result['failure']['kind'], 'cancelled')
        self.assertEqual([r['can_id'] for r in session.command_log], [1, 2])

    def test_final_poll_io_error_fails_and_halts(self):
        session = StubSession()
        def fail():
            raise OSError('record disk failed')
        result = jobs.run_job(session, {'ok': True}, [1], 'preserve', lambda: None, fail)
        self.assertFalse(result['ok'])
        self.assertIn('record disk failed', result['error'])
        self.assertTrue(result['stop']['halt_sent'])

    def test_failed_halt_does_not_skip_healthy_axes_or_claim_stopped(self):
        session = StubSession(failed_read=2, failed_halt=2)
        result = jobs.run_job(session, {'ok': True}, [1, 2, 3], 'preserve', lambda: None)
        self.assertFalse(result['ok'])
        self.assertFalse(result['stop']['halt_sent'])
        self.assertFalse(result['stop']['stopped'])
        self.assertEqual([r['can_id'] for r in session.command_log], [1, 3, 2])
        self.assertIn('final SDO timeout', result['failure']['details']['failed_states'][0]['error'])

    def test_confirmation_timeout_does_not_claim_stop(self):
        session = StubSession(failed_read=2, failed_confirm=2)
        result = jobs.run_job(session, {'ok': True}, [1, 2], 'preserve', lambda: None)
        self.assertTrue(result['stop']['halt_sent'])
        self.assertFalse(result['stop']['stopped'])

    def test_finish_failure_keeps_original_error_and_earlier_stop(self):
        session = StubSession()
        def body():
            raise ValueError('original motion error')
        def finish():
            raise OSError('CSV close failed')
        result = jobs.run_job(session, {'ok': True}, [1, 2], 'preserve', body, finalize=finish)
        self.assertFalse(result['ok'])
        self.assertIn('original motion error', result['failure']['error'])
        self.assertIn('CSV close failed', result['closeout_errors'][0]['error'])
        self.assertEqual(len(result['earlier_stop_attempts']), 1)
        self.assertTrue(result['stop']['halt_sent'])

    def test_normal_preserve_does_not_send_halt(self):
        session = StubSession()
        result = jobs.run_job(session, {'ok': True}, [1, 2], 'preserve', lambda: None)
        self.assertTrue(result['ok'])
        self.assertEqual(session.command_log, [])
        self.assertNotIn('stop', result)

    def test_late_cancel_keeps_original_failure(self):
        session = StubSession()
        def body():
            raise ValueError('original failure')
        def cancel():
            raise KeyboardInterrupt()
        result = jobs.run_job(session, {'ok': True}, [1, 2], 'preserve', body, cancel)
        self.assertFalse(result['ok'])
        self.assertTrue(result['cancelled'])
        self.assertIn('original failure', result['failure']['error'])
        self.assertTrue(result['stop']['halt_sent'])

    def test_failed_first_stop_survives_successful_retry_after_cancel(self):
        session = StubSession()
        first = {'halt_sent': True, 'stopped': False, 'axes': []}
        last = {'halt_sent': True, 'stopped': True, 'axes': []}
        def cancel():
            raise KeyboardInterrupt()
        with patch.object(jobs, 'halt_axes', side_effect=[first, last]):
            result = jobs.run_job(session, {'ok': True}, [1, 2], 'stop', lambda: None, cancel)
        self.assertFalse(result['ok'])
        self.assertTrue(result['cancelled'])
        self.assertFalse(result['earlier_stop_attempts'][0]['stopped'])
        self.assertTrue(result['stop']['stopped'])  # latest attempt only; overall job remains failed

    def test_interrupted_first_stop_still_cancels_after_final_poll_io_error(self):
        session = StubSession()
        first = {'halt_sent': True, 'stopped': False, 'interrupted': True, 'axes': []}
        last = {'halt_sent': True, 'stopped': True, 'axes': []}
        def fail():
            raise OSError('last record failed')
        with patch.object(jobs, 'halt_axes', side_effect=[first, last]):
            result = jobs.run_job(session, {'ok': True}, [1, 2], 'stop', lambda: None, fail)
        self.assertFalse(result['ok'])
        self.assertTrue(result['cancelled'])
        self.assertTrue(result['earlier_stop_attempts'][0]['interrupted'])


class MemoryDriveCloseoutTests(unittest.TestCase):
    def recorded_point_job(self, injection):
        bench = Bench()
        drive = bench.add(3)
        bench.start()
        self.addCleanup(bench.close)
        session = bench.session(3)
        args = parse('--can-id', 3, 'move-wait', '--target', 10, '--relative', *WAIT, *STOP,
                     '--after', 'preserve', '--record-sources', 'Pos')
        jobs.validate(args)
        with injection:
            result = jobs.run(session, args)
        self.assertFalse(result['ok'])
        self.assertTrue(result['stop']['halt_sent'])
        self.assertTrue(drive.control & 0x100)
        return result

    def test_real_point_job_final_recorder_failure_halts(self):
        phase = {'last': False, 'raised': False}
        original_states, original_poll = jobs.final_states, jobs.Recorder.poll
        def states(session, ids):
            result = original_states(session, ids)
            phase['last'] = True
            return result
        def poll(recorder):
            if phase['last'] and not phase['raised']:
                phase['raised'] = True
                raise OSError('final recorder write failed')
            return original_poll(recorder)
        with patch.object(jobs, 'final_states', side_effect=states):
            result = self.recorded_point_job(patch.object(jobs.Recorder, 'poll', poll))
        self.assertIn('final recorder write failed', result['failure']['error'])

    def test_real_point_job_recorder_finish_error_halts(self):
        result = self.recorded_point_job(patch.object(jobs.Recorder, 'finish', side_effect=OSError('CSV close failed')))
        self.assertIn('CSV close failed', result['failure']['error'])

    def test_real_point_job_recorder_finish_cancel_halts(self):
        result = self.recorded_point_job(patch.object(jobs.Recorder, 'finish', side_effect=KeyboardInterrupt()))
        self.assertTrue(result['cancelled'])

    def test_velocity_preserve_final_read_timeout_attempts_real_memory_bus_halt(self):
        bench = Bench()
        drive = bench.add(3)
        bench.start()
        self.addCleanup(bench.close)
        session = bench.session(3)
        args = parse('--can-id', 3, 'velocity-run', '--speed', 100, '--run-seconds', .08,
                     '--rest-seconds', 0, '--position-guard', 10000, '--after', 'preserve')
        jobs.validate(args)
        original_final_state = session.final_state
        calls = 0
        def fail_first_read():
            nonlocal calls
            calls += 1
            if calls == 1:
                raise TimeoutError('final SDO timeout')
            return original_final_state()
        with patch.object(session, 'final_state', side_effect=fail_first_read):
            result = jobs.run(session, args)
        self.assertFalse(result['ok'])
        self.assertTrue(result['stop']['halt_sent'])
        self.assertTrue(result['stop']['stopped'])
        self.assertTrue(drive.control & 0x100)


if __name__ == '__main__':
    unittest.main()
