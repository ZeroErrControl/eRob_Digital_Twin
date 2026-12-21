"""Initialization consent regressions, mocked adapters only (no real NIC or joint)."""
import contextlib
import io
import json
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
import zeroerr_ethercat as cli
import ethercat_runtime as runtime


def run(*argv):
    with patch.object(cli, 'emit') as emit:
        code = cli.main(list(argv))
    return code, emit.call_args.args[0]


class InitializationScopeTests(unittest.TestCase):
    def test_connection_refuses_before_loading_backend(self):
        with patch.object(cli, 'backend') as backend:
            with self.assertRaisesRegex(ValueError, '--allow-init'):
                cli.Connection('en5')
        backend.assert_not_called()

    def test_offline_connection_keeps_working_without_opt_in(self):
        with cli.Connection('virtual:1') as connection:
            self.assertEqual(connection.count, 1)
            self.assertTrue(connection.simulated)

    def test_no_service_queries_refuse_without_opening_adapter(self):
        cases = [('discover',), ('--slave', '1', 'state', 'read', 'Pos'),
                 ('--slave', '1', 'state', 'write', 'Accel=10'),
                 ('--slave', '1', 'param-roundtrip', '--object', 'Accel', '--value', '10')]
        for tail in cases:
            with self.subTest(tail=tail), patch.object(runtime, 'service_available', return_value=False), \
                    patch.object(cli, 'Connection') as connection:
                code, result = run('--interface', 'en5', *tail)
                self.assertEqual(code, 1)
                self.assertIn('--allow-init', result['error'])
                connection.assert_not_called()

    def test_existing_service_reads_reuse_without_initializing(self):
        for tail in [('discover',), ('--slave', '1', 'state', 'read', 'Pos'), ('status',)]:
            with self.subTest(tail=tail), patch.object(runtime, 'service_available', return_value=True), \
                    patch.object(runtime, 'request', return_value={'ok': True}) as request, \
                    patch.object(cli, 'Connection') as connection:
                code, _ = run('--interface', 'en5', *tail)
                self.assertEqual(code, 0)
                request.assert_called()
                connection.assert_not_called()

    def test_real_connect_refuses_before_spawning(self):
        args = SimpleNamespace(interface='en5', slave=1, port=8792, period_ms=2, sync='free')
        with patch.object(runtime, 'service_available', return_value=False), \
                patch.object(runtime.subprocess, 'Popen') as start:
            with self.assertRaisesRegex(ValueError, '--allow-init'):
                runtime.connect_service(args)
        start.assert_not_called()

    def test_real_serve_refuses_before_binding_server_or_adapter(self):
        args = SimpleNamespace(interface='en5', slave=1, port=8792, period_ms=2, sync='free')
        with patch.object(runtime, 'make_server') as server, patch.object(runtime, 'Connection') as connection:
            with self.assertRaisesRegex(ValueError, '--allow-init'):
                runtime.serve(args)
        server.assert_not_called()
        connection.assert_not_called()

    def test_connect_opt_in_propagates_to_child(self):
        args = SimpleNamespace(interface='en5', slave=1, port=8792, period_ms=2, sync='free', allow_init=True)
        process = Mock(pid=123)
        process.stdout.readline.return_value = '{"ok": true}\n'
        with patch.object(runtime, 'service_available', return_value=False), \
                patch.object(runtime.subprocess, 'Popen', return_value=process) as start:
            result = runtime.connect_service(args)
        command = start.call_args.args[0]
        self.assertIn('--allow-init', command)
        self.assertLess(command.index('--allow-init'), command.index('serve'))
        self.assertTrue(result['ok'])

    def test_direct_query_opt_in_reports_initialization_scope(self):
        fake = Mock(count=1, simulated=False, interface='en5')
        fake.read.return_value = [{'ref': 'Pos', 'value': 0}]
        with patch.object(runtime, 'service_available', return_value=False), \
                patch.object(cli, 'Connection') as connection:
            connection.return_value.__enter__.return_value = fake
            code, result = run('--interface', 'en5', '--allow-init', '--slave', '1', 'state', 'read', 'Pos')
        self.assertEqual(code, 0)
        self.assertTrue(result['initialization_performed'])
        self.assertIn('Entire EtherCAT chain', result['initialization_scope'])
        connection.assert_called_once_with('en5', allow_init=True)


if __name__ == '__main__':
    unittest.main()
