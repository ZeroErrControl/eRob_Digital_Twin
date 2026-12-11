"""Detection scope regressions. All host, adapter and service accesses are mocked."""
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
import zeroerr


class DetectScopeTests(unittest.TestCase):
    def enterContext(self, context):
        # Compatible with unittest on Python 3.10 as well as 3.11+.
        value = context.__enter__()
        self.addCleanup(context.__exit__, None, None, None)
        return value

    def setUp(self):
        self.env = {'platform': 'win32', 'python_bits': 64, 'npcap': 'Running', 'pcap_api': True,
                    'pysoem': True, 'wired': [{'InterfaceGuid': 'chosen'}, {'InterfaceGuid': 'other'}]}
        self.enterContext(patch.object(zeroerr, 'host_environment', return_value=self.env))
        self.active = self.enterContext(patch.object(zeroerr, 'active_ethercat', return_value=None))
        self.can = self.enterContext(patch.object(zeroerr, 'can_discovery', return_value={}))
        self.run = self.enterContext(patch.object(zeroerr, 'run_json', return_value={'ok': True, 'slaves': []}))

    def args(self, **kwargs):
        return SimpleNamespace(can_interface=None, can_channel=None, **kwargs)

    def test_default_does_not_initialize_any_ethercat_nic(self):
        result = zeroerr.detect(self.args())
        self.run.assert_not_called()
        self.assertEqual(result['ethercat_detection'], 'not_probed')
        self.assertEqual(result['status'], 'ethercat_not_probed')

    def test_selected_nic_without_consent_does_not_probe(self):
        result = zeroerr.detect(self.args(ethercat_interface='chosen'))
        self.run.assert_not_called()
        self.can.assert_not_called()
        self.assertEqual(result['ethercat_detection'], 'not_probed')

    def test_opt_in_only_probes_the_selected_nic(self):
        zeroerr.detect(self.args(ethercat_interface='chosen', allow_ethercat_init=True))
        self.run.assert_called_once()
        argv = self.run.call_args.args[0]
        self.assertEqual(argv[-4:], ['--interface', 'chosen', '--allow-init', 'discover'])
        self.assertNotIn('other', argv)
        self.can.assert_not_called()

    def test_consent_without_target_is_rejected_before_scanning(self):
        with self.assertRaises(ValueError):
            zeroerr.detect(self.args(allow_ethercat_init=True))
        self.run.assert_not_called()
        self.active.assert_not_called()
        self.can.assert_not_called()

    def test_probe_failure_never_claims_initialization_completed(self):
        self.run.return_value = {'ok': False, 'error': 'mock subprocess timeout'}
        result = zeroerr.detect(self.args(ethercat_interface='chosen', allow_ethercat_init=True))
        self.assertFalse(result['ok'])
        self.assertEqual(result['ethercat_detection'], 'probe_attempted_selected_interface')

    def test_mismatched_existing_service_does_not_probe_or_init(self):
        self.active.return_value = {'ok': True, 'interface': 'other', 'slave': 1}
        result = zeroerr.detect(self.args(ethercat_interface='chosen', allow_ethercat_init=True))
        self.assertFalse(result['ok'])
        self.assertEqual(result['status'], 'ethercat_service_interface_mismatch')
        self.run.assert_not_called()
        self.can.assert_not_called()

    def test_windows_guid_and_npf_path_match_existing_service(self):
        self.active.return_value = {'ok': True, 'interface': r'\Device\NPF_{ABC}', 'slave': 1}
        result = zeroerr.detect(self.args(ethercat_interface='{abc}'))
        self.assertTrue(result['ok'])
        self.assertEqual(result['ethercat_detection'], 'existing_service')
        self.run.assert_not_called()
        self.can.assert_not_called()

    def test_gcan_and_virtual_never_accept_ethercat_init_flags(self):
        for interface in ('gcan212', 'virtual'):
            with self.subTest(interface=interface), self.assertRaises(ValueError):
                zeroerr.detect(SimpleNamespace(can_interface=interface, can_channel='1',
                                               ethercat_interface='chosen', allow_ethercat_init=True))
        self.run.assert_not_called()
        self.can.assert_not_called()

    def test_existing_windows_can_command_is_unchanged(self):
        flags = ['--interface', 'ecan', '--channel', '0']
        self.can.return_value = {'probes': [{'responding_ids': [3], 'backend_args': flags}]}
        result = zeroerr.detect(self.args())
        self.assertTrue(result['ok'])
        self.assertEqual(result['next_command'][3:], flags + ['--can-id', '3', 'state', 'read',
                                                           'ProductCode', 'Statusword', 'ErrorCode'])
        self.run.assert_not_called()

    def test_connect_suggestion_does_not_grant_itself_permission(self):
        result = zeroerr.classify(self.env, {}, [{'interface': 'chosen', 'slaves': [{'slave': 1}]}])
        self.assertTrue(result['next_command_requires_confirmation'])
        self.assertNotIn('--allow-init', result['next_command'])


if __name__ == '__main__':
    unittest.main()
