"""Installation portability; no services, UPS requests, or real home changes."""
import json
from pathlib import Path
import sys
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
import local_config
import power_loss_protection as guard


class LocalConfigTests(unittest.TestCase):
    def setUp(self):
        self.config = json.loads((ROOT/'config.json').read_text())

    def test_new_install_resolves_tiema_and_current_workspace(self):
        with patch.object(local_config, 'login_user', return_value='tiema'):
            result = local_config.resolve_local_config(self.config, ROOT)
        self.assertEqual(result['robot_user'], 'tiema')
        self.assertEqual(result['workspace'], str(ROOT.parents[1]))
        self.assertEqual(self.config['robot_user'], 'auto')

    def test_legacy_missing_robot_user_and_workspace_are_repaired(self):
        self.config.update(robot_user='robot', workspace='/nonexistent/old-machine/ros_ws', host='169.254.199.91')
        with patch.object(local_config.pwd, 'getpwnam', side_effect=KeyError('robot')), \
                patch.object(local_config, 'login_user', return_value='tiema'):
            result = local_config.resolve_local_config(self.config, ROOT, repair_invalid=True)
        self.assertEqual(result['robot_user'], 'tiema')
        self.assertEqual(result['workspace'], str(ROOT.parents[1]))
        self.assertEqual(result['host'], '169.254.199.91')
        self.assertEqual(result['communication_loss_seconds'], 1.5)

    def test_valid_site_settings_are_preserved(self):
        with tempfile.TemporaryDirectory() as directory:
            workspace = Path(directory)
            (workspace/'scripts').mkdir()
            (workspace/'scripts/robot_env.bash').touch()
            self.config.update(robot_user='operator', workspace=str(workspace))
            with patch.object(local_config.pwd, 'getpwnam', return_value=SimpleNamespace(pw_name='operator')):
                result = local_config.resolve_local_config(self.config, ROOT, repair_invalid=True)
            self.assertEqual(result, self.config)

    def test_explicit_options_override_auto_fields(self):
        result = local_config.resolve_local_config(self.config, '/opt/power-loss-protection',
                                                  'tiema', '/home/tiema/my-project/ros_ws')
        self.assertEqual(result['robot_user'], 'tiema')
        self.assertEqual(result['workspace'], '/home/tiema/my-project/ros_ws')

    def test_sudo_login_user_is_used(self):
        with patch.dict(local_config.os.environ, {'SUDO_USER': 'tiema'}), \
                patch.object(local_config.pwd, 'getpwnam', return_value=SimpleNamespace(pw_name='tiema')):
            self.assertEqual(local_config.login_user(), 'tiema')

    def test_root_service_cannot_guess_login_user(self):
        with patch.dict(local_config.os.environ, {'SUDO_USER': ''}), \
                patch.object(local_config.pwd, 'getpwuid', return_value=SimpleNamespace(pw_uid=0,pw_name='root')):
            with self.assertRaisesRegex(ValueError, '--user'):
                local_config.login_user()

    def test_installed_resolved_config_needs_no_auto_detection(self):
        self.config.update(robot_user='tiema', workspace='/home/tiema/project/ros_ws')
        with tempfile.TemporaryDirectory() as directory:
            filename = Path(directory)/'config.json'
            filename.write_text(json.dumps(self.config))
            with patch.object(local_config, 'login_user', side_effect=AssertionError('must not guess')), \
                    patch.object(local_config, 'source_workspace', side_effect=AssertionError('must not guess')):
                result = guard.load_config(filename)
            self.assertEqual(result['robot_user'], 'tiema')


if __name__ == '__main__':
    unittest.main()
