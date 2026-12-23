# Copyright 2026 Intrinsic Innovation LLC
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

import argparse
import io
import os
import sys
import unittest
from unittest.mock import MagicMock, mock_open, patch

try:
    from intrinsic_sdk_bundle_library_py import build
except ImportError:
    sys.path.append(os.path.abspath(os.path.join(os.path.dirname(__file__), '..')))
    from intrinsic_sdk_bundle_library_py import build


def _make_container_args(**overrides):
    defaults = {
        'service_name': None,
        'service_package': None,
        'skill_name': None,
        'skill_package': None,
        'dockerfile': None,
        'bundle_dir': './intrinsic_asset_bundles',
        'builder_name': 'test-builder',
        'no_cache': False,
        'keep_builder': False,
        'ros_distro': 'lyrical',
        'skill_type': 'cpp',
        'skill_executable': None,
        'skill_config': None,
        'skill_asset_id_org': None,
        'dependencies': None,
        'source_dir': None,
        'overlay_source': None,
    }
    defaults.update(overrides)
    return argparse.Namespace(**defaults)


def _find_build_cmd(mock_run_command):
    return next(
        call[0][0]
        for call in mock_run_command.call_args_list
        if call[0][0][:3] == ['docker', 'buildx', 'build']
    )


class TestBuild(unittest.TestCase):

    @patch(
        'intrinsic_sdk_bundle_library_py.build.get_package_share_directory',
        return_value='/dummy/share/path'
    )
    @patch('builtins.open', new_callable=mock_open, read_data='{"sdk_version": "v0.1.0"}')
    def test_get_sdk_version(self, mock_file, mock_get_share):
        version = build.get_sdk_version()
        self.assertEqual(version, 'v0.1.0')

    @patch(
        'intrinsic_sdk_bundle_library_py.build.get_package_share_directory',
        return_value='/dummy/share/path'
    )
    @patch('builtins.open', side_effect=Exception('File not found'))
    def test_get_sdk_version_error(self, mock_file, mock_get_share):
        version = build.get_sdk_version()
        self.assertIsNone(version)

    @patch('intrinsic_sdk_bundle_library_py.build.get_package_share_directory', None)
    @patch('intrinsic_sdk_bundle_library_py.build.Path.is_dir', return_value=False)
    def test_get_sdk_version_missing_resource_dir(self, mock_is_dir):
        with patch('sys.stdout', new_callable=io.StringIO) as mock_stdout:
            self.assertIsNone(build.get_sdk_version())
        self.assertIn('sdk_version.json', mock_stdout.getvalue())

    @patch('urllib.request.urlopen')
    @patch('urllib.request.urlretrieve')
    @patch('os.chmod')
    @patch('os.path.exists', return_value=False)
    @patch('platform.system', return_value='Linux')
    @patch('platform.machine', return_value='x86_64')
    def test_download_inbuild(
        self, mock_machine, mock_system, mock_exists, mock_chmod, mock_urlretrieve, mock_urlopen
    ):
        mock_urlopen.return_value.__enter__.return_value = MagicMock()
        path = build.download_inbuild('v0.1.0')
        self.assertEqual(path, './inbuild')
        mock_urlretrieve.assert_called_once()

    @patch('urllib.request.urlopen')
    def test_resolve_latest_version_base_not_exists_patch_exists(self, mock_urlopen):
        from urllib.error import HTTPError
        mock_404 = HTTPError('url', 404, 'Not Found', {}, None)
        mock_urlopen.side_effect = [mock_404, MagicMock(), mock_404]
        res = build._resolve_latest_version('v1.31.20260427', 'inbuild-linux-amd64')
        self.assertEqual(res, 'v1.31.20260427.1')

    @patch('urllib.request.urlopen')
    def test_resolve_latest_version_base_exists(self, mock_urlopen):
        from urllib.error import HTTPError
        mock_404 = HTTPError('url', 404, 'Not Found', {}, None)
        mock_urlopen.side_effect = [MagicMock(), mock_404]
        res = build._resolve_latest_version('v1.31.20260427', 'inbuild-linux-amd64')
        self.assertEqual(res, 'v1.31.20260427')

    @patch('urllib.request.urlopen')
    def test_resolve_latest_version_newer_patch_exists(self, mock_urlopen):
        from urllib.error import HTTPError
        mock_404 = HTTPError('url', 404, 'Not Found', {}, None)
        mock_urlopen.side_effect = [MagicMock(), MagicMock(), mock_404]
        res = build._resolve_latest_version('v1.31.20260427.1', 'inbuild-linux-amd64')
        self.assertEqual(res, 'v1.31.20260427.2')

    @patch('urllib.request.urlopen')
    def test_resolve_latest_version_network_error_fallback(self, mock_urlopen):
        mock_urlopen.side_effect = Exception('Connection refused')
        res = build._resolve_latest_version('v1.31.20260427', 'inbuild-linux-amd64')
        self.assertEqual(res, 'v1.31.20260427')

    @patch('subprocess.run')
    def test_run_command(self, mock_run):
        build.run_command(['ls'])
        mock_run.assert_called_once_with(['ls'], check=True)

    @patch('intrinsic_sdk_bundle_library_py.build.get_sdk_version', return_value='v1.0.0')
    @patch('os.makedirs')
    @patch('builtins.open', new_callable=mock_open)
    @patch('intrinsic_sdk_bundle_library_py.build.run_command')
    def test_build_container_skill(
        self, mock_run_command, mock_file, mock_makedirs, mock_get_version
    ):
        args = _make_container_args(
            skill_name='test_skill',
            skill_package='test_package',
            ros_distro='jazzy',
            skill_type='python',
        )
        mock_run_command.return_value = MagicMock()

        build.build_container(args)

        build_cmd = _find_build_cmd(mock_run_command)
        output_idx = build_cmd.index('--output')
        self.assertIn(
            'dest=./intrinsic_asset_bundles/test_skill/test_skill.tar',
            build_cmd[output_idx + 1],
        )
        self.assertIn('TAG=v1.0.0', build_cmd)

    @patch('shutil.which', return_value=None)
    @patch('intrinsic_sdk_bundle_library_py.build.download_inbuild', return_value='./inbuild')
    @patch('intrinsic_sdk_bundle_library_py.build.get_sdk_version', return_value='v0.1.0')
    @patch('intrinsic_sdk_bundle_library_py.build.run_command')
    @patch('os.path.exists', return_value=True)
    def test_build_bundle_skill(
        self, mock_exists, mock_run_command, mock_get_version, mock_download, mock_which
    ):
        args = MagicMock()
        args.service_name = None
        args.service_package = None
        args.skill_name = 'test_skill'
        args.skill_package = 'test_package'
        args.manifest_path = 'manifest.textproto'
        args.bundle_dir = './intrinsic_asset_bundles'
        args.default_config = None

        mock_run_command.return_value = MagicMock()

        build.build_bundle(args)

        calls = mock_run_command.call_args_list
        found_bundle = False
        for call in calls:
            args_list = call[0][0]
            if './inbuild' in args_list and 'skill' in args_list and 'bundle' in args_list:
                found_bundle = True
                output_idx = args_list.index('--output')
                self.assertEqual(
                    args_list[output_idx + 1],
                    './intrinsic_asset_bundles/test_skill/test_skill.bundle.tar'
                )
                break
        self.assertTrue(found_bundle)

    @patch('intrinsic_sdk_bundle_library_py.build.get_sdk_version', return_value='v1.0.0')
    @patch('os.makedirs')
    @patch('builtins.open', new_callable=mock_open)
    @patch('intrinsic_sdk_bundle_library_py.build.run_command')
    def test_build_container_service(
        self, mock_run_command, mock_file, mock_makedirs, mock_get_version
    ):
        args = _make_container_args(
            service_name='test_service',
            service_package='test_package',
            ros_distro='jazzy',
        )
        mock_run_command.return_value = MagicMock()

        build.build_container(args)

        build_cmd = _find_build_cmd(mock_run_command)
        output_idx = build_cmd.index('--output')
        self.assertIn(
            'dest=./intrinsic_asset_bundles/test_service/test_service.tar',
            build_cmd[output_idx + 1],
        )
        self.assertIn('TAG=v1.0.0', build_cmd)

    @patch('shutil.which', return_value=None)
    @patch('intrinsic_sdk_bundle_library_py.build.download_inbuild', return_value='./inbuild')
    @patch('intrinsic_sdk_bundle_library_py.build.get_sdk_version', return_value='v0.1.0')
    @patch('intrinsic_sdk_bundle_library_py.build.run_command')
    @patch('os.path.exists', return_value=True)
    def test_build_bundle_service(
        self, mock_exists, mock_run_command, mock_get_version, mock_download, mock_which
    ):
        args = MagicMock()
        args.service_name = 'test_service'
        args.service_package = 'test_package'
        args.skill_name = None
        args.skill_package = None
        args.manifest_path = 'manifest.textproto'
        args.bundle_dir = './intrinsic_asset_bundles'
        args.default_config = None

        mock_run_command.return_value = MagicMock()

        build.build_bundle(args)

        calls = mock_run_command.call_args_list
        found_bundle = False
        for call in calls:
            args_list = call[0][0]
            if './inbuild' in args_list and 'service' in args_list and 'bundle' in args_list:
                found_bundle = True
                output_idx = args_list.index('--output')
                self.assertEqual(
                    args_list[output_idx + 1],
                    './intrinsic_asset_bundles/test_service/test_service.bundle.tar'
                )
                break
        self.assertTrue(found_bundle)

    @patch('intrinsic_sdk_bundle_library_py.build.get_sdk_version', return_value='v1.0.0')
    @patch('intrinsic_sdk_bundle_library_py.build.run_command')
    @patch('os.makedirs')
    @patch('os.path.exists', return_value=False)
    @patch('builtins.open', new_callable=mock_open)
    def test_dockerignore_created_when_missing(
        self, mock_file, mock_exists, mock_makedirs, mock_run_command, mock_get_version
    ):
        args = _make_container_args(
            skill_name='test_skill',
            skill_package='test_package',
            skill_type='python',
        )

        build.build_container(args)

        mock_file.assert_called_once_with('.dockerignore', 'w')
        mock_file().write.assert_called_once_with(
            'images\nbuild\nlog\ninstall\n.venv\nvenv\nintrinsic_asset_bundles\n'
        )

    @patch('intrinsic_sdk_bundle_library_py.build.get_sdk_version', return_value='v1.0.0')
    @patch('intrinsic_sdk_bundle_library_py.build.run_command')
    @patch('os.makedirs')
    @patch('os.path.exists', return_value=True)
    @patch(
        'builtins.open',
        new_callable=mock_open,
        read_data='images\nbuild\nlog\ninstall\nintrinsic_asset_bundles\n',
    )
    def test_dockerignore_appends_missing_entries(
        self, mock_file, mock_exists, mock_makedirs, mock_run_command, mock_get_version
    ):
        args = _make_container_args(
            skill_name='test_skill',
            skill_package='test_package',
            skill_type='python',
        )

        build.build_container(args)

        mock_file.assert_any_call('.dockerignore', 'r')
        mock_file.assert_any_call('.dockerignore', 'a')
        mock_file().write.assert_called_once_with('.venv\nvenv\n')

    @patch(
        'intrinsic_sdk_bundle_library_py.build.get_package_share_directory',
        return_value='/dummy/share/path',
    )
    @patch('intrinsic_sdk_bundle_library_py.build.get_sdk_version', return_value='v1.0.0')
    @patch('os.makedirs')
    @patch('os.path.isfile', return_value=True)
    @patch('os.path.isdir', return_value=False)
    @patch('builtins.open', new_callable=mock_open)
    @patch('intrinsic_sdk_bundle_library_py.build.run_command')
    def test_build_container_service_repo_root_sets_only_overlay_source(
        self,
        mock_run_command,
        mock_file,
        mock_isdir,
        mock_isfile,
        mock_makedirs,
        mock_get_version,
        mock_get_share,
    ):
        args = _make_container_args(
            service_name='test_service',
            service_package='test_package',
        )

        build.build_container(args)

        build_cmd = _find_build_cmd(mock_run_command)
        self.assertIn('OVERLAY_SOURCE=.', build_cmd)
        self.assertFalse(any(a.startswith('SOURCE_DIR=') for a in build_cmd))
        self.assertIn('TAG=v1.0.0', build_cmd)

    @patch(
        'intrinsic_sdk_bundle_library_py.build.get_package_share_directory',
        return_value='/dummy/share/path',
    )
    @patch('intrinsic_sdk_bundle_library_py.build.get_sdk_version', return_value='v1.0.0')
    @patch('os.makedirs')
    @patch('os.path.isfile', return_value=True)
    @patch('os.path.isdir', return_value=False)
    @patch('builtins.open', new_callable=mock_open)
    @patch('intrinsic_sdk_bundle_library_py.build.run_command')
    def test_build_container_service_repo_root_preserves_explicit_overlay_source(
        self,
        mock_run_command,
        mock_file,
        mock_isdir,
        mock_isfile,
        mock_makedirs,
        mock_get_version,
        mock_get_share,
    ):
        args = _make_container_args(
            service_name='test_service',
            service_package='test_package',
            overlay_source='custom/pkg',
        )

        build.build_container(args)

        build_cmd = _find_build_cmd(mock_run_command)
        self.assertIn('OVERLAY_SOURCE=custom/pkg', build_cmd)
        self.assertNotIn('OVERLAY_SOURCE=.', build_cmd)

    @patch(
        'intrinsic_sdk_bundle_library_py.build.get_package_share_directory',
        return_value='/dummy/share/path',
    )
    @patch('intrinsic_sdk_bundle_library_py.build.get_sdk_version', return_value='v1.0.0')
    @patch('os.makedirs')
    @patch('builtins.open', new_callable=mock_open)
    @patch('intrinsic_sdk_bundle_library_py.build.run_command')
    def test_build_container_overlay_and_source_dir_conditions(
        self,
        mock_run_command,
        mock_file,
        mock_makedirs,
        mock_get_version,
        mock_get_share,
    ):
        cases = [
            ('workspace_with_src_sdk_ros', True, True, {
                'service_name': 'test_service', 'service_package': 'test_package',
            }),
            ('non_repo_root_without_package_xml', False, False, {
                'service_name': 'test_service', 'service_package': 'test_package',
            }),
            ('skill_at_repo_root', False, True, {
                'skill_name': 'test_skill', 'skill_package': 'test_package',
            }),
        ]
        for label, is_dir, is_file, arg_overrides in cases:
            with self.subTest(label=label):
                mock_run_command.reset_mock()
                with patch('os.path.isdir', return_value=is_dir), patch(
                    'os.path.isfile', return_value=is_file
                ):
                    build.build_container(_make_container_args(**arg_overrides))
                build_cmd = _find_build_cmd(mock_run_command)
                self.assertFalse(any(a.startswith('OVERLAY_SOURCE=') for a in build_cmd))

        mock_run_command.reset_mock()
        with patch('os.path.isdir', return_value=False), patch(
            'os.path.isfile', return_value=False
        ), patch('sys.stderr', new_callable=io.StringIO) as mock_stderr:
            build.build_container(
                _make_container_args(
                    skill_name='test_skill',
                    skill_package='test_package',
                    source_dir='custom_src',
                )
            )
        build_cmd = _find_build_cmd(mock_run_command)
        self.assertIn('SOURCE_DIR=custom_src', build_cmd)
        self.assertEqual(mock_stderr.getvalue(), '')

        mock_run_command.reset_mock()
        with patch('os.path.isdir', return_value=False), patch(
            'os.path.isfile', return_value=False
        ), patch('sys.stderr', new_callable=io.StringIO) as mock_stderr:
            build.build_container(
                _make_container_args(
                    service_name='test_service',
                    service_package='test_package',
                    source_dir='legacy_src',
                )
            )
        build_cmd = _find_build_cmd(mock_run_command)
        self.assertIn('SOURCE_DIR=legacy_src', build_cmd)
        self.assertIn('--source-dir is deprecated', mock_stderr.getvalue())

    @patch('intrinsic_sdk_bundle_library_py.build.get_sdk_version', return_value=None)
    @patch('os.makedirs')
    @patch('builtins.open', new_callable=mock_open)
    @patch('intrinsic_sdk_bundle_library_py.build.run_command')
    def test_build_container_omits_tag_when_sdk_version_missing(
        self, mock_run_command, mock_file, mock_makedirs, mock_get_version
    ):
        args = _make_container_args(
            service_name='test_service',
            service_package='test_package',
        )

        build.build_container(args)

        build_cmd = _find_build_cmd(mock_run_command)
        self.assertFalse(any(a.startswith('TAG=') for a in build_cmd))


if __name__ == '__main__':
    unittest.main()
