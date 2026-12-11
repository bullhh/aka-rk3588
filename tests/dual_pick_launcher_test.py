"""Run the real launchers with a fake executable and isolated device paths."""

import os
from pathlib import Path
import select
import shutil
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]


class DualPickLauncherTests(unittest.TestCase):
    def test_ci_streams_logs_before_publisher_exit_and_preserves_failure(self):
        implementations = {
            Path(path).resolve()
            for name in ('awk', 'mawk', 'gawk', 'busybox')
            if (path := shutil.which(name))
        }
        self.assertTrue(implementations, 'an awk implementation is required')
        for implementation in sorted(implementations):
            with self.subTest(awk=str(implementation)), tempfile.TemporaryDirectory() as directory:
                root = Path(directory)
                (root / 'awk').symlink_to(implementation)
                checker = root / 'run_dual_pick_ci_once.sh'
                checker.write_text((ROOT / checker.name).read_text())
                publisher = root / 'run_dual_pick.sh'
                # The producer cannot finish until its first line is observed.
                # A checker buffering input therefore fails without timing races
                # between periodically generated lines.
                publisher.write_text(
                    '#!/bin/sh\nprintf "LIVE_OUTPUT\\n"\nread -r release\nexit 7\n')
                publisher.chmod(0o755)
                env = dict(os.environ, PATH=str(root) + os.pathsep + os.environ['PATH'])
                with subprocess.Popen(
                    ['sh', str(checker), '--min-fps', '28'], env=env,
                    stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                ) as process:
                    try:
                        readable, _, _ = select.select([process.stdout], [], [], 3)
                        first = os.read(process.stdout.fileno(), 4096) if readable else b''
                    finally:
                        remaining, errors = process.communicate(b'continue\n', timeout=5)
                self.assertIn(b'LIVE_OUTPUT\n', first,
                              f'checker held output until producer exit: {errors!r}')
                self.assertEqual(process.returncode, 7, errors)
                self.assertNotIn(b'DUAL_PICK_CI_CHECK_PASS', first + remaining)

    def launch(self, ci=True, status=0, args=(), complete=True,
               fps='30', reported_threshold=None, windows=2, duration='62000', perf='pass',
               control=True, control_session='17', control_status='ok', final=True, checks='31', cleanup='1',
               final_session='17', final_count=1, drops='0', after_final='',
               demo=False, ball_seen=False, cycles='1', park_config=True):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            for name in ('bin', 'models', 'config'):
                (root / name).mkdir()
            for name in ('models/tennis.rknn', 'config/lekiwi_calibration.json',
                         'config/lekiwi_pick_config.txt'):
                (root / name).touch()
            if park_config:
                (root / 'config/lekiwi_pick_park_config.txt').touch()
            shutil.copyfile(ROOT / 'run_dual_pick.sh', root / 'run_dual_pick.sh')
            (root / 'run_dual_pick.sh').chmod(0o755)
            for name in ('run_dual_pick_ci_once.sh', 'run_dual_pick_demo_once.sh'):
                (root / name).write_text((ROOT / name).read_text())
                (root / name).chmod(0o755)
            executable = root / 'bin/tennis-perception'
            threshold = reported_threshold or ('0' if demo else args[-1] if args else '15')
            log = 'echo "ROBOT_CONFIG_APPLIED session=17 chunks=9 crc=0x1234"\n'
            if ball_seen:
                log += 'echo "STARRY_ROBOT_BALL_SEEN ball_seen=1 seq=1"\n'
            for window in range(1, windows + 1):
                log += (f'echo "STARRY_ROBOT_CI_PERF_WINDOW index={window}/2 '
                        f'elapsed_ms=10000 inferences=300 effective_fps={fps} '
                        f'threshold={threshold}"\n')
            if complete:
                if control:
                    log += (f'echo "ROBOT_CONTROL_DONE session={control_session} '
                            f'status={control_status} cycles={cycles} checks={checks}"\n')
                log += f'echo "STARRY_ROBOT_CI_DONE perf={perf} duration_ms={duration}"\n'
            if final:
                for _ in range(final_count):
                    log += (f'echo "DUAL_PICK_APPLICATION_PASS session={final_session} checks={checks} perf_windows=2 '
                            f'min_fps={threshold} duration_ms={duration} cleanup={cleanup} ivc_dropped={drops}"\n')
            log += after_final
            executable.write_text('#!/bin/sh\nprintf "%s\\n" "$@"\n' + log +
                                  f'exit {status}\n')
            executable.chmod(0o755)
            env = dict(os.environ)
            env.pop('_AKA_DUAL_PICK_CI_ONCE', None)
            env.pop('_AKA_DUAL_PICK_CI_MIN_FPS', None)
            env.pop('_AKA_DUAL_PICK_DEMO_ONCE', None)
            env.pop('_AKA_DUAL_PICK_CI_PICK_PARK', None)
            script = 'run_dual_pick_ci_once.sh' if ci else 'run_dual_pick.sh'
            if demo:
                script = 'run_dual_pick_demo_once.sh'
            return subprocess.run(['sh', str(root / script), *args], env=env,
                                  capture_output=True, text=True, timeout=5)

    def test_demo_has_no_fps_gate_and_requires_actual_ball_and_control_reply(self):
        result = self.launch(demo=True, ball_seen=True, fps='0.01', park_config=False)
        self.assertEqual(result.returncode, 0, result.stderr + result.stdout)
        self.assertIn('--robot-demo-once\n', result.stdout)
        self.assertNotIn('--min-fps\n', result.stdout)
        self.assertIn('/config/lekiwi_pick_config.txt\n', result.stdout)
        self.assertIn('DUAL_PICK_DEMO_PASS ball_seen=1', result.stdout)
        self.assertIn('reason=ball-not-seen', self.launch(demo=True).stdout)
        result = self.launch(demo=True, ball_seen=True, control=False)
        self.assertNotEqual(result.returncode, 0, result.stdout)
        self.assertNotIn('DUAL_PICK_DEMO_PASS', result.stdout)

    def test_explicit_gate_is_forwarded(self):
        for threshold in ('28', '19', '23.5'):
            with self.subTest(threshold=threshold):
                result = self.launch(args=('--min-fps', threshold))
                self.assertEqual(result.returncode, 0, result.stderr + result.stdout)
                self.assertIn('DUAL_PICK_CI_CHECK_PASS', result.stdout)
                self.assertNotIn('ZEPHYR_', result.stdout)
                self.assertIn('--robot-ci-once\n--min-fps\n' + threshold + '\n',
                              result.stdout)
                self.assertIn('/config/lekiwi_pick_config.txt\n', result.stdout)

    def test_pick_park_requires_distinct_checks_without_a_pick_place_cycle(self):
        short = ('--pick-park', '--min-fps', '28')
        result = self.launch(args=short, duration='40400', checks='126', cycles='0')
        self.assertEqual(result.returncode, 0, result.stdout)
        self.assertIn('--pick-park\n', result.stdout)
        self.assertIn('/config/lekiwi_pick_park_config.txt\n', result.stdout)
        self.assertIn('DUAL_PICK_CI_CHECK_PASS', result.stdout)
        for checks, cycles, args in (('31', '0', short), ('126', '1', short),
                                     ('126', '0', ('--min-fps', '28'))):
            with self.subTest(checks=checks, cycles=cycles, args=args):
                result = self.launch(args=args, duration='62000', checks=checks, cycles=cycles)
                self.assertNotEqual(result.returncode, 0, result.stdout)

    def test_pick_park_requires_its_own_configuration(self):
        result = self.launch(args=('--pick-park', '--min-fps', '28'), park_config=False)
        self.assertEqual(result.returncode, 1, result.stdout)
        self.assertIn('/config/lekiwi_pick_park_config.txt', result.stdout)
        self.assertNotIn('ROBOT_CONFIG_APPLIED', result.stdout)

    def test_intermediate_completion_without_application_verdict_is_rejected(self):
        result = self.launch(args=('--min-fps', '19'), final=False)
        self.assertNotEqual(result.returncode, 0, result.stdout)

    def test_final_verdict_requires_cleanup_current_session_and_new_feedback(self):
        for case in ({'checks': '7'}, {'cleanup': '0'}, {'drops': '1'},
                     {'final_session': '16'}, {'final_count': 2},
                     {'after_final': 'echo "DUAL_PICK_APPLICATION_FAIL reason=late-error"\n'}):
            with self.subTest(case=case):
                result = self.launch(args=('--min-fps', '19'), **case)
                self.assertNotEqual(result.returncode, 0, result.stdout)
                self.assertNotIn('DUAL_PICK_CI_CHECK_PASS', result.stdout)

    def test_ci_requires_a_finite_positive_explicit_gate(self):
        for args in ((), ('--min-fps',), ('--wrong', '28'), ('--min-fps', 'NaN'),
                     ('--min-fps', '0'), ('--min-fps', '-1'), ('--min-fps', '1001'),
                     ('--min-fps', '28.001'), ('--min-fps', '19', '--extra')):
            with self.subTest(args=args):
                result = self.launch(args=args)
                self.assertNotEqual(result.returncode, 0)
                self.assertNotIn('STARRY_ROBOT_CI_PERF_WINDOW', result.stdout)

    def test_success_requires_both_windows_and_full_completion_on_publisher(self):
        for case in ({'complete': False}, {'windows': 1}, {'fps': '27.99'},
                     {'reported_threshold': '15'}, {'duration': '61000'},
                     {'perf': 'fail'}, {'windows': 3}, {'fps': 'NaN'}):
            with self.subTest(case=case):
                result = self.launch(args=('--min-fps', '28'), **case)
                self.assertNotEqual(result.returncode, 0)

    def test_manual_run_has_no_ci_gate_and_failure_propagates(self):
        result = self.launch(ci=False, park_config=False)
        self.assertNotIn('--min-fps', result.stdout)
        self.assertIn('/config/lekiwi_pick_config.txt\n', result.stdout)
        self.assertEqual(self.launch(status=7, args=('--min-fps', '19')).returncode, 7)

    def test_control_confirmation_must_match_current_config_session(self):
        for case in ({'control': False}, {'control_session': '16'}, {'control_status': 'failed'}):
            with self.subTest(case=case):
                self.assertNotEqual(self.launch(args=('--min-fps', '19'), **case).returncode, 0)


if __name__ == '__main__':
    unittest.main()
