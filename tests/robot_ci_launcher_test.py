"""Exercise the real CI launcher acceptance contract without board devices."""
import os
from pathlib import Path
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
COMPLETE = """[ROBOT_CI] WHEEL_CHECK=PASS wheels=3 directions=2 stopped=1
[ROBOT_CI] PERF_BEGIN windows=2 duration_s=10 min_fps=28.00
[ROBOT_CI] PERF_WINDOW index=1/2 elapsed_s=10.00 processed=300 effective_fps=30.00
[ROBOT_CI] PERF_WINDOW index=2/2 elapsed_s=10.00 processed=300 effective_fps=30.00
[ROBOT_CI] PERF_SUMMARY windows=2 elapsed_s=20.00 processed=600 effective_fps=30.00
[ROBOT_CI] WHEEL_STOP=PASS wheels=3
[ROBOT_CI] SAFE_POSE=PASS pose=carry source=flow
[ROBOT_CI] APPLICATION_PASS flow=1 perf_windows=2 processed=600 elapsed_s=20.00 effective_fps=30.00 min_fps=28.00 wheels=3 directions=2 ball_seen=0 ball_drive=1 bucket_drive=1 safe_stop=1
"""
PARK_TRACE = """[ROBOT_CI] CI_PARK_BEGIN target=1977,854,3038,2859,2049
[ROBOT_CI] CI_PARK_PASS elapsed_ms=2375 samples=3 actual=1977,854,3038,2859,2049
"""
PICK_PARK = (COMPLETE.replace("[ROBOT_CI] WHEEL_STOP=", PARK_TRACE + "[ROBOT_CI] WHEEL_STOP=")
             .replace("pose=carry source=flow", "pose=ci-park source=pick-park")
             .replace("bucket_drive=1 safe_stop=1", "bucket_drive=0 safe_stop=1 mode=pick-park"))


class RobotCiLauncherTest(unittest.TestCase):
    def launch(self, output=COMPLETE, status=0, minimum="28", feetech_dev="auto",
               usb_ids=("0ac8:0346", "1a86:55d3"), demo=False,
               fail_first=False, recovery_status=0, packaged_ci=False,
               include_ci_config=True, pick_park_flag=None):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            (root / "build").mkdir()
            (root / "models").mkdir()
            (root / "bin").mkdir()
            (root / "config").mkdir()
            (root / "config/lekiwi_pick_config.txt").touch()
            if include_ci_config:
                for config in ("config/lekiwi_pick_ci_config.txt", "config/lekiwi_pick_park_config.txt"):
                    (root / config).write_bytes((ROOT / config).read_bytes())
            lsusb_cases = "".join(
                f'    *{device}*) echo "ID {device}" ;;\n' for device in usb_ids
            )
            for name, text in [
                ("lsusb", 'case "$*" in\n' + lsusb_cases + "    *) exit 1 ;;\nesac"),
                ("sleep", ":"),
            ]:
                helper = root / "bin" / name
                helper.write_text("#!/bin/sh\n" + text + "\n")
                helper.chmod(0o755)
            (root / "models/tennis.rknn").touch()
            script_name = "run_robot_ci_once.sh"
            if demo:
                script_name = "run_single_pick_demo_once.sh"
            elif packaged_ci:
                script_name = "run_single_pick_ci_once.sh"
            script = root / script_name
            for name in (script_name, "run_single_pick_ci_once.sh"):
                destination = root / name
                destination.write_bytes((ROOT / name).read_bytes())
                destination.chmod(0o755)
            binary = root / ("bin/tennis" if demo or packaged_ci else "build/tennis")
            first_failure = (
                'if [ ! -e .attempted ]; then touch .attempted; exit 1; fi\n'
                if fail_first else ''
            )
            binary.write_text(
                '#!/bin/sh\n'
                'printf \'APP_ARGS:%s\\n\' "$*"\n'
                f'[ "$1" = test-new-arm ] && exit {recovery_status}\n'
                'printf \'MIN_FPS:%s\\n\' "$ROBOT_CI_MIN_FPS"\n'
                + first_failure + "cat <<'OUTPUT'\n" + output + "OUTPUT\nexit " + str(status) + "\n"
            )
            binary.chmod(0o755)
            env = dict(os.environ, FEETECH_DEV=feetech_dev,
                       PATH=str(root / "bin") + os.pathsep + os.environ["PATH"])
            env.pop("MODEL_PATH", None)
            args = [] if demo else [minimum]
            if pick_park_flag:
                args.insert(0, pick_park_flag)
            return subprocess.run(["sh", str(script), *args], env=env,
                                  capture_output=True, text=True, timeout=5)

    def test_demo_retries_after_carry_recovery_and_has_no_fps_gate(self):
        output = (COMPLETE.replace("min_fps=28.00", "min_fps=0.00")
                  .replace("effective_fps=30.00", "effective_fps=0.01")
                  .replace("ball_seen=0", "ball_seen=1"))
        result = self.launch(output, demo=True, fail_first=True, include_ci_config=False)
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        self.assertIn("MIN_FPS:0", result.stdout)
        self.assertRegex(result.stdout, r"APP_ARGS:.* --robot-ci-once\n")
        self.assertNotIn("--pick-config", result.stdout)
        self.assertIn("SAFE_POSE=PASS pose=carry try=1", result.stdout)
        self.assertIn("[ROBOT_DEMO] RESULT=PASS attempts=2", result.stdout)

    def test_packaged_single_ci_requires_its_config(self):
        result = self.launch(packaged_ci=True)
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        self.assertIn("--robot-ci-once --pick-config ", result.stdout)
        self.assertIn("/config/lekiwi_pick_ci_config.txt", result.stdout)
        result = self.launch(packaged_ci=True, include_ci_config=False)
        self.assertEqual(result.returncode, 1, result.stdout)
        self.assertIn("reason=missing_pick_config", result.stdout)
        self.assertNotIn("APP_ARGS:", result.stdout)

    def test_pick_park_passes_both_flag_spellings_to_application(self):
        for flag in ("--pick-park", "--pick-par"):
            with self.subTest(flag=flag):
                result = self.launch(PICK_PARK, packaged_ci=True, pick_park_flag=flag)
                self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
                self.assertRegex(result.stdout, r"APP_ARGS:.* --pick-park\n")
                self.assertIn("/config/lekiwi_pick_park_config.txt", result.stdout)
                self.assertIn("RESULT=PASS attempts=1", result.stdout)

    def test_pick_park_requires_its_own_completion_and_carry_feedback(self):
        for output in (COMPLETE,
                       PICK_PARK.replace("bucket_drive=0", "bucket_drive=1"),
                       PICK_PARK.replace("samples=3", "samples=2"),
                       PICK_PARK.replace("source=pick-park", "source=flow")):
            with self.subTest(output=output):
                result = self.launch(output, packaged_ci=True, pick_park_flag="--pick-park")
                self.assertNotEqual(result.returncode, 0, result.stdout)
                self.assertNotIn("RESULT=PASS", result.stdout)
        full = self.launch(PICK_PARK, packaged_ci=True)
        self.assertNotEqual(full.returncode, 0, full.stdout)
        self.assertNotIn("--pick-park", next(line for line in full.stdout.splitlines()
                                             if line.startswith("APP_ARGS:")))

    def test_park_failure_does_not_replay_manipulator_motion(self):
        output = PARK_TRACE.splitlines()[0] + "\n"
        result = self.launch(output, status=1, packaged_ci=True, pick_park_flag="--pick-park")
        self.assertNotEqual(result.returncode, 0, result.stdout)
        self.assertIn("reason=park_sequence_failed", result.stdout)
        self.assertNotIn("SAFE_POSE_BEGIN", result.stdout)
        self.assertNotIn("ATTEMPT_BEGIN index=2/2", result.stdout)

    def test_demo_requires_actual_ball_and_safe_recovery(self):
        result = self.launch(COMPLETE.replace("min_fps=28.00", "min_fps=0.00"), demo=True)
        self.assertNotEqual(result.returncode, 0)
        self.assertIn("reason=ball_not_seen", result.stdout)
        self.assertNotIn("ATTEMPT_BEGIN index=2/2", result.stdout)
        result = self.launch(demo=True, fail_first=True, recovery_status=1)
        self.assertNotEqual(result.returncode, 0)
        self.assertIn("reason=safe_pose_recovery_failed", result.stdout)
        self.assertNotIn("ATTEMPT_BEGIN index=2/2", result.stdout)

    def test_complete_flow_and_exit_are_both_required(self):
        passed = self.launch()
        self.assertEqual(passed.returncode, 0, passed.stdout + passed.stderr)
        self.assertIn("RESULT=PASS attempts=1", passed.stdout)
        for output, status in [
            ("", 0), (COMPLETE, 7),
            (COMPLETE.replace("effective_fps=30.00", "effective_fps=27.00"), 0),
            (COMPLETE.replace("min_fps=28.00", "min_fps=15.00"), 0),
            (COMPLETE.replace("APPLICATION_PASS", "ATTEMPT_PASS"), 0),
            (COMPLETE.replace("perf_windows=2", "perf_windows=1"), 0),
            (COMPLETE.replace("safe_stop=1", "safe_stop=0"), 0),
            (COMPLETE.replace("ball_drive=1", "ball_drive=0"), 0),
            (COMPLETE[:COMPLETE.index("[ROBOT_CI] APPLICATION_PASS")], 0),
            (COMPLETE.replace("processed=600", "processed=0"), 0),
            (COMPLETE.replace("elapsed_s=20.00", "elapsed_s=19.99"), 0),
            (COMPLETE.replace("directions=2", "directions=1"), 0),
            (COMPLETE.replace("wheels=3", "wheels=2"), 0),
            (COMPLETE + COMPLETE, 0),
        ]:
            with self.subTest(output=output, status=status):
                result = self.launch(output, status)
                self.assertNotEqual(result.returncode, 0, result.stdout)
                self.assertNotIn("RESULT=PASS", result.stdout)

    def test_only_the_final_application_verdict_establishes_success(self):
        verdict = COMPLETE[COMPLETE.index("[ROBOT_CI] APPLICATION_PASS"):]
        passed = self.launch(verdict)
        self.assertEqual(passed.returncode, 0, passed.stdout + passed.stderr)
        # Failed runs may still print arbitrary diagnostic summaries.
        diagnostics = COMPLETE[:COMPLETE.index("[ROBOT_CI] APPLICATION_PASS")]
        failed = self.launch(diagnostics + "Different error wording\n", 1)
        self.assertNotEqual(failed.returncode, 0, failed.stdout)
        self.assertNotIn("RESULT=PASS", failed.stdout)

    def test_invalid_threshold_never_runs_the_application(self):
        for minimum in ("NaN", "0", "-1", "1001", "28 trailing"):
            with self.subTest(minimum=minimum):
                result = self.launch(minimum=minimum)
                self.assertNotEqual(result.returncode, 0)
                self.assertNotIn("PERF_BEGIN", result.stdout)

    def test_uart6_mode_skips_cdc_precheck_and_enters_application(self):
        result = self.launch(feetech_dev="/dev/ttyS6", usb_ids=("0ac8:0346",))
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        self.assertIn("TRANSPORT=uart6", result.stdout)
        self.assertIn("FEETECH_DEV=/dev/ttyS6", result.stdout)
        self.assertIn("RESULT=PASS attempts=1", result.stdout)
        app_lines = [line for line in result.stdout.splitlines()
                     if line.startswith("APP_ARGS:")]
        self.assertTrue(app_lines, result.stdout)
        self.assertEqual(app_lines[0].split().count("/dev/ttyS6"), 2)

    def test_uart6_mode_still_requires_uvc_camera_precheck(self):
        result = self.launch(feetech_dev="/dev/ttyS6", usb_ids=())
        self.assertNotEqual(result.returncode, 0, result.stdout)
        self.assertNotIn("ATTEMPT_BEGIN", result.stdout)
        self.assertIn("reason=uvc_camera_missing", result.stdout)

    def test_usb_modes_still_require_cdc_controller_precheck(self):
        for feetech_dev in ("auto", "usb", "/dev/ttyACM0"):
            with self.subTest(feetech_dev=feetech_dev):
                result = self.launch(feetech_dev=feetech_dev, usb_ids=("0ac8:0346",))
                self.assertNotEqual(result.returncode, 0, result.stdout)
                self.assertNotIn("ATTEMPT_BEGIN", result.stdout)
                self.assertIn("reason=usb_device_missing", result.stdout)


if __name__ == "__main__":
    unittest.main()
