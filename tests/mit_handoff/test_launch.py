"""Offline checks only. Resolve launch callbacks without executing any ROS action."""
import os
from pathlib import Path
import runpy
import shutil
import subprocess
import tempfile
from types import SimpleNamespace
import unittest

from launch import LaunchContext
from launch.actions import DeclareLaunchArgument

ROOT = Path(__file__).resolve().parents[2]


class Service(unittest.TestCase):
    def test_entry(self):
        # Isolate both external commands and the workspace setup, even for --read-only.
        with tempfile.TemporaryDirectory(dir=ROOT / "ros2_ws/build") as folder:
            scripts = Path(folder) / "scripts"
            scripts.mkdir()
            script = scripts / "start_mit_gravity.sh"
            shutil.copyfile(ROOT / "scripts" / script.name, script)
            (scripts / "ros_env.sh").write_text("b601_source_workspace() { :; }\n")
            for tool in ["ros2", "systemd-run"]:
                stub = scripts / tool
                stub.write_text('#!/bin/bash\necho ' + tool + '\nprintf "%s\\n" "$@"\nexit "${RC:-0}"\n')
                stub.chmod(0o700)
            env = dict(PATH=f"{scripts}:/usr/bin:/bin", ROS_DOMAIN_ID="106", ROS_LOCALHOST_ONLY="1")
            for args in ([], ["--recover"], ["--read-only"]):
                result = subprocess.run(["bash", script, *args], env=env, check=True,
                                        text=True, capture_output=True)
                lines = result.stdout.splitlines()
                self.assertFalse(any(line.endswith(":=") for line in lines))
                if args == ["--read-only"]:
                    self.assertEqual(lines[0], "ros2")
                    self.assertIn("dm_enable_motors:=false", lines)
                    continue
                self.assertEqual(lines[0], "systemd-run")
                for token in ["--user", "--unit=b601-v3-mit.service", "--property=Restart=no",
                              "--setenv=ROS_DOMAIN_ID=106", "mit_stiffness_switching:=false",
                              "mit_gravity_compensation:=true", "use_safety:=true", "mit_recenter_check_collisions:=true",
                              "mit_recenter_on_startup:=" + ("false" if args else "true")]:
                    self.assertIn(token, lines)
            failed = subprocess.run(["bash", script], env=dict(env, RC="11"),
                                    capture_output=True, text=True)
            self.assertEqual(failed.returncode, 11)
            self.assertEqual(failed.stdout.splitlines().count("systemd-run"), 1)
            self.assertNotIn("已提交", failed.stdout)

    def test_callbacks(self):
        definition = runpy.run_path(str(ROOT / "ros2_ws/src/b601_bringup/launch/bringup.launch.py"))
        generate = definition["generate_launch_description"]
        callbacks = {}
        generate.__globals__["OpaqueFunction"] = lambda function: callbacks.setdefault(
            function.__name__, function)
        generate.__globals__.update(Node=lambda **kw: SimpleNamespace(**kw),
                                    LaunchDescription=lambda items: items,
                                    RegisterEventHandler=lambda handler: handler,
                                    OnProcessExit=lambda **kw: SimpleNamespace(**kw))
        ctx = LaunchContext()
        for item in generate():
            if isinstance(item, DeclareLaunchArgument):
                item.execute(ctx)
        ctx.launch_configurations.update(hardware="dm", dm_enable_motors="true",
                                         dm_command_mode="mit_impedance", mit_recenter_on_startup="false")
        success = SimpleNamespace(returncode=0, pid=20)
        failure = SimpleNamespace(returncode=-15, pid=20)
        handler, manager = callbacks["launch_manager"](ctx)
        self.assertIs(handler.target_action, manager)
        self.assertEqual(len(handler.on_exit(failure, ctx)), 2)
        control, feedback, jsb = callbacks["launch_spawners"](ctx)
        self.assertEqual(jsb.arguments[0], "joint_state_broadcaster")
        self.assertIs(feedback.target_action, jsb)
        self.assertFalse(hasattr(feedback.on_exit(failure, ctx)[0], "executable"))
        spawner, = feedback.on_exit(success, ctx)
        self.assertIs(spawner, control.target_action)
        self.assertIn("--activate-as-group", spawner.arguments)
        self.assertIn("b601_mit_arm", spawner.arguments)
        self.assertIn("b601_mit_gripper", spawner.arguments)
        self.assertFalse(hasattr(control.on_exit(failure, ctx)[0], "executable"))
        recenter, = control.on_exit(success, ctx)
        self.assertFalse(recenter.parameters[0]["recenter_on_startup"])
        ctx.launch_configurations.update(dm_enable_motors="false")
        self.assertEqual(len(callbacks["launch_manager"](ctx)), 1)
        self.assertNotIn("--activate-as-group", callbacks["launch_spawners"](ctx)[0].arguments)


if __name__ == "__main__":
    unittest.main()
