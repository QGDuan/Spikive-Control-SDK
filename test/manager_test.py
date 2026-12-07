#!/usr/bin/env python3
"""Exercise real process ownership and the public ROS interfaces on a rostest master."""
import os
from pathlib import Path
import shlex
import signal
import subprocess
import tempfile
import time
import unittest
from concurrent.futures import ThreadPoolExecutor

import rosgraph
import rosnode
import rospy
import rostest
import yaml
from mavros_msgs.msg import State
from std_msgs.msg import Bool
from spikive_control_sdk.msg import AutoManager
from spikive_control_sdk.srv import ManageLaunch, ManageLaunchRequest

START = ManageLaunchRequest.START
STOP = ManageLaunchRequest.STOP
PREFIX = "/drone_23_"


class ManagerLifecycle(unittest.TestCase):
    def setUp(self):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.root = Path(directory.name)
        self.names = ["LIO", "Planner", "WaypointRecorder", "Localization"]
        dependencies = [[], ["LIO"], ["Planner"], ["LIO", "WaypointRecorder"]]
        launches = {}
        for name, deps in zip(self.names, dependencies):
            node = name.lower()
            script = (f"import os, rospy; from pathlib import Path; "
                      f"Path({str(self.root / node)!r}).write_text(str(os.getpid())); "
                      f"rospy.init_node('fixture_{node}'); rospy.spin()")
            launches[name] = dict(launch_cmd="exec python3 -c " + shlex.quote(script),
                                  nodes=["/fixture_" + node], depends_on=deps, start_timeout=5)
        # An additional criterion lets the test force a partial launch or a timeout.
        if self._testMethodName == "test_interlock_and_timeout":
            launches["LIO"]["nodes"].append("/missing_node")
        else:
            # Both ROS nodes belong to LIO's process group.
            child = launches["LIO"]["launch_cmd"][5:]
            probe = "python3 -c " + shlex.quote("import rospy; rospy.init_node('readiness_probe'); rospy.spin()")
            launches["LIO"]["launch_cmd"] = child + " & " + probe + " & wait"
            launches["LIO"]["nodes"].append("/readiness_probe")
        launches["Planner"]["ready_delay"] = 1.0
        config = self.root / "profile.yaml"
        boot_drivers = []
        if self._testMethodName == "test_boot_driver":
            boot_drivers = ["Lidar_Driver"]
            launches["Lidar_Driver"] = dict(nodes=["/fixture_lidar"], launch_cmd="exit 1")
            launches["LIO"]["depends_on"] = boot_drivers
        config.write_text(yaml.safe_dump({"launches": launches}))
        rospy.set_param("/node_manager/boot_drivers", boot_drivers)
        self.manager = subprocess.Popen(["rosrun", "spikive_control_sdk", "node_manager.py",
                                         "_drone_id:=23", "_config_path:=" + str(config),
                                         "_log_root:=" + str(self.root)])
        self.addCleanup(self.stop_process, self.manager)
        self.service = PREFIX + "manage_launch"
        rospy.wait_for_service(self.service, timeout=15)
        self.state = rospy.Publisher("/mavros/state", State, queue_size=1, latch=True)
        self.addCleanup(self.state.unregister)

    @staticmethod
    def stop_process(proc):
        if proc.poll() is None:
            proc.send_signal(signal.SIGINT)
            proc.wait(timeout=20)

    def probe(self, node='readiness_probe'):
        proc = subprocess.Popen(["python3", "-c", f"import rospy; rospy.init_node({node!r}); rospy.spin()"])
        self._probe_process = proc
        self.addCleanup(self.stop_process, proc)
        self.wait_until(lambda: "/" + node in rosnode.get_node_names())

    def call(self, name, operation):
        return rospy.ServiceProxy(self.service, ManageLaunch)(name, operation)

    def assert_call(self, name, operation):
        result = self.call(name, operation)
        self.assertTrue(result.success, result.message)
        self.assertEqual(result.state, "ready" if operation == START else "stopped")

    def wait_until(self, condition, timeout=25):
        deadline = time.monotonic() + timeout
        while not condition():
            if time.monotonic() >= deadline:
                self.fail("Timed out waiting for fixture state")
            time.sleep(0.05)

    def status(self):
        return rospy.wait_for_message(PREFIX + "auto_manager_status", AutoManager, timeout=5)

    def slam_expected(self):
        return rospy.wait_for_message(PREFIX + "slam_expected", Bool, timeout=3).data

    def keep_disarmed(self):
        timer = rospy.Timer(rospy.Duration(0.2), lambda _: self.state.publish(State(armed=False)))
        self.addCleanup(timer.shutdown)

    def pid(self, name):
        pid = int((self.root / name.lower()).read_text())
        os.kill(pid, 0)
        return pid

    def test_dependencies_and_mixed_operations(self):
        self.keep_disarmed()
        self.assertFalse(self.slam_expected())
        # No member, then one of two members, of LIO is present.
        self.assertEqual(list(self.call("Planner", START).unready_dependencies), ["LIO"])
        self.assertFalse((self.root / "planner").exists())
        self.probe()
        self.assertEqual(list(self.call("Planner", START).unready_dependencies), ["LIO"])
        self.assertEqual(list(self.call("Localization", START).unready_dependencies), ["LIO", "WaypointRecorder"])
        self.assertIn("external", self.call("LIO", STOP).message)
        self.stop_process(self._probe_process)
        self.wait_until(lambda: "/readiness_probe" not in rosnode.get_node_names())
        self.assert_call("LIO", START)
        self.assertTrue(self.slam_expected())
        lio_pid = self.pid("LIO")
        with ThreadPoolExecutor(1) as executor:
            pending = executor.submit(self.call, "Planner", START)
            self.wait_until(lambda: (self.root / "planner").exists())
            self.assertEqual(self.call("Planner", START).state, "starting")
            self.assertEqual(self.call("LIO", STOP).state, "conflict")
            self.assertTrue(pending.result(timeout=15).success)
        self.assert_call("Planner", START)
        planner_pid = self.pid("Planner")
        self.assert_call("WaypointRecorder", START)
        waypoint_pid = self.pid("WaypointRecorder")
        self.assert_call("Planner", STOP)
        self.assertEqual(self.pid("LIO"), lio_pid)
        self.assertEqual(self.pid("WaypointRecorder"), waypoint_pid)
        with self.assertRaises(ProcessLookupError):
            os.kill(planner_pid, 0)
        self.assert_call("Planner", STOP)
        self.assert_call("All", START)
        self.assertEqual(self.pid("WaypointRecorder"), waypoint_pid)
        planner_pid = self.pid("Planner")
        self.assert_call("LIO", STOP)
        self.assertFalse(self.slam_expected())
        self.assertEqual(self.pid("Planner"), planner_pid)
        self.assertEqual(self.pid("WaypointRecorder"), waypoint_pid)
        self.assertEqual(self.status().mode, "partial")
        self.assert_call("All", STOP)
        self.assertFalse(set(rosnode.get_node_names()) & {"/fixture_" + n.lower() for n in self.names})

    def test_all_service(self):
        _, subscriptions, _ = rosgraph.Master(rospy.get_name()).getSystemState()
        self.assertNotIn(PREFIX + "command_topic", dict(subscriptions))
        self.keep_disarmed()
        with ThreadPoolExecutor(1) as executor:
            pending = executor.submit(self.call, "All", START)
            self.wait_until(lambda: self.status().starting)
            self.assertEqual(self.call("All", START).state, "starting")
            self.assertEqual(self.call("All", STOP).state, "conflict")
            self.assertEqual(pending.result(timeout=30).state, "ready")
            pids = [self.pid(n) for n in self.names]
            self.assert_call("All", START)
            self.assertEqual([self.pid(n) for n in self.names], pids)
            pending = executor.submit(self.call, "All", STOP)
            self.wait_until(lambda: self.status().stopping)
            self.assertEqual(self.call("All", STOP).state, "stopping")
            self.assertEqual(pending.result(timeout=30).state, "stopped")
        self.assert_call("All", STOP)
        self.assertEqual(self.status().mode, "idle")
        self.assert_call("LIO", START)
        self.assertNotEqual(self.pid("LIO"), pids[0])
        self.assert_call("LIO", STOP)

    def test_boot_driver(self):
        self.keep_disarmed()
        self.assertEqual(list(self.call("LIO", START).unready_dependencies), ["Lidar_Driver"])
        self.probe("fixture_lidar")
        self.wait_until(lambda: self.status().lidar_driver_status == 2)
        self.assertEqual(self.status().mode, "idle")
        for operation in (START, STOP):
            self.assertIn("start_up.sh", self.call("Lidar_Driver", operation).message)
        self.assert_call("All", START)
        self.assert_call("All", STOP)
        self.assertIsNone(self._probe_process.poll())
        self.assertEqual(self.status().lidar_driver_status, 2)
        self.assertEqual(self.status().mode, "idle")

    def test_interlock_and_timeout(self):
        self.assertFalse(self.call("unknown", START).success)
        self.assertFalse(self.call("LIO", 99).success)
        self.assert_call("Planner", STOP)
        result = self.call("All", START)
        self.assertIn("not READY", result.message)
        self.assertNotIn("/fixture_lio", rosnode.get_node_names())
        self.state.publish(State(armed=True))
        self.wait_until(lambda: self.status().armed)
        for operation in (START, STOP):
            self.assertIn("armed", self.call("LIO", operation).message)
        time.sleep(3.1)
        self.assert_call("Planner", STOP)
        self.probe("missing_node")
        self.assertIn("stale", self.call("LIO", STOP).message)


if __name__ == "__main__":
    rospy.init_node("manager_lifecycle_test")
    rostest.rosrun("spikive_control_sdk", "manager_lifecycle", ManagerLifecycle)
