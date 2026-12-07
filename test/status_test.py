#!/usr/bin/env python3
import math
import threading
import time
import unittest

import rospy
import rostest
from livox_ros_driver2.msg import CustomMsg
from mavros_msgs.msg import RCIn, State, SysStatus, VehicleInfo
from mavros_msgs.srv import VehicleInfoGet, VehicleInfoGetResponse
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool

from spikive_control_sdk.msg import HealthStatus as H, VersionStatus


class StatusTest(unittest.TestCase):
    def setUp(self):
        self.health = []
        self.versions = []
        self.inputs = {'connected': True, 'sys': 1, 'points': 11000, 'cloud_hz': 10,
                       'odom_hz': 10, 'pose': 'valid', 'rc': [1500] * 6}
        self.release_query = threading.Event()
        self.query_started = threading.Event()
        self.firmware = 0x010e0300
        self.version_valid = False
        self.state = rospy.Publisher('/mavros/state', State, queue_size=1)
        self.sys = rospy.Publisher('/mavros/sys_status', SysStatus, queue_size=1)
        self.cloud = rospy.Publisher('/livox/lidar', CustomMsg, queue_size=1)
        self.odom = rospy.Publisher('/drone_42_visual_slam/odom', Odometry, queue_size=1)
        self.rc = rospy.Publisher('/mavros/rc/in', RCIn, queue_size=1)
        self.slam_expected = rospy.Publisher('/drone_42_slam_expected', Bool, queue_size=1, latch=True)
        self.health_sub = rospy.Subscriber('/nav/status/health', H, self.on_health, queue_size=10)
        self.version_sub = rospy.Subscriber('/nav/status/version', VersionStatus, self.versions.append)
        self.stop = threading.Event()
        self.worker = threading.Thread(target=self.publish_inputs, daemon=True)

    def tearDown(self):
        self.stop.set()
        self.release_query.set()
        if self.worker.is_alive():
            self.worker.join(2)

    def on_health(self, msg):
        self.health.append((time.monotonic(), msg))

    def vehicle_info(self, request):
        self.query_started.set()
        self.release_query.wait(14)
        self.assertEqual((request.sysid, request.compid, request.get_all), (0, 0, False))
        vehicle = VehicleInfo(available_info=3 if self.version_valid else 1,
                              autopilot=12, flight_sw_version=self.firmware)
        return VehicleInfoGetResponse(True, [vehicle])

    def publish_inputs(self):
        next_cloud = next_odom = time.monotonic()
        odom_stamp = rospy.Time.from_sec(100)
        while not self.stop.wait(0.025):
            now = time.monotonic()
            inputs = self.inputs.copy()
            if inputs['connected'] is not None:
                self.state.publish(State(connected=inputs['connected']))
            if inputs['sys'] is not None:
                self.sys.publish(SysStatus(sensors_present=1, sensors_enabled=1, sensors_health=inputs['sys']))
            if inputs['rc'] is not None:
                self.rc.publish(RCIn(rssi=0, channels=inputs['rc']))
            if inputs['cloud_hz'] and now >= next_cloud:
                next_cloud = now + 1 / inputs['cloud_hz'] - 0.004
                self.cloud.publish(CustomMsg(point_num=inputs['points']))
            if inputs['odom_hz'] and now >= next_odom:
                next_odom = now + 1 / inputs['odom_hz'] - 0.004
                if inputs['pose'] != 'stalled':
                    odom_stamp += rospy.Duration.from_sec(0.1)
                msg = Odometry()
                msg.header.frame_id = 'world'
                msg.header.stamp = odom_stamp
                msg.pose.pose.orientation.w = 1
                if inputs['pose'] == 'invalid':
                    msg.pose.pose.position.x = math.nan
                self.odom.publish(msg)

    def until(self, predicate, reason, timeout=6):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if predicate():
                return
            time.sleep(0.025)
        self.fail(reason)

    def expect_health(self, **fields):
        mark = len(self.health)
        self.until(lambda: len(self.health) > mark and all(
            getattr(self.health[-1][1], key) == value for key, value in fields.items()),
            f'expected {fields}')

    def test_status(self):
        self.until(lambda: self.versions, 'initial version missing')
        initial = self.versions[0]
        self.assertEqual(initial.sdk_version, rospy.get_param('~expected_sdk_version'))
        self.assertEqual((initial.flight_controller_version, initial.planner_revision, initial.slam_revision),
                         ('unknown', 'unknown', 'unknown'))
        # A non-latched health subscriber can join after the initial grace period.
        self.expect_health(flight_controller=H.ERROR, mid360_cloud=H.ERROR,
                           slam_odometry=H.ERROR, rc_input=H.UNKNOWN)
        self.worker.start()
        service = rospy.Service('/mavros/vehicle_info_get', VehicleInfoGet, self.vehicle_info)
        self.until(self.query_started.is_set, 'no version query')
        self.expect_health(flight_controller=H.OK, mid360_cloud=H.OK, slam_odometry=H.OK, rc_input=H.OK)
        blocked_at = len(self.health)
        self.until(lambda: len(self.health) >= blocked_at + 4, 'version service blocked health')
        self.release_query.set()
        time.sleep(1.2)
        self.assertEqual(len(self.versions), 1, 'version without autopilot data was published')
        self.version_valid = True
        self.until(lambda: self.versions[-1].flight_controller_version == '1.14.3', 'no valid firmware')
        late = rospy.wait_for_message('/nav/status/version', VersionStatus, timeout=1)
        self.assertEqual(late, self.versions[-1])

        self.inputs.update(points=96, odom_hz=4)
        self.expect_health(mid360_cloud=H.WARN, slam_odometry=H.WARN, rc_input=H.OK)
        self.inputs.update(points=11000, cloud_hz=4, odom_hz=10)
        self.expect_health(mid360_cloud=H.WARN, slam_odometry=H.OK)
        self.inputs.update(cloud_hz=0, pose='stalled')
        self.expect_health(mid360_cloud=H.ERROR, slam_odometry=H.ERROR)
        self.inputs.update(pose='invalid')
        self.expect_health(slam_odometry=H.ERROR)
        self.inputs.update(odom_hz=0, pose='valid')
        self.slam_expected.publish(Bool(data=False))
        self.expect_health(slam_odometry=H.DISABLED)
        self.inputs.update(odom_hz=10)
        self.expect_health(slam_odometry=H.OK)
        self.inputs.update(odom_hz=0)
        self.expect_health(slam_odometry=H.ERROR)
        self.slam_expected.publish(Bool(data=False))
        self.expect_health(slam_odometry=H.DISABLED)
        self.slam_expected.publish(Bool(data=True))
        self.expect_health(slam_odometry=H.ERROR)

        self.inputs.update(sys=0, rc=[])
        self.expect_health(flight_controller=H.ERROR, rc_input=H.ERROR)
        self.inputs.update(sys=1, rc=[1500] * 6)
        self.expect_health(flight_controller=H.OK, rc_input=H.OK)
        self.inputs.update(sys=None, rc=None)
        self.expect_health(flight_controller=H.WARN, rc_input=H.ERROR)
        self.inputs.update(connected=False)
        self.expect_health(flight_controller=H.ERROR, rc_input=H.UNKNOWN)
        self.until(lambda: self.versions[-1].flight_controller_version == 'unknown', 'stale firmware')
        self.firmware = 0x011100ff
        self.inputs.update(connected=True, sys=1, rc=[1500] * 6)
        self.expect_health(flight_controller=H.OK, rc_input=H.OK)
        self.until(lambda: self.versions[-1].flight_controller_version == '1.17.0', 'no reconnect firmware')
        self.inputs.update(connected=None)
        self.expect_health(flight_controller=H.ERROR, rc_input=H.UNKNOWN)
        self.until(lambda: self.versions[-1].flight_controller_version == 'unknown', 'version survived timeout')
        self.assertEqual([v.flight_controller_version for v in self.versions],
                         ['unknown', '1.14.3', 'unknown', '1.17.0', 'unknown'])
        intervals = [b[0] - a[0] for a, b in zip(self.health, self.health[1:])]
        hz = len(intervals) / sum(intervals)
        self.assertTrue(1.85 < hz < 2.15, f'health rate {hz}')
        self.assertLess(max(intervals), 0.85)
        print(f'health rate {hz:.3f} Hz across {len(intervals)} intervals', flush=True)
        service.shutdown()


if __name__ == '__main__':
    rospy.init_node('sdk_status_test')
    rostest.rosrun('spikive_control_sdk', 'status', StatusTest)
