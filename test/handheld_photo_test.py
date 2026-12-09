#!/usr/bin/env python3
import json
import tempfile
import time
import unittest
from concurrent.futures import ThreadPoolExecutor
from datetime import datetime
from pathlib import Path

from PIL import Image as PNG
import rospy
import rostest
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Image
from std_msgs.msg import String
from spikive_control_sdk.srv import TakePhoto


class PhotoTest(unittest.TestCase):
    def test_capture(self):
        rospy.wait_for_service("/nav/map/take_photo", 5)
        context = rospy.Publisher("/drone_2_waypoint_photo_context", String, queue_size=1, latch=True)
        photo = rospy.Publisher("/gimbal_camera/photo/image_raw", Image, queue_size=2)
        raw = rospy.Publisher("/Odometry", Odometry, queue_size=10)
        visual = rospy.Publisher("/drone_2_visual_slam/odom", Odometry, queue_size=10)
        call = lambda request: rospy.ServiceProxy("/nav/map/take_photo", TakePhoto)(request)
        pixels = bytes((3, 17, 249)) * (1920 * 1080)
        with tempfile.TemporaryDirectory() as directory, ThreadPoolExecutor(3) as pool:
            context.publish(json.dumps(dict(directory=directory, project="survey")))
            timeout = time.monotonic() + 5
            while not all(p.get_num_connections() for p in (context, raw, visual)):
                self.assertLess(time.monotonic(), timeout)
                time.sleep(.02)
            time.sleep(.1)
            for index, with_raw in enumerate((True, False, True)):
                if index == 2:
                    context.publish(json.dumps(dict(directory=directory, project="")))
                    time.sleep(.1)
                request = "capture-%d" % index
                start = pool.submit(call, request)
                timeout = time.monotonic() + 3
                while not photo.get_num_connections():
                    self.assertLess(time.monotonic(), timeout)
                    time.sleep(.01)
                duplicate = pool.submit(call, request)
                image = Image(width=1920, height=1080, step=5760, encoding="bgr8", data=pixels)
                image.header.frame_id = "camera"
                image.header.stamp = rospy.Time.now() - rospy.Duration(2)
                photo.publish(image)
                time.sleep(.06)
                stamp = rospy.Time.now()
                image.header.stamp = stamp
                if index == 0:
                    collision = Path(directory) / ("survey-%s-%09d" % (
                        datetime.fromtimestamp(stamp.secs).strftime("%Y%m%d-%H%M%S"), stamp.nsecs))
                    collision.mkdir()
                if with_raw:
                    for offset in (-.06, .02):
                        odom = Odometry()
                        odom.header.stamp = stamp + rospy.Duration.from_sec(offset)
                        odom.header.frame_id = "world"
                        odom.child_frame_id = "body"
                        odom.pose.pose.orientation.w = 1
                        odom.pose.pose.position.x = offset
                        raw.publish(odom)
                        if index == 0:
                            visual.publish(odom)
                photo.publish(image)
                result = start.result(5)
                repeated = duplicate.result(5)
                self.assertEqual(result, repeated)
                self.assertEqual(result, call(request))
                if not with_raw:
                    self.assertFalse(result.success)
                    self.assertIn("/Odometry", result.message)
                    continue
                self.assertTrue(result.success, result.message)
                self.assertEqual(result.stamp, stamp)
                path = Path(result.path)
                self.assertEqual(path.parent, Path(directory))
                self.assertTrue(path.name.startswith(("survey" if index == 0 else "unknown") + "-"))
                if index == 0:
                    self.assertEqual(path.name, collision.name + "-1")
                    self.assertEqual(list(collision.iterdir()), [])
                self.assertEqual(sorted(p.name for p in path.iterdir()), ["image.png", "metadata.json"])
                meta = json.loads((path / "metadata.json").read_text())
                self.assertAlmostEqual(meta["raw_odometry"]["time_offset_sec"], .02, places=5)
                self.assertAlmostEqual(meta["raw_odometry"]["position"]["x"], .02)
                self.assertEqual(meta["visual_odometry"] is None, index == 2)
                with PNG.open(path / "image.png") as saved:
                    self.assertEqual(saved.size, (1920, 1080))
                    self.assertEqual(saved.getpixel((40, 40)), (249, 17, 3))
            self.assertEqual(len(list(Path(directory).iterdir())), 3)
            context.publish(json.dumps(dict(directory="/proc", project="survey")))
            time.sleep(.1)
            write_failure = pool.submit(call, "failed-write")
            deadline = time.monotonic() + 3
            while not write_failure.done():
                self.assertLess(time.monotonic(), deadline)
                image.header.stamp = rospy.Time.now()
                odom.header.stamp = image.header.stamp
                raw.publish(odom)
                photo.publish(image)
                time.sleep(.1)
            result = write_failure.result(5)
            self.assertFalse(result.success)
            self.assertIn("/proc", result.message)
            self.assertEqual(result.path, "")


if __name__ == "__main__":
    rospy.init_node("handheld_photo_test")
    rostest.rosrun("spikive_control_sdk", "handheld_photo_test", PhotoTest)
