#!/usr/bin/env python3
"""Capture one locally acquired, time-aligned handheld survey photo per request."""
import ctypes
import errno
import json
import math
import os
import shutil
import tempfile
import threading
import time
from collections import deque
from concurrent.futures import Future
from datetime import datetime
from pathlib import Path

from PIL import Image as PNG
import rospy
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Image
from std_msgs.msg import String
from spikive_control_sdk.srv import TakePhoto, TakePhotoResponse


PHOTO = "/gimbal_camera/photo/image_raw"
RAW = "/Odometry"
TOLERANCE_NS = 100_000_000


def stamp_fields(stamp):
    return dict(secs=stamp.secs, nsecs=stamp.nsecs)


def nearest(samples, stamp, topic):
    matches = []
    for sample in samples:
        pose = sample.pose.pose
        xyz = {key: getattr(pose.position, key) for key in "xyz"}
        quat = {key: getattr(pose.orientation, key) for key in "xyzw"}
        offset = sample.header.stamp.to_nsec() - stamp.to_nsec()
        if (sample.header.stamp.to_nsec() > 0 and abs(offset) <= TOLERANCE_NS
                and all(math.isfinite(v) for v in (*xyz.values(), *quat.values()))
                and any(quat.values())):
            matches.append((abs(offset), dict(topic=topic, stamp=stamp_fields(sample.header.stamp),
                           frame_id=sample.header.frame_id, child_frame_id=sample.child_frame_id,
                           position=xyz, orientation=quat, time_offset_sec=offset / 1e9)))
    return min(matches, key=lambda pair: pair[0])[1] if matches else None


def save(directory, project, frame, metadata):
    # The driver has already applied the mount rotation and decoded the YUYV pixels.
    if (frame.width, frame.height) != (1920, 1080):
        raise ValueError("expected 1920x1080 image, received %dx%d" % (frame.width, frame.height))
    formats = {"bgr8": ("RGB", "BGR", 3), "rgb8": ("RGB", "RGB", 3), "mono8": ("L", "L", 1)}
    if frame.encoding not in formats:
        raise ValueError("unsupported photo encoding: " + frame.encoding)
    mode, raw, channels = formats[frame.encoding]
    if frame.step < frame.width * channels or len(frame.data) != frame.height * frame.step:
        raise ValueError("invalid image stride or buffer size")
    image = PNG.frombytes(mode, (frame.width, frame.height), frame.data, "raw", raw, frame.step)
    stamp = frame.header.stamp
    stem = "%s-%s-%09d" % (project or "unknown", datetime.fromtimestamp(stamp.secs).strftime("%Y%m%d-%H%M%S"), stamp.nsecs)
    stage = Path(tempfile.mkdtemp(prefix=".photo-", dir=str(directory)))
    try:
        image.save(str(stage / "image.png"), compress_level=1)
        (stage / "metadata.json").write_text(json.dumps(metadata, ensure_ascii=False, indent=2, allow_nan=False), encoding="utf-8")
        # Linux RENAME_NOREPLACE protects an existing (even empty) directory atomically.
        rename = ctypes.CDLL(None, use_errno=True).renameat2
        suffix = 0
        while True:
            path = directory / (stem if suffix == 0 else "%s-%d" % (stem, suffix))
            if rename(-100, os.fsencode(stage), -100, os.fsencode(path), 1) == 0:
                return str(path)
            error = ctypes.get_errno()
            if error != errno.EEXIST:
                raise OSError(error, os.strerror(error), str(path))
            suffix += 1
    finally:
        if stage.exists():
            shutil.rmtree(stage)


class PhotoService:
    def __init__(self):
        self.drone = int(rospy.get_param("~drone_id"))
        self.visual = "/drone_%d_visual_slam/odom" % self.drone
        self.lock = threading.Condition()
        self.context = None
        self.requests = {}
        self.active = False
        self.samples = {RAW: deque(maxlen=256), self.visual: deque(maxlen=256)}
        self.subs = [rospy.Subscriber(topic, Odometry, self.on_odom, callback_args=topic, queue_size=16)
                     for topic in self.samples]
        self.subs.append(rospy.Subscriber("/drone_%d_waypoint_photo_context" % self.drone,
                         String, self.on_context, queue_size=1))
        self.service = rospy.Service("/nav/map/take_photo", TakePhoto, self.on_request)

    def on_context(self, msg):
        context = None
        try:
            data = json.loads(msg.data)
            directory, project = data["directory"], data["project"]
            if (isinstance(directory, str) and Path(directory).is_absolute()
                    and isinstance(project, str) and project not in (".", "..")
                    and not any(c in "/\\" or ord(c) < 32 for c in project)
                    and len(project.encode("utf-8")) <= 212):
                context = (Path(directory), project)
        except (TypeError, ValueError, KeyError):
            pass
        with self.lock:
            self.context = context

    def on_odom(self, msg, topic):
        with self.lock:
            self.samples[topic].append(msg)
            self.lock.notify_all()

    def on_request(self, req):
        received = rospy.Time.now()
        key = req.request_id
        if not key.strip() or len(key.encode("utf-8")) > 256:
            return TakePhotoResponse(False, "invalid request_id", "", rospy.Time())
        with self.lock:
            future = self.requests.get(key)
            if future is None:
                future = self.requests[key] = Future()
                if self.active:
                    future.set_result(TakePhotoResponse(False, "camera busy", "", rospy.Time()))
                else:
                    self.active = True
                    context = self.context
                    threading.Thread(target=self.capture, args=(key, received, context, future), daemon=True).start()
        return future.result()

    def capture(self, key, received, context, future):
        stamp = rospy.Time()
        try:
            if not context or not context[0].is_dir():
                raise ValueError("waypoint photo directory is unavailable")
            if received.to_nsec() <= 0:
                raise ValueError("invalid ROS request time")
            directory, project = context
            frames = []
            def on_image(frame):
                with self.lock:
                    if not frames and frame.header.stamp > received:
                        frames.append(frame)
                        self.lock.notify_all()
            sub = rospy.Subscriber(PHOTO, Image, on_image, queue_size=1, buff_size=8 * 1024 * 1024)
            try:
                with self.lock:
                    if not self.lock.wait_for(lambda: bool(frames), 3.0):
                        raise ValueError("no fresh timestamped image on " + PHOTO)
                    frame = frames[0]
            finally:
                sub.unregister()
            stamp = frame.header.stamp
            deadline = time.monotonic() + .15
            with self.lock:
                # Give odometry immediately after exposure an opportunity to beat the earlier sample.
                self.lock.wait_for(lambda: all(samples and samples[-1].header.stamp >= stamp
                    for samples in self.samples.values()), max(0, deadline - time.monotonic()))
                raw = nearest(self.samples[RAW], stamp, RAW)
                visual = nearest(self.samples[self.visual], stamp, self.visual)
            if raw is None:
                raise ValueError("no valid /Odometry within 100 ms of image")
            metadata = dict(project=project or "unknown", request_id=key, drone_id=self.drone,
                request_received=stamp_fields(received), image=dict(topic=PHOTO, width=frame.width,
                height=frame.height, encoding=frame.encoding, rotation="rotate_180",
                header=dict(seq=frame.header.seq, frame_id=frame.header.frame_id, stamp=stamp_fields(stamp))),
                raw_odometry=raw, visual_odometry=visual, visual_odometry_topic=self.visual)
            path = save(directory, project, frame, metadata)
            result = TakePhotoResponse(True, "saved", path, stamp)
        except Exception as exc:
            result = TakePhotoResponse(False, str(exc), "", stamp)
        with self.lock:
            self.active = False
            future.set_result(result)


if __name__ == "__main__":
    rospy.init_node("handheld_photo")
    service = PhotoService()
    rospy.spin()
