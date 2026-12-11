#!/usr/bin/env python3
"""Optional integration: real SDK + supplied px4ctrl, fake odometry/MAVROS, private master.

Source a workspace containing the new drone_control backend before running.
Never starts a MAVROS node or connects to a flight controller.
"""
import math
import os
from pathlib import Path
import signal
import socket
import subprocess
import tempfile
import time


def main():
    with socket.socket() as probe:
        probe.bind(('127.0.0.1', 11341))
    with tempfile.TemporaryDirectory(prefix='sdk-px4-yaw-') as directory:
        os.environ.update(ROS_MASTER_URI='http://127.0.0.1:11341', ROS_HOSTNAME='127.0.0.1',
                          ROS_IP='127.0.0.1', ROS_HOME=directory + '/ros', ROS_LOG_DIR=directory + '/log')
        import actionlib
        import rosgraph
        import rospy
        from mavros_msgs.msg import State, ExtendedState, RCIn, PositionTarget
        from nav_msgs.msg import Odometry
        from quadrotor_msgs.msg import PositionCommand
        from quadrotor_msgs.msg import GoalSet
        from traj_utils.msg import YawOverride
        from spikive_control_sdk.msg import gotoAction, gotoGoal

        processes, overrides, outputs, goals = [], [], [], []
        position, heading = [0., 0., 1.5], 0.
        log_path = Path(directory) / 'process.log'
        with log_path.open('w') as log:
            try:
                processes.append(subprocess.Popen(['roscore', '-p', '11341'], stdout=log, stderr=log))
                for _ in range(100):
                    try:
                        rosgraph.Master('/sdk_yaw_driver').getPid()
                        break
                    except Exception:
                        time.sleep(.1)
                else:
                    raise AssertionError('isolated master failed to start')
                rospy.init_node('sdk_yaw_driver', disable_signals=True)
                pubs = {key: rospy.Publisher(topic, typ, queue_size=10) for key, topic, typ in [
                    ('state', '/mavros/state', State), ('ext', '/mavros/extended_state', ExtendedState),
                    ('rc', '/mavros/rc/in', RCIn), ('odom', '/mavros/local_position/odom', Odometry),
                    ('traj', '/position_cmd', PositionCommand)]}
                subscriptions = [
                    rospy.Subscriber('/drone_93_control/yaw_override', YawOverride, overrides.append),
                    rospy.Subscriber('/goal_with_id', GoalSet, goals.append),
                    rospy.Subscriber('/mavros/setpoint_raw/local', PositionTarget, outputs.append)]
                processes.append(subprocess.Popen(['rosrun', 'drone_control', 'px4ctrl',
                    '__name:=yaw_backend', '_drone_id:=93'], stdout=log, stderr=log))
                processes.append(subprocess.Popen(['rosrun', 'spikive_control_sdk', 'spikive_flight_node',
                    '__name:=sdk_yaw_bridge', '_drone_id:=93', '_topics/drone_state:=/drone_state',
                    '_topics/navigation_odometry:=/mavros/local_position/odom', '_topics/trajectory:=/position_cmd'],
                    stdout=log, stderr=log))

                def tick():
                    stamp = rospy.Time.now()
                    state = State(connected=True, armed=True, mode='OFFBOARD'); state.header.stamp = stamp
                    ext = ExtendedState(landed_state=ExtendedState.LANDED_STATE_IN_AIR); ext.header.stamp = stamp
                    odom = Odometry(); odom.header.stamp = stamp; odom.header.frame_id = 'world'
                    odom.pose.pose.position.x, odom.pose.pose.position.y, odom.pose.pose.position.z = position
                    odom.pose.pose.orientation.z = math.sin(heading / 2)
                    odom.pose.pose.orientation.w = math.cos(heading / 2)
                    traj = PositionCommand(); traj.header.stamp = stamp; traj.header.frame_id = 'world'
                    traj.trajectory_flag = PositionCommand.TRAJECTORY_STATUS_READY
                    traj.yaw = -.6
                    traj.position.x, traj.position.y, traj.position.z = position
                    pubs['state'].publish(state); pubs['ext'].publish(ext); pubs['odom'].publish(odom)
                    rc = RCIn(channels=[1500] * 8); rc.header.stamp = stamp
                    pubs['rc'].publish(rc)
                    pubs['traj'].publish(traj)

                def wait_for(predicate, seconds=6):
                    end = time.monotonic() + seconds
                    while time.monotonic() < end:
                        tick()
                        if predicate(): return
                        time.sleep(.02)
                    raise AssertionError('timed out; overrides=' + str(overrides))

                def cruise(seconds):
                    end = time.monotonic() + seconds
                    while time.monotonic() < end:
                        tick(); time.sleep(.02)

                client = actionlib.SimpleActionClient('/nav/flight/goto', gotoAction)
                assert client.wait_for_server(rospy.Duration(10))
                wait_for(lambda: outputs and pubs['traj'].get_num_connections() > 0)
                cruise(.3)
                client.send_goal(gotoGoal(position=[4, 0, 1.5], yaw=1.2, yaw_enable=True, timeout=8))
                wait_for(lambda: overrides)
                assert overrides[-1].enabled and abs(overrides[-1].yaw - 1.2) < 1e-5
                wait_for(lambda: goals and outputs[-1].yaw_rate > 0)
                assert position[0] == 0 and client.get_result() is None
                assert outputs[-1].yaw_rate > 0
                print('PASS: real px4ctrl applies override while aircraft remains before target', flush=True)
                cruise(.3)  # Allow a post-dispatch DroneState sample before simulated arrival.
                position[0] = 4.
                wait_for(lambda: client.get_result() is not None)
                assert client.get_result().success and client.get_result().error_code == 0
                assert heading == 0 and len(overrides) == 1
                print('PASS: position arrival succeeds independently of physical heading completion', flush=True)

                client.send_goal(gotoGoal(position=[5, 0, 1.5], yaw_enable=False, timeout=8))
                wait_for(lambda: len(overrides) == 2 and len(goals) >= 2 and outputs[-1].yaw_rate < 0)
                assert not overrides[-1].enabled
                assert client.get_result() is None
                cruise(.3)
                position[0] = 5.
                wait_for(lambda: client.get_result() is not None)
                assert client.get_result().success
                print('PASS: yaw_enable=false restores fresh planner yaw in real px4ctrl', flush=True)

                client.send_goal(gotoGoal(position=[6, 0, 1.5], yaw=1.2, yaw_enable=True, timeout=8))
                wait_for(lambda: len(overrides) == 3 and len(goals) >= 3 and outputs[-1].yaw_rate > 0)
                client.cancel_goal()
                wait_for(lambda: client.get_result() is not None)
                assert not client.get_result().success and client.get_result().error_code == 3
                cruise(.3)
                assert len(overrides) == 3 and outputs[-1].yaw_rate > 0
                print('PASS: cancellation ends SDK tracking with persistent backend override', flush=True)
                for subscription in subscriptions: subscription.unregister()
            except Exception:
                log.flush()
                print(log_path.read_text())
                raise
            finally:
                for process in reversed(processes):
                    if process.poll() is None:
                        process.send_signal(signal.SIGINT)
                        try: process.wait(timeout=5)
                        except subprocess.TimeoutExpired: process.kill(); process.wait()


if __name__ == '__main__':
    main()
