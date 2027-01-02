"""手动 ROS 故障注入：参数为控制节点可执行文件和控制器 YAML。"""
import os
import subprocess
import sys
import tempfile
import time

os.environ['ROS_DOMAIN_ID'] = '216'
os.environ['ROS_LOCALHOST_ONLY'] = '1'
import rclpy
from rclpy.qos import QoSProfile, DurabilityPolicy
from geometry_msgs.msg import PoseStamped, TwistStamped
from autoware_msgs.msg import Lane, Waypoint, Command
from wuta_msgs.msg import MissionState
from std_msgs.msg import Bool

rclpy.init()
node = rclpy.create_node('mpc_fallback_test')
pose, vel, lane, mission = PoseStamped(), TwistStamped(), Lane(), MissionState()
pose.header.frame_id = lane.header.frame_id = 'map'
pose.pose.orientation.w = 1.0
vel.header.frame_id = 'base_link'
vel.twist.linear.x = 1.0
mission.state = MissionState.EXPLORE
mission.mission_mode = MissionState.MISSION_TRACKDRIVE
for i in range(30):
    wp = Waypoint()
    wp.pose.pose.position.x = i * 0.5
    wp.pose.pose.orientation.w = 1.0
    wp.twist.twist.linear.x = 1.0
    lane.waypoints.append(wp)
streams = [(node.create_publisher(type(msg), topic, 10), msg) for msg, topic in (
    (pose, '/localization/pose'), (vel, '/chcnav/velocity'),
    (lane, '/planning/final_waypoints'), (mission, '/system/mission_state'))]
commands, emergencies = [], []
node.create_subscription(Command, '/control/command', lambda c: commands.append((time.monotonic(), c)), 20)
node.create_subscription(Bool, '/system/emergency',
                         lambda m: emergencies.append(time.monotonic()) if m.data else None,
                         QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))


def stream(duration):
    start = time.monotonic()
    while time.monotonic() - start < duration:
        stamp = node.get_clock().now().to_msg()
        for pub, msg in streams:
            msg.header.stamp = stamp
            pub.publish(msg)
        until = time.monotonic() + 0.01
        while time.monotonic() < until:
            rclpy.spin_once(node, timeout_sec=0.002)
    return start


# 匀速直线的零输入是最优解；改变目标速度后仅一次 ADMM 迭代不足以收敛。
log = tempfile.TemporaryFile(mode='w+')
proc = subprocess.Popen([sys.argv[1], '--ros-args', '--params-file', sys.argv[2],
                         '-p', 'mpc.solver.max_iterations:=1'], stdout=log, stderr=log)
try:
    stream(1.0)
    assert not emergencies and len(commands) > 10 and commands[-1][1].speed > 0.9
    commands.clear()
    for wp in lane.waypoints:
        wp.twist.twist.linear.x = 2.0
    start = stream(0.45)
    assert len(emergencies) == 1 and 0.18 <= emergencies[0] - start < 0.30, emergencies
    assert all(c.throttle_brake <= 0 for _, c in commands)
    brake = [(t - start, c) for t, c in commands if c.throttle_brake < 0]
    assert brake and 0.05 <= brake[0][0] < 0.14 and brake[-1][1].speed < 1.0
    last = commands[-1][1]
    assert last.angle == last.speed == last.throttle_brake == 0
    commands.clear()
    for wp in lane.waypoints:
        wp.twist.twist.linear.x = 1.0
    stream(0.15)
    assert not commands and len(emergencies) == 1
    print(f'首次负开度 {brake[0][0]:.3f}s，急停 {emergencies[0] - start:.3f}s，已锁存')
finally:
    proc.terminate()
    proc.wait(timeout=5)
    log.seek(0)
    print(log.read()[-1800:])
    log.close()
    node.destroy_node()
    rclpy.shutdown()
