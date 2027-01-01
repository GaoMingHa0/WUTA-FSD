"""Exercise MPC with this checkout's vehicle_model and ins_simulator.

Source ROS and WUTA-FSD/ros2_ws/install/setup.bash, then run this script.
Uses DDS domain 218 and directly connects simulated actuation; no CAN device.
Ground truth supplies map pose, so this does not test the localization EKF.
"""
import importlib.util
import math
import os
from pathlib import Path
import subprocess
import tempfile
import time

os.environ['ROS_DOMAIN_ID'] = '218'
os.environ['ROS_LOCALHOST_ONLY'] = '1'

import rclpy
from ament_index_python.packages import get_package_prefix
from rclpy.executors import SingleThreadedExecutor
from autoware_msgs.msg import Command, Lane, Waypoint
from geometry_msgs.msg import PoseStamped, TwistStamped
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool
from wuta_msgs.msg import MissionState


def load_class(path, name):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return getattr(module, name)


def main():
    repo = next(p for p in Path(__file__).resolve().parents if (p / 'WUTA-SIM').is_dir())
    ws = repo / 'WUTA-FSD/ros2_ws'
    vehicle_class = load_class(
        repo / 'WUTA-SIM/vehicle_model/src/vehicle_model/vehicle_model/vehicle_model.py',
        'VehicleModel')
    ins_class = load_class(repo / 'WUTA-SIM/ins_simulator/ins_simulator/ins_simulator.py',
                          'INSSimulator')
    rclpy.init(args=['--ros-args', '-r', '/sim/can_control_command:=/control/command',
                     '-p', 'wheel_base:=1.614', '-p', 'max_steer_angle:=28.0',
                     '-p', 'max_accel:=5.0', '-p', 'start_y:=0.4',
                     '-p', 'position_noise_std:=0.0', '-p', 'yaw_noise_std_deg:=0.0',
                     '-p', 'velocity_noise_std:=0.0'])
    nodes = []
    process = None
    with tempfile.TemporaryFile(mode='w+') as log:
        try:
            vehicle, ins = vehicle_class(), ins_class()
            probe = rclpy.create_node('mpc_sim_probe')
            nodes = [vehicle, ins, probe]
            executor = SingleThreadedExecutor()
            for node in nodes:
                executor.add_node(node)
            pose = probe.create_publisher(PoseStamped, '/localization/pose', 10)
            lane_pub = probe.create_publisher(Lane, '/planning/final_waypoints', 10)
            mission = probe.create_publisher(MissionState, '/system/mission_state', 10)
            truth, commands, speeds = [], [], []

            def on_truth(msg):
                truth.append(msg)
                p = PoseStamped()
                p.header = msg.header
                p.pose = msg.pose.pose
                pose.publish(p)

            probe.create_subscription(Odometry, '/sim/ground_truth', on_truth, 20)
            probe.create_subscription(Command, '/control/command', commands.append, 20)
            probe.create_subscription(TwistStamped, '/chcnav/velocity', speeds.append, 20)
            process = subprocess.Popen([
                str(Path(get_package_prefix('controller')) / 'lib/controller/controller_node'),
                '--ros-args', '--params-file',
                str(ws / 'src/control/controller/config/controller.yaml')],
                stdout=log, stderr=log)
            started = time.monotonic()
            while time.monotonic() - started < 10:
                lane = Lane()
                lane.header.stamp = probe.get_clock().now().to_msg()
                lane.header.frame_id = 'map'
                for i in range(161):
                    wp = Waypoint()
                    wp.pose.pose.position.x = i * .5
                    wp.pose.pose.orientation.w = 1.0
                    wp.twist.twist.linear.x = 2.0
                    lane.waypoints.append(wp)
                lane_pub.publish(lane)
                state = MissionState()
                state.header.stamp = lane.header.stamp
                state.state = MissionState.EXPLORE
                state.mission_mode = MissionState.MISSION_TRACKDRIVE
                mission.publish(state)
                until = time.monotonic() + .04
                while time.monotonic() < until:
                    executor.spin_once(timeout_sec=.005)
            assert process.poll() is None, 'controller exited'
            assert len(commands) > 100 and len(speeds) > 50, 'missing command/INS streams'
            assert all(math.isfinite(c.angle + c.speed + c.throttle_brake) for c in commands)
            assert truth and truth[-1].pose.pose.position.x > 5, 'vehicle did not travel'
            y = truth[-1].pose.pose.position.y
            assert abs(y) < .2, f'no lateral convergence: y={y}'
            assert min(c.angle for c in commands) < -.1, 'no steering correction'
            print(f'Latest vehicle + INS: {len(commands)} commands, {len(speeds)} velocity '
                  f'messages, x={truth[-1].pose.pose.position.x:.3f}, lateral error=.400 -> {y:.3f} m')
        except Exception:
            log.seek(0)
            print(log.read())
            raise
        finally:
            if process is not None:
                process.terminate()
                process.wait(timeout=5)
            for node in nodes:
                node.destroy_node()
            rclpy.shutdown()


if __name__ == '__main__':
    main()
