"""Trackdrive finish regressions. Run on an isolated ROS_DOMAIN_ID."""
import math
import time

import pytest
from autoware_msgs.msg import Command, Lane, Waypoint
from geometry_msgs.msg import PoseStamped, TwistStamped
from std_msgs.msg import Bool, Float32, UInt32
from wuta_msgs.msg import MissionState

from test_cone_colors_ros import MissionInputs, pose, ros


COMMON = {'/system/mission_state': 'mission', '/system/lap_count': 'lap',
          '/localization/pose': 'pose', '/planning/final_waypoints': 'path', '/clock': 'clock',
          '/planning/global_path_ready': 'global_path_ready'}


@pytest.fixture
def laps(ros):
    return ros.publisher(UInt32, 'lap', latched=True)


def lane(points, stop=False):
    result = Lane()
    result.header.frame_id = 'map'
    for x, y in points:
        wp = Waypoint()
        wp.pose.pose.position.x, wp.pose.pose.position.y = float(x), float(y)
        wp.pose.pose.orientation.w = 1.
        wp.twist.twist.linear.x = math.sqrt(25. - x) if stop else 5.
        result.waypoints.append(wp)
    return result


def race(ros, missions, poses, x, y=0.):
    p = pose(ros)
    p.pose.position.x, p.pose.position.y = x, y
    m = MissionState(state=MissionState.RACE, mission_mode=MissionState.MISSION_TRACKDRIVE,
                     trackdrive_finish_laps=4)
    m.header.stamp = p.header.stamp
    missions.publish(m)
    poses.publish(p)


@pytest.mark.parametrize('curved', [False, True])
def test_fixed_stop_from_projection(ros, laps, curved):
    ros.start('path_generator', 'path_generator_node', {
        'acceleration.use_cone_direction': False,
        'trackdrive.speed.race.lap3_max_velocity': 10.,
        'trackdrive.speed.race.min_velocity': 3.,
        'trackdrive.speed.race.lateral_accel_limit': 2.,
        'trackdrive.speed.launch.distance': 0., 'trackdrive.path.resample_spacing': .5,
    }, {**COMMON, '/planning/centerline': 'line', '/planning/global_centerline_ready': 'global',
        '/planning/path_confidence': 'confidence', '/system/localization_ready': 'ready',
        '/system/localization_confidence': 'loc', '/planning/driven_trajectory_viz': 'viz'})
    missions, poses = ros.publisher(MissionState, 'mission'), ros.publisher(PoseStamped, 'pose')
    lines, ready = ros.publisher(Lane, 'line'), ros.publisher(Bool, 'ready')
    frozen = ros.publisher(Bool, 'global', latched=True)
    confidence = ros.publisher(Float32, 'confidence', latched=True)
    loc = ros.publisher(Float32, 'loc')
    paths = ros.received(Lane, 'path')
    ros.wait(lambda: all(p.get_subscription_count() for p in
                         (missions, poses, lines, ready, frozen, confidence, loc, laps)))
    # Put the array seam just ahead of the crossing on the circle.
    if curved:
        line = lane((10*math.sin(t), 10-10*math.cos(t))
                    for t in (i*math.pi/64 for i in range(4, 132)))
        x, y = 0., 0.
    else:
        # 保持冲线直道不变，回程用半径 10 m 的半圆连接，整环也必须可执行。
        angles = [i * math.pi / 32 for i in range(1, 32)]
        line = lane([(i, 0) for i in range(-10, 51)] +
                    [(50+10*math.sin(t), 10-10*math.cos(t)) for t in angles] +
                    [(i, 20) for i in range(50, -11, -1)] +
                    [(-10-10*math.sin(t), 10+10*math.cos(t)) for t in angles])
        x, y = 2.35, .4

    def send():
        ready.publish(Bool(data=True))
        frozen.publish(Bool(data=True))
        confidence.publish(Float32(data=1.))
        loc.publish(Float32(data=1.))
        race(ros, missions, poses, x, y)
        line.header.stamp = ros.stamp()
        lines.publish(line)

    laps.publish(UInt32(data=3))
    ros.wait(lambda: paths and paths[-1].waypoints and
             all(w.twist.twist.linear.x > 0 for w in paths[-1].waypoints), send)
    laps.publish(UInt32(data=4))
    ros.wait(lambda: paths[-1].waypoints and paths[-1].waypoints[-1].twist.twist.linear.x == 0., send)
    stop = paths[-1]
    assert stop.header.frame_id == 'map'
    points = [w.pose.pose.position for w in stop.waypoints]
    speeds = [w.twist.twist.linear.x for w in stop.waypoints]
    length = sum(math.hypot(a.x-b.x, a.y-b.y) for a, b in zip(points, points[1:]))
    assert length == pytest.approx(25., abs=.08)
    assert all(v > 0. for v in speeds[:-1])
    if curved:
        assert (points[-1].x, points[-1].y) == pytest.approx(
            (10*math.sin(2.5), 10-10*math.cos(2.5)), abs=.1)
        assert max(speeds[3:10]) <= math.sqrt(2.*10) + .15
    else:
        assert (points[0].x, points[0].y, points[-1].x) == pytest.approx((x, 0., x+25.), abs=.01)
        assert speeds[0] == pytest.approx(10.)
        for p, v in zip(points, speeds):
            assert v*v == pytest.approx(100.*(1.-(p.x-x)/25.), abs=.05)

    x += 5.
    paths.clear()
    ros.wait(lambda: len(paths) >= 3, send)
    assert paths[-1].header.stamp != stop.header.stamp
    assert [(w.pose.pose.position, w.twist.twist.linear.x) for w in paths[-1].waypoints] == list(zip(points, speeds))


def start_controller(ros):
    ros.start('controller', 'controller_node', {'brake_bench_mode': False}, {
        **COMMON, '/chcnav/velocity': 'velocity', '/system/emergency': 'emergency',
        '/system/mission_complete': 'complete', '/control/command': 'command',
        '/control/target_viz': 'viz', '/control/brake_bench/target': 'bench',
        '/control/brake_bench/initialize': 'init', '/can/brake_bench/initialized': 'initialized'})


@pytest.mark.parametrize('x', [25., 10., 26.2])
def test_controller_stop_and_hold(ros, laps, x):
    start_controller(ros)
    missions, poses = ros.publisher(MissionState, 'mission'), ros.publisher(PoseStamped, 'pose')
    velocities, paths = ros.publisher(TwistStamped, 'velocity'), ros.publisher(Lane, 'path')
    commands = ros.received(Command, 'command')
    complete, emergency = ros.received(Bool, 'complete'), ros.received(Bool, 'emergency')
    ros.wait(lambda: commands and all(p.get_subscription_count() for p in
                                      (missions, poses, velocities, paths, laps)))
    stop = lane(((i, 0) for i in range(26)), stop=True)
    rolling = lane((i, 0) for i in range(51))

    def send(path=stop, speed=0., position=x):
        race(ros, missions, poses, position)
        velocity = TwistStamped()
        velocity.header.frame_id, velocity.header.stamp = 'base_link', ros.stamp()
        velocity.twist.linear.x = speed
        velocities.publish(velocity)
        path.header.stamp = ros.stamp()
        paths.publish(path)

    def hold(seconds, **kwargs):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            send(**kwargs)
            ros.spin(.04)
        assert not any(m.data for m in emergency)

    if x == 10.:
        laps.publish(UInt32(data=3))
        hold(.65)
        assert not any(m.data for m in complete)
        assert any(c.throttle_brake > 0 for c in commands)
    laps.publish(UInt32(data=4))
    if x > 26.:
        ros.wait(lambda: any(m.data for m in emergency), send)
        assert not any(m.data for m in complete)
        return
    if x == 25.:
        hold(.65, path=rolling, position=10.)
        assert any(c.throttle_brake > 0 for c in commands)
    hold(.15, speed=.5)
    assert not any(m.data for m in complete)
    if x == 10.:
        hold(.3)
        hold(.12, speed=.5)  # Movement must restart the continuous-stop interval.
        start = time.monotonic()
        hold(.1)
        commands.clear()
        hold(.15, path=rolling)
        hold(.12)
        assert not any(m.data for m in complete)
        assert commands and all(c.throttle_brake <= 0 for c in commands)
    ros.wait(lambda: any(m.data for m in complete), send, timeout=.4)
    if x == 10.:
        assert time.monotonic() - start >= .5
    commands.clear()
    hold(.2, path=rolling)
    assert commands and all(c.throttle_brake <= 0 and c.speed == 0 for c in commands)


def test_one_lap_local_finish(ros, laps):
    inputs = MissionInputs(ros, {'trackdrive_finish_laps': 1})
    start_controller(ros)
    ros.start('path_generator', 'path_generator_node', {
        'acceleration.use_cone_direction': False, 'trackdrive.anchor.brake': 3.25,
    }, {**COMMON, '/planning/centerline': 'line', '/system/localization_ready': 'localization_ready',
        '/planning/global_centerline_ready': 'global_ready', '/planning/path_confidence': 'confidence',
        '/system/localization_confidence': 'loc', '/planning/driven_trajectory_viz': 'trajectory'})
    poses = ros.publisher(PoseStamped, 'pose')
    velocities = ros.publisher(TwistStamped, 'velocity')
    lines = ros.publisher(Lane, 'line')
    paths = ros.received(Lane, 'path')
    complete = ros.received(Bool, 'complete')
    ros.wait(lambda: laps.get_subscription_count() == 3 and poses.get_subscription_count() == 2
             and lines.get_subscription_count() and velocities.get_subscription_count())
    line = lane((i, 0) for i in range(-2, 13))
    x, speed = 0., 3.

    def send():
        inputs.send()
        p = pose(ros)
        p.pose.position.x = x
        poses.publish(p)
        v = TwistStamped()
        v.header.stamp = line.header.stamp = ros.stamp()
        v.twist.linear.x = speed
        velocities.publish(v)
        lines.publish(line)

    ros.wait(lambda: inputs.states[-1].state == MissionState.EXPLORE, inputs.begin)
    ros.wait(lambda: paths and paths[-1].waypoints, send)
    laps.publish(UInt32(data=1))
    ros.wait(lambda: not paths[-1].waypoints, send)
    assert inputs.states[-1].state == MissionState.EXPLORE
    line = lane((i, 0) for i in range(-2, 31))
    ros.wait(lambda: paths[-1].waypoints and paths[-1].waypoints[-1].twist.twist.linear.x == 0., send)
    points = paths[-1].waypoints
    assert any(abs(w.pose.pose.position.x - 3.25) < 1e-6 for w in points)
    assert points[-1].pose.pose.position.x == pytest.approx(25.)
    assert not complete and inputs.states[-1].state == MissionState.EXPLORE
    x, speed = 25., 0.
    ros.wait(lambda: inputs.states[-1].state == MissionState.FINISH and any(m.data for m in complete), send)
