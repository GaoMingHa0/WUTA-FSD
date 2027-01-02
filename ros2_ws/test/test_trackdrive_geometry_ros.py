"""高速循迹真实弯道几何回归，在独立 ROS_DOMAIN_ID 下运行。"""
import math

import pytest
from autoware_msgs.msg import Lane
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import Bool, Float32, UInt32
from wuta_msgs.msg import Cone, ConeMap, MissionState

from test_cone_colors_ros import MissionInputs, cone, pose, ros
from test_trackdrive_finish_ros import COMMON, lane


# 20261217_171347 第 143 帧冻结中心线，按原切片跨接缝截取第一处急弯。
TRACK5 = [(1.12005, .91825), (2.46985, .1542), (3.8498, -.76405), (4.9042, -1.11105),
          (6.2804, -1.8536), (8.9756, -1.3157), (10.1562, -.39845), (11.3296, 1.9288),
          (11.1623, 3.4053), (10.16975, 5.8168), (9.3528, 7.02165), (7.3853, 9.3988)]


# 20270102_142744 第 190 帧，保留原始接缝和急弯内侧重复配对形成的短段。
TRACK9 = [
    (17.33265, -5.07895), (17.18595, -8.74205), (17.7301, -12.23735), (18.5926, -15.72605),
    (20.1425, -18.9032), (21.92175, -22.03035), (23.6726, -24.8992), (24.1472, -27.77935),
    (23.80395, -30.7886), (23.33405, -34.13435), (22.7247, -37.3644), (22.1999, -40.9006),
    (21.57385, -44.52665), (20.97955, -47.68745), (20.5994, -49.5468), (20.3439, -50.68765),
    (19.6985, -54.20405), (19.08375, -57.69665), (18.46805, -60.84645), (17.5639, -64.1978),
    (16.59905, -67.419), (15.4786, -70.1356), (13.9622, -73.11105), (12.20005, -75.9725),
    (10.29155, -78.01835), (7.5437, -79.2591), (4.13865, -79.75415), (1.10775, -79.56735),
    (-1.7419, -78.37735), (-3.636, -76.04895), (-5.5629, -73.12035), (-7.2068, -70.4427),
    (-8.1874, -67.5196), (-8.8276, -64.02055), (-9.49015, -60.49305), (-9.6541, -57.1428),
    (-9.29755, -54.0339), (-8.1461, -51.07725), (-6.06425, -47.93665), (-3.35595, -45.3119),
    (.20475, -43.4877), (3.0601, -41.459), (5.53205, -39.47575), (7.30185, -36.7862),
    (7.9926, -33.26055), (7.5906, -30.0269), (6.4035, -27.3783), (4.39825, -24.95665),
    (1.5907, -23.4128), (-1.89555, -22.73675), (-3.39365, -22.58415), (-5.34055, -22.77655),
    (-8.19485, -21.431), (-10.1275, -19.26245), (-12.51705, -17.37825), (-15.2549, -16.8407),
    (-18.3987, -16.9371), (-21.43575, -18.0582), (-23.6735, -19.4725), (-25.5267, -21.3954),
    (-27.7362, -23.0255), (-30.56115, -23.8974), (-34.0603, -23.8102), (-35.50415, -24.46625),
    (-38.28785, -26.37825), (-40.9809, -28.8398), (-42.91295, -31.88085), (-44.8669, -33.9057),
    (-47.5451, -35.2086), (-50.60955, -35.7311), (-53.5301, -34.91885), (-56.2268, -33.4308),
    (-57.01955, -32.62275), (-56.96075, -30.21925), (-56.2546, -29.1514), (-54.2205, -26.14255),
    (-52.13795, -22.89475), (-49.9579, -19.7404), (-48.20805, -16.97985), (-46.2948, -13.977),
    (-44.3601, -11.05685), (-42.43495, -8.904), (-39.91695, -7.6516), (-36.99055, -7.6555),
    (-33.75125, -9.10335), (-30.1686, -10.23485), (-27.2499, -10.29415), (-23.896, -9.10095),
    (-21.07545, -7.29715), (-18.1158, -5.62305), (-15.0351, -3.9941), (-12.0998, -2.5435),
    (-8.93755, -1.30665), (-5.5838, -.3746), (-2.6438, .633), (.7226, .33315),
    (4.2684, -.36075), (8.0328, -.6817), (11.61585, -1.0712), (14.39295, -1.7406),
    (16.7517, -3.6537),
]


def planner(ros, spacing, boundary=False, state=MissionState.EXPLORE):
    remaps = {**COMMON, '/planning/centerline': 'line', '/planning/global_centerline_ready': 'global',
              '/planning/path_confidence': 'confidence', '/system/localization_ready': 'ready',
              '/system/localization_confidence': 'loc', '/planning/driven_trajectory_viz': 'viz',
              '/mapping/cone_map': 'map'}
    ros.start('path_generator', 'path_generator_node', {
        'acceleration.use_cone_direction': False,
        'trackdrive.path.resample_spacing': spacing, 'trackdrive.speed.launch.distance': 0.,
    }, remaps)
    if boundary:
        ros.start('boundary_detector', 'boundary_detector_node', remaps=remaps)
    missions, poses = ros.publisher(MissionState, 'mission'), ros.publisher(PoseStamped, 'pose')
    ready, loc = ros.publisher(Bool, 'ready'), ros.publisher(Float32, 'loc')
    inputs = ros.publisher(ConeMap, 'map') if boundary else ros.publisher(Lane, 'line')
    paths = ros.received(Lane, 'path')
    ros.wait(lambda: all(p.get_subscription_count() for p in (inputs, missions, poses, ready, loc)))

    def publish(msg, x, y, yaw):
        p = pose(ros)
        p.pose.position.x, p.pose.position.y = x, y
        p.pose.orientation.z, p.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        m = MissionState(state=state, mission_mode=MissionState.MISSION_TRACKDRIVE)
        m.header.stamp = p.header.stamp
        missions.publish(m)
        poses.publish(p)
        ready.publish(Bool(data=True))
        loc.publish(Float32(data=1.))
        msg.header = p.header
        inputs.publish(msg)

    return paths, publish


def verify_geometry(msg, spacing):
    points = [complex(w.pose.pose.position.x, w.pose.pose.position.y) for w in msg.waypoints]
    assert len(points) >= 3
    assert max(abs(a-b) for a, b in zip(points, points[1:])) <= spacing + 1e-6
    t = math.tan(math.radians(28))
    limit = t / math.hypot(1.614, .807*t)
    peak = 0.
    for i, (a, b, c) in enumerate(zip(points, points[1:], points[2:]), 1):
        k = 2 * ((b-a).conjugate() * (c-b)).imag / (abs(b-a)*abs(c-b)*abs(c-a))
        assert abs(k) <= limit
        assert msg.waypoints[i].twist.twist.angular.z == pytest.approx(k)
        peak = max(peak, abs(k))
    return points, peak


@pytest.mark.parametrize('spacing', [.5, 1.])
def test_track5_sampling(ros, spacing):
    paths, publish = planner(ros, spacing)
    ros.wait(lambda: paths, lambda: publish(lane(TRACK5), 1.68, .57, -.44))
    points, peak = verify_geometry(paths[-1], spacing)
    assert .23 < peak < .3184
    assert points[0] == complex(*TRACK5[0]) and points[-1] == complex(*TRACK5[-1])


def test_track9_repair(ros):
    paths, publish = planner(ros, 1., boundary=True)
    lines = ros.received(Lane, 'line')
    # 20270102_133149 第 136 帧附近的实际位置和局部蓝黄桶。
    blue = [(-41.5729, -32.86), (-44.1355, -35.4136), (-47.3634, -36.8983),
            (-50.7974, -37.3728), (-54.376, -36.3673), (-57.4646, -34.5295),
            (-59.0501, -32.9134), (-59.0632, -30.3992), (-57.6509, -28.2635),
            (-55.4943, -25.1206), (-53.4987, -22.0275)]
    yellow = [(-42.2896, -27.8116), (-44.253, -30.9017), (-45.5983, -32.3978),
              (-47.7268, -33.5189), (-50.4217, -34.0894), (-52.6842, -33.4704),
              (-54.989, -32.3321), (-54.8583, -30.0393), (-52.9467, -27.1645),
              (-50.7772, -23.762), (-48.5966, -20.6182)]
    cones = ConeMap(blue_cones=[cone(x, y, Cone.COLOR_BLUE) for x, y in blue],
                    yellow_cones=[cone(x, y, Cone.COLOR_YELLOW) for x, y in yellow])
    ros.wait(lambda: paths and lines, lambda: publish(cones, -54.2721, -34.429437, 2.748944))
    mids = [complex(w.pose.pose.position.x, w.pose.pose.position.y) for w in lines[-1].waypoints]
    assert mids[:2] == pytest.approx([complex(-56.2268, -33.4308), complex(-56.9542, -31.47635)])
    points, _ = verify_geometry(paths[-1], 1.)
    assert points[-1] == mids[-1]


def test_only_feasible_prefix_is_published(ros):
    paths, publish = planner(ros, .5)
    line = lane([(0, 0), (8, 0), (2, 0), (2, 3)])
    ros.wait(lambda: paths, lambda: publish(line, 0., 0., 0.))
    points, _ = verify_geometry(paths[-1], .5)
    assert 3. < points[-1].real < 8.
    assert all(a.real < b.real for a, b in zip(points, points[1:]))
    assert all(0 < w.twist.twist.linear.x <= 3. for w in paths[-1].waypoints)


def test_unrepairable_turn(ros):
    paths, publish = planner(ros, .5)
    line = lane([(0, 0), (.4, 0), (-4, 0), (-6, 2)])
    ros.wait(lambda: paths, lambda: publish(line, 0., 0., 0.))
    assert not paths[-1].waypoints


@pytest.mark.parametrize('spacing', [.5, 1.])
def test_track9_frozen_ring(ros, spacing):
    paths, publish = planner(ros, spacing, state=MissionState.RACE)
    status = ros.received(Bool, 'global_path_ready')
    ring = lane(TRACK9)
    ros.wait(lambda: paths and status and status[-1].data,
             lambda: publish(ring, *TRACK9[63], -2.54))
    first = paths[-1]
    points, peak = verify_geometry(first, spacing)
    assert .28 < peak < .3184
    assert 120 <= sum(abs(b-a) for a, b in zip(points, points[1:])) <= 120 + spacing
    # 原故障点距前缀终点仅 1.36 m，新的参考须完整越过弯道。
    index = min(range(len(points)), key=lambda j: abs(points[j]-complex(-55.115, -33.708)))
    assert sum(abs(b-a) for a, b in zip(points[index:], points[index+1:])) > 90
    # 逐步推进，在重切前后逐点核对重叠段，包括原切片末点和接缝。
    for j in range(int(8/spacing), int(113/spacing), int(8/spacing)):
        yaw = math.atan2((points[j+1]-points[j]).imag, (points[j+1]-points[j]).real)
        publish(ring, points[j].real, points[j].imag, yaw)
        ros.spin(.04)
    ros.wait(lambda: paths[-1].waypoints[0].pose.pose.position != first.waypoints[0].pose.pose.position)
    second = paths[-1]
    updated, _ = verify_geometry(second, spacing)
    start = points.index(updated[0])
    overlap = len(points) - start
    assert 5 <= overlap * spacing <= 16
    assert points[start:] == updated[:overlap]
    for a, b in zip(first.waypoints[start:], second.waypoints):
        assert a.twist.twist.angular.z == b.twist.twist.angular.z
        assert a.pose.pose.orientation == b.pose.pose.orientation
    assert ros.output().count('全环路径验收通过') == 1


def test_race_requires_accepted_ring(ros):
    inputs = MissionInputs(ros)
    ros.start('path_generator', 'path_generator_node', {'acceleration.use_cone_direction': False}, {
        **COMMON, '/planning/centerline': 'line', '/system/localization_ready': 'localization_ready',
        '/planning/global_centerline_ready': 'global_ready', '/planning/path_confidence': 'confidence',
        '/system/localization_confidence': 'loc', '/planning/driven_trajectory_viz': 'viz'})
    maps = ros.publisher(ConeMap, 'map')
    poses = ros.publisher(PoseStamped, 'pose')
    lines = ros.publisher(Lane, 'line')
    laps = ros.publisher(UInt32, 'lap', latched=True)
    frozen = ros.publisher(Bool, 'global_ready', latched=True)
    paths = ros.received(Lane, 'path')
    status = ros.received(Bool, 'global_path_ready')
    ros.wait(lambda: inputs.states[-1].state == MissionState.EXPLORE and
             frozen.get_subscription_count() == 2 and lines.get_subscription_count(), inputs.begin)
    laps.publish(UInt32(data=1))
    frozen.publish(Bool(data=True))
    closed = ConeMap(is_closed=True, quality_ok=True)
    ros.wait(lambda: inputs.states[-1].state == MissionState.MAPPING_DONE,
             lambda: maps.publish(closed))
    rectangle = lane([(i, 0) for i in range(-10, 51)] + [(i, 20) for i in range(50, -11, -1)])
    ring = lane(TRACK9)

    def send(line):
        inputs.send()
        p = pose(ros)
        poses.publish(p)
        line.header = p.header
        lines.publish(line)

    ros.wait(lambda: paths and not paths[-1].waypoints and status and not status[-1].data and
             'wait=global_path' in inputs.states[-1].description, lambda: send(rectangle))
    assert inputs.states[-1].state == MissionState.MAPPING_DONE
    ros.wait(lambda: status[-1].data and paths[-1].waypoints and
             inputs.states[-1].state == MissionState.RACE, lambda: send(ring))
    ros.wait(lambda: not status[-1].data and not paths[-1].waypoints, lambda: send(rectangle))
    ros.spin(.15)
    assert not paths[-1].waypoints
