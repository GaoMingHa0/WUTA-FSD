"""Manual ROS integration smoke test; uses an isolated local DDS domain.

Run after sourcing ROS and the workspace:
  python3 ros_mpc_smoke.py /path/to/controller_node /path/to/controller.yaml
The simulated plant is deliberately simple; this is not a vehicle dynamics validation.
"""
import os, math, time, subprocess, sys, tempfile
os.environ['ROS_DOMAIN_ID']='217'
os.environ['ROS_LOCALHOST_ONLY']='1'
import rclpy
from geometry_msgs.msg import PoseStamped, TwistStamped
from autoware_msgs.msg import Lane, Waypoint, Command
from wuta_msgs.msg import MissionState
from std_msgs.msg import Bool
from rclpy.qos import QoSProfile, DurabilityPolicy
rclpy.init()
n=rclpy.create_node('mpc_smoke')
pose=n.create_publisher(PoseStamped,'/localization/pose',10)
velocity=n.create_publisher(TwistStamped,'/chcnav/velocity',10)
path=n.create_publisher(Lane,'/planning/final_waypoints',10)
mission=n.create_publisher(MissionState,'/system/mission_state',10)
emergencies=[]
n.create_subscription(Bool,'/system/emergency',lambda m: emergencies.append(time.monotonic()) if m.data else None,
                      QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
commands=[]
n.create_subscription(Command,'/control/command',lambda m: commands.append(m),20)
log=tempfile.TemporaryFile(mode='w+')
p=subprocess.Popen([sys.argv[1],'--ros-args','--params-file',sys.argv[2]],stdout=log,stderr=log)
try:
    x,y,yaw,v=0.,0.4,0.,1.5
    left=[]
    start=time.monotonic();last=start
    while time.monotonic()-start<6:
        now=time.monotonic();dt=min(now-last,.05);last=now
        stamp=n.get_clock().now().to_msg()
        msg=PoseStamped();msg.header.stamp=stamp;msg.header.frame_id='map';msg.pose.position.x=x;msg.pose.position.y=y;msg.pose.orientation.z=math.sin(yaw/2);msg.pose.orientation.w=math.cos(yaw/2);pose.publish(msg)
        vel=TwistStamped();vel.header.stamp=stamp;vel.header.frame_id='base_link';vel.twist.linear.x=v
        delta=math.radians(commands[-1].angle) if commands else 0
        vy=.807/1.614*v*math.tan(delta);vel.twist.linear.y=vy;velocity.publish(vel)
        lane=Lane();lane.header=msg.header
        for i in range(101):
            wp=Waypoint();wp.pose.pose.position.x=i*.5;wp.pose.pose.orientation.w=1.;wp.twist.twist.linear.x=2.;lane.waypoints.append(wp)
        path.publish(lane)
        mode=MissionState();mode.header.stamp=stamp;mode.state=MissionState.EXPLORE;mode.mission_mode=MissionState.MISSION_TRACKDRIVE;mission.publish(mode)
        rclpy.spin_once(n,timeout_sec=.005)
        if commands:
            c=commands[-1];left.append(c.angle)
            x+=dt*(v*math.cos(yaw)-vy*math.sin(yaw));y+=dt*(v*math.sin(yaw)+vy*math.cos(yaw));yaw+=dt*v*math.tan(delta)/1.614
            v=max(0,v+dt*(2*c.throttle_brake-.05*v))
        time.sleep(.015)
    assert len(commands)>30, len(commands)
    assert min(left)<-0.1, 'no correction steering'
    assert abs(y)<.4, f'no lateral convergence y={y}'
    assert all(math.isfinite(c.angle+c.speed+c.throttle_brake) for c in commands)
    print(f'ROS closed-loop: {len(commands)} commands, lateral error 0.400 -> {y:.3f}, speed={v:.3f}')
    def stream(duration, send_path):
        commands.clear()
        started=time.monotonic()
        while time.monotonic()-started<duration:
            stamp=n.get_clock().now().to_msg()
            msg.header.stamp=vel.header.stamp=mode.header.stamp=stamp
            pose.publish(msg);velocity.publish(vel);mission.publish(mode)
            if send_path:
                lane.header.stamp=stamp
                path.publish(lane)
            until=time.monotonic()+.02
            while time.monotonic()<until:
                rclpy.spin_once(n,timeout_sec=.005)
        return started

    # Continuous false authorization is not a stream timeout.
    vel.twist.linear.x=1.0
    vel.twist.linear.y=0.0
    stream(.8,True)
    assert len(commands)>20 and any(c.throttle_brake>0 for c in commands[-15:])
    assert not emergencies
    stream(.3,True)
    assert any(c.throttle_brake>0 for c in commands), 'no ongoing control output'
    # Stop only the path, then restore it after the emergency latch.
    start=stream(.85,False)
    assert len(emergencies)==1 and .42<emergencies[0]-start<.6, emergencies
    assert commands and commands[-1].speed==commands[-1].angle==commands[-1].throttle_brake==0
    stream(.2,True)
    assert not commands and len(emergencies)==1, 'latched controller resumed publication'
    print('ROS authorization and stale-path checks passed')
finally:
    p.terminate();p.wait(timeout=5)
    if sys.exc_info()[0] is not None:
        log.seek(0);print(log.read(),file=sys.stderr)
    log.close();n.destroy_node();rclpy.shutdown()
