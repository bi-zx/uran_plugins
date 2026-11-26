"""Publish poses in a selected saved map after the SDK confirms a global match."""
import signal
import subprocess
import sys
import time
from pathlib import Path

from ament_index_python.packages import get_package_prefix
from geometry_msgs.msg import PoseStamped
from lifecycle_msgs.srv import ChangeState
import rclpy
from rclpy.qos import QoSProfile, qos_profile_sensor_data
from std_msgs.msg import Int32
from std_srvs.srv import SetBool

from .slam_params import write_configs


def main():
    base, survey, saved, work = sys.argv[1:]
    saved, work = Path(saved), Path(work)
    if not (saved/"graph.pbstream").is_file():
        raise ValueError("missing graph in "+str(saved))
    scope = survey+"/localizer"
    write_configs(work/"config",saved,scope,scan_only=True,pose_dir=work)
    binary = Path(get_package_prefix("laser_slam"))/"lib/laser_slam/localization"
    rclpy.init(args=[])
    control = rclpy.create_node("saved_map_control",namespace=survey)
    watch = rclpy.create_node("saved_map_pose",namespace=survey)
    output = watch.create_publisher(PoseStamped,survey+"/dog_pose",10)
    matched_ns = None
    ready = False
    stopping = False

    def relocation(msg):
        nonlocal matched_ns
        if msg.data == 0 and matched_ns is None:
            matched_ns = watch.get_clock().now().nanoseconds
            print("laser_reloc_result=0",flush=True)

    def pose(msg):
        nonlocal ready
        t = msg.header.stamp.sec*10**9+msg.header.stamp.nanosec
        if matched_ns is not None and t >= matched_ns and msg.header.frame_id == "laser_odom":
            output.publish(msg)
            if not ready:
                print("Publishing poses in the saved map",flush=True)
                ready = True

    def stop(signum, frame):
        nonlocal stopping
        stopping = True

    def call(kind, name, request):
        client = control.create_client(kind,scope+"/"+name)
        if not client.wait_for_service(timeout_sec=12):
            raise RuntimeError(name+" unavailable")
        future = client.call_async(request)
        rclpy.spin_until_future_complete(control,future,timeout_sec=20)
        if not future.done() or not future.result().success:
            raise RuntimeError(name+" failed")

    watch.create_subscription(Int32,scope+"/laser_reloc_result",relocation,QoSProfile(depth=1))
    watch.create_subscription(PoseStamped,scope+"/raw_pose",pose,qos_profile_sensor_data)
    signal.signal(signal.SIGTERM,stop)
    signal.signal(signal.SIGINT,stop)
    # Leave the leg-odometry input in the private namespace. Localization uses laser and actual IMU.
    args = [str(binary),"--ros-args","-r","__node:=localization_node","-r","__ns:="+scope,
            "--params-file",str(work/"config/localization.yaml"),"-r",scope+"/scan:="+base+"/scan",
            "-r",scope+"/camera/imu:="+base+"/camera/imu","-r","dog_pose:="+scope+"/raw_pose",
            "-r","laser_pose:="+scope+"/raw_pose","-r","/tf:="+scope+"/tf","-r","/tf_static:="+scope+"/tf_static"]
    child = subprocess.Popen(args)
    active = False
    try:
        for step in (1,3):
            q = ChangeState.Request()
            q.transition.id = step
            call(ChangeState,"localization_node/change_state",q)
        q = SetBool.Request()
        q.data = True
        call(SetBool,"start_location",q)
        active = True
        deadline = time.monotonic()+65
        while not stopping:
            if child.poll() is not None:
                raise RuntimeError("saved-map localization exited")
            if not ready and time.monotonic()>deadline:
                raise RuntimeError("no globally matched pose in "+str(saved))
            rclpy.spin_once(watch,timeout_sec=.15)
    finally:
        try:
            if active and child.poll() is None:
                q = SetBool.Request()
                q.data = True
                call(SetBool,"stop_location",q)
        finally:
            if child.poll() is None:
                child.send_signal(signal.SIGINT)
            child.wait()
            watch.destroy_node()
            control.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()


if __name__ == "__main__":
    main()
