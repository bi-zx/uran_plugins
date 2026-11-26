#!/usr/bin/env bash
# Start a survey with a metric laser map and optional WGS84 registration.
set -e -o pipefail
usage() {
    echo "Usage: $0 ROBOT_NAMESPACE NEW_MAP_DIRECTORY [--depth-mode full|navigation|off] [--localize-from SAVED_MAP_DIRECTORY] [--gps-topic NAVSATFIX_TOPIC | --receiver-topic GPS_PAYLOAD_TOPIC]" >&2
    exit 2
}
[[ $# -ge 2 ]] || usage
base=/${1#/}; base=${base%/}
room=$(realpath -m "$2")
shift 2
depth_mode=full
saved_map=""
reference_mode=local
gps_args=()
while (( $# )); do
    [[ $# -ge 2 && -n $2 && $2 != --* ]] || usage
    case $1 in
        --depth-mode) depth_mode=$2 ;;
        --localize-from) saved_map=$(realpath "$2"); test -s "$saved_map/graph.pbstream" ;;
        --gps-topic|--receiver-topic)
            [[ $reference_mode == local ]] || usage
            reference_mode=geographic
            if [[ $1 == --gps-topic ]]; then gps_args=(-p "gps_topic:=$2"); else gps_args=(-p "receiver_topic:=$2"); fi ;;
        *) usage ;;
    esac
    shift 2
done
case $depth_mode in full|navigation|off) ;; *) usage ;; esac
survey=$base/uran_survey
map_id=${SURVEY_MAP_ID:-$(basename "${saved_map:-$room}")}
if [[ -n $saved_map && $depth_mode == full ]]; then usage; fi
here=$(cd "$(dirname "$0")" && pwd)
visual=${VISUAL_ODOMETRY_BIN:-$PWD/build/visual_odometry/visual_odometry}
exe="$(ros2 pkg prefix uran_ros2_adapter)/lib/uran_ros2_adapter"
if [[ $depth_mode == full ]]; then
    laser=${LASER_SLAM_BIN:-$PWD/build/ordered_slam/mapping}
    if [[ -z ${LASER_SLAM_BIN:-} && ! -x "$laser" ]]; then laser="$(ros2 pkg prefix laser_slam)/lib/laser_slam/mapping"; fi
    test -x "$visual" || { echo "Build the visual_odometry executable first" >&2; exit 2; }
else
    laser=${SCAN_ONLY_SLAM_BIN:-$PWD/build/ordered_slam/laser_mapping}
fi
[[ -x "$laser" ]] || { echo "Mapping executable unavailable: $laser" >&2; exit 2; }
saver="$(ros2 pkg prefix nav2_map_server)/lib/nav2_map_server/map_saver_cli"
export PYTHONPATH="$here/../src:${PYTHONPATH:-}" OPENBLAS_NUM_THREADS=1
if [ -e "$room/coverage.sqlite" ] || [ -e "$room/graph.pbstream" ]; then echo "Map already contains observations: $room" >&2; exit 2; fi
mkdir -p "$room/config" "$room/log"
# The desktop subscribes to one survey namespace per robot.
exec 9>"${TMPDIR:-/tmp}/uran-visual-${base//\//_}.lock"
flock -n 9 || { echo "Indoor mapping is already running for $base" >&2; exit 2; }
slam_args=(--scan-only)
if [[ $depth_mode == full ]]; then
    python3 "$here/prepare.py" "$room/config/visual" --namespace "$base"
    slam_args=(--odom-topic visual_odom --skip-correlative-search)
fi
if [[ -z $saved_map ]]; then
    python3 -m uran_cyberdog2_plugin.slam_params "$room/config" "$room" --namespace "$survey" "${slam_args[@]}"
fi
profile=${CYCLONEDDS_URI:-file:///etc/mi/cyclonedds.xml}
python3 - "${profile#file://}" "$room/config/cyclonedds.xml" <<'PY'
import sys,xml.etree.ElementTree as E
tree=E.parse(sys.argv[1]);root=tree.getroot();ns=root.tag[1:].split('}')[0]
E.register_namespace('',ns);E.register_namespace('xsi','http://www.w3.org/2001/XMLSchema-instance')
tag=lambda s:'{'+ns+'}'+s
domain=root.find(tag('Domain'));internal=domain.find(tag('Internal'))
if internal is None:internal=E.SubElement(domain,tag('Internal'))
size=internal.find(tag('MinimumSocketReceiveBufferSize'))
if size is None:size=E.SubElement(internal,tag('MinimumSocketReceiveBufferSize'))
size.text='4MB';tree.write(sys.argv[2],encoding='utf-8',xml_declaration=True)
PY
pids=(); active=0; raised=0
camera_node=${DEPTH_CAMERA_LIFECYCLE_NODE-"$base/camera/camera"}
camera_configured=0
camera_activated=0
previous_cap=$(cat /proc/sys/net/core/rmem_max)
restore_cap() {
    if (( raised )); then sudo -n sysctl -qw net.core.rmem_max="$previous_cap"; raised=0; fi
}
close_survey() {
    status=$?
    trap - EXIT INT TERM
    set +e
    restore_cap
    # Save clients can use the host's normal buffer after the mapping sockets open.
    export CYCLONEDDS_URI="$profile"
    if (( active )) && [[ -z $saved_map ]]; then
        timeout 24 "$saver" -t "$survey/survey_map" -f "$room/occupancy" --ros-args -p map_subscribe_transient_local:=true -p save_map_timeout:=12.0 || status=1
        vendor_map_name=$map_id
        if [[ -n ${SURVEY_READY_FILE:-} ]]; then vendor_map_name=laser_grid; fi
        timeout 35 python3 - "$survey/stop_mapping" "$vendor_map_name" <<'PY' || status=1
import sys,rclpy
from visualization.srv import Stop
rclpy.init(args=[]);n=rclpy.create_node('save_visual_survey');c=n.create_client(Stop,sys.argv[1])
if not c.wait_for_service(timeout_sec=5):raise RuntimeError('Map save service unavailable')
q=Stop.Request();q.finish=True;q.map_name=sys.argv[2]
f=c.call_async(q);rclpy.spin_until_future_complete(n,f,timeout_sec=25)
if not f.done() or not f.result().success:raise RuntimeError('Could not save localization graph')
n.destroy_node();rclpy.shutdown()
PY
        if [[ $depth_mode != full && -s "$room/graph.pbstream" ]]; then
            if "$laser" --finish-map "$room/graph.pbstream" "$room/graph.finished.pbstream"; then
                mv "$room/graph.finished.pbstream" "$room/graph.pbstream" || status=1
            else
                status=1
            fi
        fi
        if [ -s "$room/occupancy.yaml" ]; then
            python3 - "$room/occupancy.yaml" "$room/$vendor_map_name.yaml" <<'PY'
from pathlib import Path
import sys,yaml
for filename in sys.argv[1:]:
    p=Path(filename)
    if p.is_file():
        d=yaml.safe_load(p.read_text());d['image']=Path(d['image']).name;p.write_text(yaml.safe_dump(d,default_flow_style=False))
PY
        fi
    fi
    for pid in "${pids[@]}"; do kill -TERM "$pid" 2>/dev/null; done
    wait
    if (( camera_activated )); then ros2 lifecycle set "$camera_node" deactivate || status=1; fi
    if (( camera_configured )); then ros2 lifecycle set "$camera_node" cleanup || status=1; fi
    exit "$status"
}
trap close_survey EXIT
trap 'exit 0' INT TERM
if [[ $depth_mode != off ]] && (( previous_cap < 4194304 )); then
    sudo -n sysctl -qw net.core.rmem_max=4194304
    raised=1
fi
if [[ $depth_mode != off ]]; then export CYCLONEDDS_URI="file://$room/config/cyclonedds.xml"; fi
if [[ ( $depth_mode != off || -n $saved_map ) && -n $camera_node ]]; then
    camera_state=$(ros2 lifecycle get "$camera_node")
    case "$camera_state" in
        unconfigured*)
            ros2 lifecycle set "$camera_node" configure
            camera_configured=1
            ;&
        inactive*)
            ros2 lifecycle set "$camera_node" activate
            camera_activated=1
            ;;
        active*) ;;
        *) echo "Cannot start depth acquisition from state $camera_state" >&2; exit 1 ;;
    esac
fi
start() {
    local name=$1; shift
    setsid "$@" 9>&- </dev/null >"$room/log/$name.log" 2>&1 &
    pids+=("$!")
}
scan_topic="$base/scan"
map_surfaces='""'
sensor_program=map_observations
sensor_priority=4
pose_args=(-p pose_source:=scan_matching)
depth_args=(-p ground_frame:=odom -p odom_topic:=odom_out -p odom_body_alias:=base_link_leg -p use_odometry_ground_plane:=true
    -p planar_pose_topic:="$survey/dog_pose" -p rear_tof_topic:=rear_tof_payload)
if [[ $depth_mode == full ]]; then
    sensor_program=survey_sensors
    start sync "$exe/scan_imu_sync" --ros-args -p max_pending_scans:=3 -r __ns:="$survey" -r "scan:=$base/scan" -r "imu:=$base/camera/imu"
    laser_inputs=(-r "$survey/camera/imu:=$base/camera/imu" -r "$survey/visual_odom:=$base/visual_odom" -r "$survey/scan:=$survey/scan_synchronized")
    depth_args+=(-p depth_image_topic:=camera/depth/image_rect_raw -p depth_camera_info_topic:=camera/depth/camera_info
        -p sensor_adapter:=uran_cyberdog2_plugin.map_sensors:bind_sensors)
    scan_topic="$base/scan_fused"
    map_surfaces="$survey/surfaces"
    pose_args=(-p pose_includes_odometry:=true)
else
    laser_inputs=(-r "scan:=$base/scan" -r "laser_pose:=dog_pose")
    depth_args+=(-p sensor_adapter:=uran_cyberdog2_plugin.map_sensors:bind_sensors)
    if [[ $depth_mode == navigation ]]; then
        sensor_priority=0
        start sampled_depth "$exe/sampled_depth_cloud" --ros-args -r __ns:="$base" \
            -r image:=camera/depth/image_rect_raw -r camera_info:=camera/depth/camera_info -r sampled_points:="$survey/depth_points" -p publish_rate_hz:=6.0
        depth_args+=(-p depth_topic:="$survey/depth_points" -p depth_cloud_sensor_id:=depth_image)
    fi
fi
if [[ -n $saved_map ]]; then
    start localization python3 -u -m uran_cyberdog2_plugin.saved_localization "$base" "$survey" "$saved_map" "$room"
else
    start mapping "$laser" --ros-args -r __node:=map_builder -r __ns:="$survey" --params-file "$room/config/mapping_node.yaml" \
    "${laser_inputs[@]}" -r /tf:="$survey/tf"
fi
observation_args=(-r "/uran/runtime/dispatch:=${OBSERVATION_TOPIC:-$survey/observations}" -p "device_id:=${DEVICE_ID:-${base##*/}}" -p "component_id:=${COMPONENT_ID:-base}")
if [[ -n ${MISSION_INSTANCE_ID:-} ]]; then observation_args+=(-p "instance_id:=$MISSION_INSTANCE_ID"); fi
start laser_observations "$exe/laser_observations" --ros-args -r __ns:="$base" "${observation_args[@]}" -p scan_topic:="$base/scan"
start sensors nice -n "$sensor_priority" "$exe/$sensor_program" --ros-args -r __ns:="$base" "${depth_args[@]}" \
    -p unknown_range:=zero -p depth_pixel_stride:=4 -p max_wait_s:=1.1 \
    -r map_observations:__node:=survey_observations \
    "${observation_args[@]}" -p publish_scan_observations:=false -p map_id:="$map_id" -p map_frame:=laser_odom -p pose_topic:="$survey/dog_pose" "${pose_args[@]}" \
    -p "reference_mode:=$reference_mode" "${gps_args[@]}" -p terrain_max_age_s:=1.0 -p depth_rate_hz:=1.5 -p "surface_topic:=$map_surfaces"
if [[ -z $saved_map ]]; then
start grid nice -n 4 "$exe/survey_map" --ros-args -r __ns:="$survey" -p map_id:="$map_id" -p scan_topic:="$scan_topic" -p pose_topic:=dog_pose \
    -p map_frame:=laser_odom -p coverage_file:="$room/coverage.sqlite" -p "surface_topic:=$map_surfaces"
python3 - "$base" "$survey" "$depth_mode" <<'PY'
import sys,time,rclpy
from lifecycle_msgs.srv import ChangeState
from std_srvs.srv import SetBool
base,survey,depth_mode=sys.argv[1:];rclpy.init(args=[]);n=rclpy.create_node('start_visual_survey')
need={('laser_observations',base),('survey_observations',base),('survey_map',survey),('map_builder',survey)}
if depth_mode=='full':need.update({('fused_scan',base),('scan_imu_sync',survey)})
end=time.monotonic()+40
while time.monotonic()<end:
    if need.issubset(n.get_node_names_and_namespaces()):break
    rclpy.spin_once(n,timeout_sec=.1)
else:raise RuntimeError('Mapping nodes did not initialize; see the map log directory')
def call(cl,q):
    if not cl.wait_for_service(timeout_sec=10):raise RuntimeError(cl.srv_name+' unavailable')
    f=cl.call_async(q);rclpy.spin_until_future_complete(n,f,timeout_sec=15)
    if not f.done() or not f.result().success:raise RuntimeError(cl.srv_name+' failed')
client=n.create_client(ChangeState,survey+'/map_builder/change_state')
for step in (1,3):
    q=ChangeState.Request();q.transition.id=step;call(client,q)
if depth_mode!='full':
    q=SetBool.Request();q.data=True;call(n.create_client(SetBool,survey+'/start_mapping'),q)
n.destroy_node();rclpy.shutdown()
PY
if [[ $depth_mode == full ]]; then
    start visual "$visual" --ros-args -r __ns:="$base" --params-file "$room/config/visual/node.yaml"
    python3 - "$base/visual_odom" "$survey/start_mapping" <<'PY'
import sys,time,rclpy
from nav_msgs.msg import Odometry
from collections import deque
from rclpy.qos import qos_profile_sensor_data
from std_srvs.srv import SetBool
rclpy.init(args=[]);n=rclpy.create_node('await_visual_tracking')
client=n.create_client(SetBool,sys.argv[2])
ticks=deque(maxlen=3)
def observe(msg):
    stamp=msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9
    if not 0 <= time.time()-stamp <= 0.75:
        ticks.clear()
        return
    if ticks and not 0 < stamp-ticks[-1] <= 0.5:
        ticks.clear()
    ticks.append(stamp)
n.create_subscription(Odometry,sys.argv[1],observe,qos_profile_sensor_data)
end=time.monotonic()+65
while time.monotonic()<end and len(ticks)<3:rclpy.spin_once(n,timeout_sec=.1)
if len(ticks)<3:raise RuntimeError('Fresh visual tracking did not initialize; see visual.log')
if not client.wait_for_service(timeout_sec=10):raise RuntimeError('Mapping service unavailable')
q=SetBool.Request();q.data=True;f=client.call_async(q)
rclpy.spin_until_future_complete(n,f,timeout_sec=15)
if not f.done() or not f.result().success:raise RuntimeError('Could not start mapping')
n.destroy_node();rclpy.shutdown()
PY
fi
fi
active=1
if [[ $depth_mode != off ]]; then
    python3 - "${OBSERVATION_TOPIC:-$survey/observations}" "$map_id" "$saved_map" <<'PY_CAMERA'
import json, sys, time, rclpy
from rclpy.qos import qos_profile_sensor_data
from uran_ros2_msgs.msg import ContractEnvelope

rclpy.init(args=[])
node = rclpy.create_node('await_survey_depth')
topic, map_id, saved_map = sys.argv[1:]
ready = False
def observe(msg):
    global ready
    if msg.message_type != 'uran.sensors.observation.v1':
        return
    packet = json.loads(msg.payload_json)
    value = packet['value']
    if packet['observation_type'] == 'depth_rays' and value.get('map_id') == map_id:
        now = node.get_clock().now().nanoseconds
        ready = any(g.get('sensor_id') == 'depth_image' and g['points'] and
                    0 <= now-g['timestamp_ns'] <= 1000000000 for g in value['beams'])
node.create_subscription(ContractEnvelope, topic, observe, qos_profile_sensor_data)
end = time.monotonic()+(85 if saved_map else 25)
while not ready and time.monotonic()<end:
    rclpy.spin_once(node, timeout_sec=.1)
node.destroy_node()
rclpy.shutdown()
if not ready:
    raise RuntimeError('No fresh mapped depth camera rays for '+map_id+' on '+topic)
PY_CAMERA
fi
# Wait for a matched pose before a patrol can consume this map.
if [[ -n $saved_map ]]; then
    python3 - "$survey/dog_pose" <<'PY_POSE'
import sys,time,rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.qos import qos_profile_sensor_data
rclpy.init(args=[]); n=rclpy.create_node('await_saved_survey'); fresh=[]
def observe(m):
    age=time.time()-m.header.stamp.sec-m.header.stamp.nanosec*1e-9
    if 0 <= age < 1.0: fresh.append(True)
n.create_subscription(PoseStamped,sys.argv[1],observe,qos_profile_sensor_data)
end=time.monotonic()+80
while not fresh and time.monotonic()<end: rclpy.spin_once(n,timeout_sec=.15)
n.destroy_node();rclpy.shutdown()
if not fresh: raise RuntimeError('Saved map did not produce a globally matched pose')
PY_POSE
fi
restore_cap
if [[ -n ${SURVEY_READY_FILE:-} ]]; then touch "$SURVEY_READY_FILE"; fi
echo "Survey running ($reference_mode, depth mode $depth_mode). Press Ctrl+C to save $room."
wait -n || exit 1
echo "A survey process exited; see $room/log" >&2
exit 1
