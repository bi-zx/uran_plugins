"""Generate the installed laser SLAM configuration for a URAN map directory."""
import argparse
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output_dir",type=Path)
    parser.add_argument("map_dir",type=Path)
    parser.add_argument("--namespace",default="",help="Fully qualify node keys for direct executable launch")
    parser.add_argument("--scan-topic",default="scan",help="Topic relative to the vendor node namespace")
    parser.add_argument("--odom-topic",help="Odometry topic relative to the vendor node namespace")
    parser.add_argument("--skip-correlative-search",action="store_true",help="Start local scan matching at the predicted pose when mapping")
    parser.add_argument("--scan-only",action="store_true",help="Run planar scan matching without upstream pose or IMU")
    args = parser.parse_args()
    write_configs(args.output_dir, args.map_dir, args.namespace, args.scan_topic, args.odom_topic,
                  args.scan_only, args.skip_correlative_search)


def write_configs(output_dir, map_dir, namespace, scan_topic="scan", odom_topic=None,
                  scan_only=False, skip_correlative_search=False, pose_dir=None):
    source = Path(get_package_share_directory("laser_slam"))/"param"
    output_dir.mkdir(parents=True,exist_ok=True)
    map_dir.mkdir(parents=True,exist_ok=True)
    dest = map_dir.resolve()
    for name in ("mapping_node.yaml","localization.yaml"):
        with (source/name).open() as stream:
            doc = yaml.safe_load(stream)
        node = next(iter(doc))
        params = doc[node]["ros__parameters"]
        params.update(laser_scan_topic="/"+scan_topic.strip("/"),frame_id="laser_odom",
                      max_range=5.0,missing_data_ray_length=0.0,map_save_path=str(dest)+"/",
                      pose_save_path=str((pose_dir or dest)/Path(params["pose_save_path"]).name))
        if odom_topic:
            params["odometry_topic"] = "/"+odom_topic.strip("/")
        if name == "mapping_node.yaml":
            params["use_real_time_map_beauti"] = False
            if scan_only:
                # Short, slow surveys still need successive measured scans in the saved probability grid.
                params.update(use_imu=False,use_real_time_correlative_scan_matching=True,num_accumulated=1,
                              max_time_seconds=min(params["max_time_seconds"],0.7))
            elif skip_correlative_search:
                params["use_real_time_correlative_scan_matching"] = False
        if name == "localization.yaml" and scan_only:
            params.update(use_imu=True, is_vision_constraint=False, need_save_pose=False)
        if namespace:
            doc = {"/"+namespace.strip("/")+"/"+node:doc[node]}
        with (output_dir/name).open("w") as stream:
            yaml.safe_dump(doc,stream,default_flow_style=False)


if __name__ == "__main__":
    main()
