#include <iostream>
#include <map>
#include "range_data_matching/map/probability_grid.h"
#include "laser_slam/map_build_node.hpp"

// Use the SDK lifecycle node for its calibration, graph construction, map services and output.
namespace cartographer {
namespace laser_slam {
class LaserOnlyMapNode : public MapBuildNode {
public:
  explicit LaserOnlyMapNode(int threads) : MapBuildNode(threads) {
    declare_parameter<int>("scan_queue_depth", 5);
  }
protected:
  nav2_util::CallbackReturn on_configure(const rclcpp_lifecycle::State & state) override {
    auto status=MapBuildNode::on_configure(state);
    if(status!=nav2_util::CallbackReturn::SUCCESS || local_slam_param_.use_imu) return status;
    last_matched_=transform::Rigid3d::Identity();
    initialized_=false;
    imu_subscription_.reset();
    odom_subscription_.reset();
    laser_subscription_.reset();
    std::string topic=get_parameter("laser_scan_topic").as_string();
    if(topic.front()=='/') topic.erase(0,1);
    // The SDK's start and stop services use the default mutually exclusive group.
    // Finish the current scan before stop_mapping takes the trajectory snapshot.
    const auto depth = get_parameter("scan_queue_depth").as_int();
    if (depth < 1) {
      RCLCPP_ERROR(get_logger(), "scan_queue_depth must be positive");
      return nav2_util::CallbackReturn::FAILURE;
    }
    laser_subscription_=create_subscription<sensor_msgs::msg::LaserScan>(topic,rclcpp::SensorDataQoS().keep_last(depth),
      std::bind(&LaserOnlyMapNode::scan,this,std::placeholders::_1));
    return status;
  }
private:
  void scan(sensor_msgs::msg::LaserScan::SharedPtr msg) {
    if (!is_on_active_status_) return;
    const auto & t=msg->header.stamp;
    const int64_t received_ns = now().nanoseconds();
    auto ticks=(static_cast<int64_t>(t.sec)+common::kUtsEpochOffsetFromUnixEpochInSeconds)*10000000ll+(t.nanosec+50)/100;
    if(ticks<=last_laser_time_) return;
    last_laser_time_=ticks;
    last_time_=common::FromUniversal(ticks);
    std::vector<sensor::RangefinderPoint> hits;
    for(size_t i=0;i<msg->ranges.size();++i) {
      const double r=msg->ranges[i], angle=msg->angle_min+i*static_cast<double>(msg->angle_increment);
      if(!std::isfinite(r) || r<msg->range_min || r>msg->range_max || r<=0.) continue;
      auto p=laser_t_odom_*Eigen::Vector3d(r*std::cos(angle),r*std::sin(angle),0.);
      const double distance=p.head<2>().norm();
      if(distance>=local_slam_param_.min_range && distance<=local_slam_param_.max_range) hits.push_back({p.cast<float>()});
    }
    if(hits.empty()) return;
    in_laser_process_=true;
    if(!initialized_) {
      // The first real scan defines the zero pose stored by the SDK frontend.
      local_slam_->InitialExtrapolatorWithPoses({{last_matched_,last_time_}});
      initialized_=true;
    }
    sensor::RangeData cloud{laser_t_odom_.translation().cast<float>(),sensor::PointCloud(last_time_,std::move(hits)),{}};
    auto filtered=local_slam_->VoxelFilter(cloud);
    // The next submap search starts at the preceding scan match. Both are planar.
    auto result=local_slam_->AddAccumulatedRangeData(last_time_,last_matched_,filtered,transform::Rigid3d::Identity());
    const int64_t matched_ns = now().nanoseconds();
    if(result) {
      const auto & pose=result->local_pose;
      last_matched_=pose;
      mapping_ptr_->AddRangeDataAndPose(result->range_data_in_local,pose);
      if(result->insertion_result) {
        const auto & insert=*result->insertion_result;
        auto id=pose_graph_->AddNode(insert.node_constant_data,0,insert.insertion_submaps);
        ++inserted_node_num_;
        id_data_[id]=result->range_data_in_local;
        if(insert.insertion_submaps.front()->insertion_finished()) ++id_.submap_index;
      }
      geometry_msgs::msg::PoseStamped output;
      output.header.stamp=t;
      output.header.frame_id=frame_id_;
      auto & p=output.pose.position;auto & q=output.pose.orientation;
      p.x=pose.translation().x();p.y=pose.translation().y();p.z=pose.translation().z();
      q.x=pose.rotation().x();q.y=pose.rotation().y();q.z=pose.rotation().z();q.w=pose.rotation().w();
      pose_publisher_->publish(output);
      const int64_t acquired_ns = rclcpp::Time(t).nanoseconds();
      RCLCPP_DEBUG(get_logger(), "Laser timing: input %.3f ms, matching %.3f ms, graph and publish %.3f ms",
        (received_ns - acquired_ns) * 1e-6, (matched_ns - received_ns) * 1e-6,
        (now().nanoseconds() - matched_ns) * 1e-6);
      geometry_msgs::msg::TransformStamped tf;tf.header=output.header;tf.child_frame_id=body_frame_;
      tf.transform.translation.x=p.x;tf.transform.translation.y=p.y;tf.transform.translation.z=p.z;
      tf.transform.rotation=q;tf_broadcaster_->sendTransform(tf);
    }
    in_laser_process_=false;
  }
  const std::string body_frame_="base_link";
  transform::Rigid3d last_matched_=transform::Rigid3d::Identity();
  bool initialized_=false;
};
}
}

// A stopped short survey can contain only an active submap. The SDK localizer
// searches frozen submaps whose insertion has finished. Finish the retained
// probability grids with the SDK before publishing the saved graph.
int finish_saved_graph(const std::string& source, const std::string& destination) {
  cartographer::stream::ProtoStreamReader reader(source);
  protos::mapping::proto::PoseGraphHeader header;
  protos::mapping::proto::PoseGraph graph;
  if (!reader.ReadProto(&header) || header.format_version() != 1 ||
      !reader.ReadProto(&graph) || !graph.submaps_size()) {
    std::cerr << "Expected a CyberDog laser pose graph with submaps" << std::endl;
    return 1;
  }
  cartographer::mapping::ValueConversionTables tables;
  using cartographer::transform::ToRigid3;
  using SubmapKey = std::pair<int, int>;
  std::map<SubmapKey, std::vector<Eigen::Vector3d>> body_positions;
  for (const auto& c : graph.constraint()) {
    if (c.tag() == protos::mapping::proto::PoseGraph::Constraint::INTRA_SUBMAP) {
      body_positions[{c.submap_id().trajectory_id(), c.submap_id().submap_index()}]
          .push_back(ToRigid3(c.relative_pose()).translation());
    }
  }
  int finished = 0;
  int extended = 0;
  for (auto& entry : *graph.mutable_submaps()) {
    auto& saved = *entry.mutable_submap();
    if (!saved.has_grid() || saved.num_range_data() == 0) {
      std::cerr << "Submap has no measured grid" << std::endl;
      return 1;
    }
    if (!saved.finished()) {
      cartographer::mapping::Submap2D submap(saved, &tables);
      submap.Finish();
      saved = submap.ToProto(true);
      ++finished;
    }
    // A forward-facing scanner can leave the chassis behind the cropped grid.
    // Keep cells for the actual keyframe origins; newly allocated cells stay unknown.
    const auto local = ToRigid3(saved.local_pose());
    cartographer::mapping::ProbabilityGrid grid(saved.grid(), &tables);
    const auto old_size = grid.limits().cell_limits();
    for (const auto& position : body_positions[{entry.id().trajectory_id(),entry.id().submap_index()}]) {
      const Eigen::Vector2f xy = (local * position).head<2>().cast<float>();
      grid.GrowLimits(xy);
    }
    const auto new_size = grid.limits().cell_limits();
    if (new_size.num_x_cells != old_size.num_x_cells || new_size.num_y_cells != old_size.num_y_cells) {
      *saved.mutable_grid() = grid.ToProto();
      ++extended;
    }
  }
  cartographer::stream::ProtoStreamWriter writer(destination);
  writer.WriteProto(header);
  writer.WriteProto(graph);
  if (!writer.Close()) return 1;
  std::cout << "Finished " << finished << " of " << graph.submaps_size() << " submaps; extended " << extended << " grids to include keyframe origins" << std::endl;
  return 0;
}

int main(int argc,char** argv) {
  if (argc == 4 && std::string(argv[1]) == "--finish-map") return finish_saved_graph(argv[2], argv[3]);
  rclcpp::init(argc,argv);
  FLAGS_logtostderr=true;
  rclcpp::executors::MultiThreadedExecutor executor;
  auto node=std::make_shared<cartographer::laser_slam::LaserOnlyMapNode>(4);
  executor.add_node(node->get_node_base_interface());
  executor.spin();
  rclcpp::shutdown();
}
