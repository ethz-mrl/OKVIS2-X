/**
 * OKVIS2-X - Open Keyframe-based Visual-Inertial SLAM Configurable with Dense 
 * Depth or LiDAR, and GNSS
 *
 * Copyright (c) 2015, Autonomous Systems Lab / ETH Zurich
 * Copyright (c) 2020, Smart Robotics Lab / Imperial College London
 * Copyright (c) 2025, Mobile Robotics Lab / Technical University of Munich 
 * and ETH Zurich
 *
 * SPDX-License-Identifier: BSD-3-Clause, see LICENESE file for details
 */

/**
 * @file Publisher.cpp
 * @brief Source file for the Publisher class.
 * @author Stefan Leutenegger
 * @author Andreas Forster
 */

#include <glog/logging.h>
#include <okvis/ros2/Publisher.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/static_transform_broadcaster.h>
#include <tf2_eigen/tf2_eigen.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <pcl_conversions/pcl_conversions.h>
#include <std_msgs/msg/color_rgba.hpp>

#include <okvis/FrameTypedefs.hpp>

#include <algorithm>
#include <cmath>
#include <limits>

/// \brief okvis Main namespace of this package.
namespace okvis {

// Default constructor.
Publisher::Publisher(std::shared_ptr<rclcpp::Node> node)
    : trajectoryOutput_(false),
      trajectoryLocked_(false)
{
  setupNode(node);
}

void Publisher::setupNode(std::shared_ptr<rclcpp::Node> node)
{
  // set up node
  node_ = node;

  pubSlice_ =             node_->create_publisher<visualization_msgs::msg::Marker>("se_map_slice", default_qos_);
  pubOdometry_ =          node_->create_publisher<nav_msgs::msg::Odometry>("okvis_odometry", default_qos_);
  pubPath_ =              node_->create_publisher<visualization_msgs::msg::Marker>("okvis_path", default_qos_);
  pubTransform_ =         node_->create_publisher<geometry_msgs::msg::TransformStamped>("okvis_transform", default_qos_);
  const int qosDepth = node_->declare_parameter<int>("qos_depth", 256);
  auto submap_qos = rclcpp::QoS(rclcpp::KeepLast(qosDepth));
  submap_qos.reliable();
  auto pose_graph_qos = rclcpp::QoS(rclcpp::KeepLast(1));
  pose_graph_qos.reliable();
  pubMesh_ =              node_->create_publisher<visualization_msgs::msg::Marker>("okvis_mesh", default_qos_);
  pubSubmapVisualMesh_ =  node_->create_publisher<okvis_msgs::msg::SubmapVisualMesh>("submap_visual_mesh", submap_qos);
  pubSubmapObjectTable_ = node_->create_publisher<okvis_msgs::msg::SubmapObjectTable>("submap_object_table", submap_qos);
  pubPoseGraph_ =         node_->create_publisher<nav_msgs::msg::Path>("pose_graph", pose_graph_qos);
  pubPointsMatched_ =     node_->create_publisher<sensor_msgs::msg::PointCloud2>("okvis_points_matched", default_qos_);
  pubPointsAlignment_ =   node_->create_publisher<sensor_msgs::msg::PointCloud2>("okvis_points_alignment", default_qos_);
  pubMultisessionMatched_ = node->create_publisher<sensor_msgs::msg::PointCloud2>("okvis_multisession_matched", default_qos_);
  pubMultisessionMap_ =     node->create_publisher<sensor_msgs::msg::PointCloud2>("okvis_multisession_map", default_qos_);
  tfBroadcaster_ =          node->create_publisher<tf2_msgs::msg::TFMessage>("/tf", default_qos_);

  // get the mesh, if there is one
  // where to get the mesh from
  std::string mesh_file;
  bool loaded_mesh;
  node_->declare_parameter("mesh_file", "");
  loaded_mesh = node_->get_parameter("mesh_file", mesh_file);
  meshMsg_ = std::make_shared<visualization_msgs::msg::Marker>();
  if (loaded_mesh) {
    meshMsg_->mesh_resource = mesh_file;

    // fill orientation
    meshMsg_->pose.orientation.x = 0;
    meshMsg_->pose.orientation.y = 0;
    meshMsg_->pose.orientation.z = 0;
    meshMsg_->pose.orientation.w = 1;

    // fill position
    meshMsg_->pose.position.x = 0;
    meshMsg_->pose.position.y = 0;
    meshMsg_->pose.position.z = 0;

    // scale -- needed
    meshMsg_->scale.x = 1.0;
    meshMsg_->scale.y = 1.0;
    meshMsg_->scale.z = 1.0;

    meshMsg_->action = visualization_msgs::msg::Marker::ADD;
    meshMsg_->color.a = 1.0; // Don't forget to set the alpha!
    meshMsg_->color.r = 1.0;
    meshMsg_->color.g = 1.0;
    meshMsg_->color.b = 1.0;

    // embedded material / colour
    //meshMsg_->mesh_use_embedded_materials = true;
  } else {
    LOG(INFO) << "no mesh found for visualisation, set ros param mesh_file, if desired";
    meshMsg_->mesh_resource = "";
  }
}

Publisher::~Publisher()
    = default;

void Publisher::setBodyTransform(const okvis::kinematics::Transformation& T_BS) {
  T_BS_ = T_BS;
  T_SB_ = T_BS_.inverse();
}

void Publisher::setCsvFile(const std::string & filename, bool rpg)
{
  trajectoryOutput_.setCsvFile(filename, rpg);
}

bool Publisher::realtimePredictAndPublish(const okvis::Time& stamp,
                         const Eigen::Vector3d& alpha,
                         const Eigen::Vector3d& omega) {

  // store in any case
  imuMeasurements_.push_back(ImuMeasurement(stamp, ImuSensorReadings(omega,alpha)));

  // add to Trajectory if possible
  bool success = false;
  State state;
  if(!trajectoryLocked_) {
    trajectoryLocked_ = true;
    for(auto & imuMeasurement : imuMeasurements_) {
      State propagatedState;
      if(trajectory_.addImuMeasurement(imuMeasurement.timeStamp,
                                       imuMeasurement.measurement.accelerometers,
                                       imuMeasurement.measurement.gyroscopes,
                                       propagatedState)) {
        state = propagatedState;
        success = true;
      }
    }
    imuMeasurements_.clear();
    trajectoryLocked_ = false;
    if(!success) {
      return false;
    }
  } else {
    return false;
  }

  // only publish according to rate
  if((state.timestamp - lastTime_).toSec()
      < (1.0/double(odometryPublishingRate_))) {
    return false;
  }
  lastTime_ = state.timestamp;

  const okvis::kinematics::Transformation T_WS = state.T_WS;
  const kinematics::Transformation T_SB = T_BS_.inverse();
  const okvis::kinematics::Transformation T_WB = T_WS * T_SB;

  // Publish Odometry
  // note: velocity and angular velocity needs to be expressed in child frame, i.e. "body"
  // see http://docs.ros.org/en/noetic/api/nav_msgs/html/msg/Odometry.html
  const kinematics::Transformation T_BW = T_WB.inverse();
  const Eigen::Vector3d v_B = T_BW.C() * state.v_W + T_BS_.C() * T_SB.r().cross(state.omega_S);
  const Eigen::Matrix3d C_BS = T_BS_.C();
  const Eigen::Vector3d omega_B = C_BS * state.omega_S; // of body represented in body

  publishRealTimePropagation(state.timestamp, T_WB.r(), T_WB.q(), v_B, omega_B);
  return true;
}

void Publisher::setTimeOffset(double offsetSec) {
  timeOffsetNSec_.store(static_cast<int64_t>(std::llround(offsetSec * 1.0e9)));
  RCLCPP_INFO(node_->get_logger(),
              "Publishing with a time offset of %f s added to the okvis timestamps.", offsetSec);
}

rclcpp::Time Publisher::toRosTime(const okvis::Time & timestamp) const {
  const int64_t nsec = static_cast<int64_t>(timestamp.toNSec()) + timeOffsetNSec_.load();
  return rclcpp::Time(std::max<int64_t>(0, nsec));
}

void Publisher::publishEstimatorUpdate(
  const State& state, const TrackingState & trackingState,
  std::shared_ptr<const AlignedMap<StateId, State>> updatedStates,
  std::shared_ptr<const MapPointVector> landmarks) {

  // forward to existing writer
  trajectoryOutput_.processState(state, trackingState, updatedStates, landmarks);

  // pose
  rclcpp::Time t = toRosTime(state.timestamp); // Header timestamp.
  const okvis::kinematics::Transformation T_WS = state.T_WS;
  const kinematics::Transformation T_SB = T_BS_.inverse();
  const okvis::kinematics::Transformation T_WB = T_WS * T_SB;

  // publish pose:
  auto poseMsg = std::make_shared<geometry_msgs::msg::TransformStamped>(); // Pose message.
  poseMsg->child_frame_id = "body";
  poseMsg->header.frame_id = "world";
  poseMsg->header.stamp = t;
  //if ((node_->now() - t).seconds() > 10.0)
  //  poseMsg->header.stamp = node_->now(); // hack for dataset processing

  // fill orientation
  Eigen::Quaterniond q = T_WB.q();
  poseMsg->transform.rotation.x = q.x();
  poseMsg->transform.rotation.y = q.y();
  poseMsg->transform.rotation.z = q.z();
  poseMsg->transform.rotation.w = q.w();

  // fill position
  Eigen::Vector3d r = T_WB.r();
  poseMsg->transform.translation.x = r[0];
  poseMsg->transform.translation.y = r[1];
  poseMsg->transform.translation.z = r[2];

  // publish current pose
  pubTransform_->publish(*poseMsg);
  auto tfMsg = std::make_shared<tf2_msgs::msg::TFMessage>();
  tfMsg->transforms.push_back(*poseMsg);

  // Multi-session extrinsic
  const kinematics::Transformation T_WprevWcur = state.T_WprevWcur;
  auto extrinsicMsg = std::make_shared<geometry_msgs::msg::TransformStamped>();
  extrinsicMsg->child_frame_id = "world";
  extrinsicMsg->header.frame_id = "map";
  extrinsicMsg->header.stamp = t;

  extrinsicMsg->transform.rotation.x = T_WprevWcur.q().x();
  extrinsicMsg->transform.rotation.y = T_WprevWcur.q().y();
  extrinsicMsg->transform.rotation.z = T_WprevWcur.q().z();
  extrinsicMsg->transform.rotation.w = T_WprevWcur.q().w();

  extrinsicMsg->transform.translation.x = T_WprevWcur.r().x();
  extrinsicMsg->transform.translation.y = T_WprevWcur.r().y();
  extrinsicMsg->transform.translation.z = T_WprevWcur.r().z();

  tfMsg->transforms.push_back(*extrinsicMsg);

  // Publish transforms.
  tfBroadcaster_->publish(*tfMsg);

  // check if empty
  if(updatedStates->empty()) {
    return; // otherwise it will override landmarks and path (plus create unnecessary traffic)
  }

  // update Trajectory object
  std::set<okvis::StateId> affectedStateIds;
  while(trajectoryLocked_);
  trajectoryLocked_ = true;
  trajectory_.update(trackingState, updatedStates, affectedStateIds);
  trajectoryLocked_ = false;

  // now for the path (in segments of 1000 state IDs)
  auto path = std::make_shared<visualization_msgs::msg::Marker>(); // The path message.
  path->header.stamp = t;
  path->header.frame_id = "world";
  path->ns = "okvis_path";
  path->type = visualization_msgs::msg::Marker::LINE_STRIP; // Type of object
  path->action = 0; // 0 add/modify an object, 1 (dprcd), 2 deletes an object, 3 deletes all objects
  path->pose.position.x = 0.0;
  path->pose.position.y = 0.0;
  path->pose.position.z = 0.0;
  path->pose.orientation.x = 0.0;
  path->pose.orientation.y = 0.0;
  path->pose.orientation.z = 0.0;
  path->pose.orientation.w = 1.0;
  path->color.r = 0.8;
  path->color.g = 0.8;
  path->color.b = 0.0;
  path->color.a = 1.0;
  path->scale.x = 0.015;
  path->lifetime = rclcpp::Duration::from_seconds(0); // 0 for infinity

  // publish paths as batches of 1000 points.
  uint64_t firstId = affectedStateIds.begin()->value();
  uint64_t id = (firstId/1000)*1000;
  if(id==0) {
    id = 1;
  }
  path->id = (id/1000)*1000;
  if(path->id != 0) {
    // link to previous path segment
    okvis::State state;
    if(trajectory_.getState(okvis::StateId(path->id-1), state)) {
      const okvis::kinematics::Transformation T_WB_p = state.T_WS * T_SB;
      const Eigen::Vector3d& r = T_WB_p.r();
      geometry_msgs::msg::Point point;
      point.x = r[0];
      point.y = r[1];
      point.z = r[2];
      path->points.push_back(point);
    }
  }
  const uint64_t latestId = updatedStates->rbegin()->first.value();
  while(id <= latestId) {
    uint64_t roundedId = (id/1000)*1000;
    if(path->id != int64_t(roundedId)) {
      pubPath_->publish(*path); // first publish finished segment
      path->id = roundedId;
      // ..object ID useful in conjunction with namespace for manipulating&deleting the object later
      geometry_msgs::msg::Point lastPoint =  path->points.back(); // save last point
      path->points.clear(); // start new segment
      path->points.push_back(lastPoint);
    }
    okvis::State state;
    if(!trajectory_.getState(okvis::StateId(id), state)) continue;
    const okvis::kinematics::Transformation T_WB_p = state.T_WS * T_SB;
    const Eigen::Vector3d& r = T_WB_p.r();
    geometry_msgs::msg::Point point;
    point.x = r[0];
    point.y = r[1];
    point.z = r[2];
    path->points.push_back(point);
    ++id;
  }
  pubPath_->publish(*path); // publish last segment

  // finally the landmarks
  pcl::PointCloud<pcl::PointXYZRGB> pointsMatched; // Point cloud for matched points.
  pointsMatched.reserve(landmarks->size());

  // transform points into custom world frame:
  /// \todo properly from ros params -- also landmark thresholds below
  for (const auto & lm : *landmarks) {
    // check infinity
    if (fabs((double) (lm.point[3])) < 1.0e-8)
      continue;

    // check quality
    if (lm.quality < 0.01)
      continue;

    pointsMatched.push_back(pcl::PointXYZRGB());
    const Eigen::Vector4d point = lm.point;
    pointsMatched.back().x = point[0] / point[3];
    pointsMatched.back().y = point[1] / point[3];
    pointsMatched.back().z = point[2] / point[3];
    pointsMatched.back().g = 255 * (std::min(0.1f, (float)lm.quality) / 0.1f);
  }
  pointsMatched.header.frame_id = "world";
  auto pointsMatchedMsg = std::make_shared<sensor_msgs::msg::PointCloud2>();
  pcl::toROSMsg(pointsMatched, *pointsMatchedMsg);
  pointsMatchedMsg->header.frame_id = "world";

#if PCL_VERSION >= PCL_VERSION_CALC(1,7,0)
  std_msgs::msg::Header header;
  header.stamp = t;
  pointsMatched.header.stamp = pcl_conversions::toPCL(header).stamp;
#else
  pointsMatched.header.stamp=_t;
#endif

  // and now publish them:
  pubPointsMatched_->publish(*pointsMatchedMsg);

}

void Publisher::setupImageTopics(const okvis::cameras::NCameraSystem & nCameraSystem) {
  pubImages_.clear();
  bool rgb_found = false;
  for(size_t i=0; i< nCameraSystem.numCameras(); ++i) {
    std::string name;
    if(nCameraSystem.cameraType(i).isColour) {
      name = "rgb"+std::to_string(i);
      rgb_found = true;
    } else {
      name = "cam"+std::to_string(i);
    }
    pubImages_[name] = node_->create_publisher<sensor_msgs::msg::Image>(name+"_matches", rclcpp::SensorDataQoS());
  }
  std::string name = "Top Debug View";
  pubImages_[name] = node_->create_publisher<sensor_msgs::msg::Image>("top_debug_view", rclcpp::SensorDataQoS());
  skip_uncolored_ = rgb_found;
#ifdef OKVIS_COLIDMAP
  name = "language_rgb";
  pubImages_[name] = node_->create_publisher<sensor_msgs::msg::Image>(
      "language_rgb", default_qos_);
  name = "sam_masks";
  pubImages_[name] = node_->create_publisher<sensor_msgs::msg::Image>(
      "sam_masks", default_qos_);
#endif
}

void Publisher::setMeshesPath(std::string meshesDir){
  meshesDir_ = meshesDir;
}

bool Publisher::publishImages(const std::map<std::string, cv::Mat>& images) const {
  for(const auto & image : images) {
    sensor_msgs::msg::Image::SharedPtr msg
      = cv_bridge::CvImage(std_msgs::msg::Header(), "bgr8", image.second).toImageMsg();
    const auto & pubIter = pubImages_.find(image.first);
    if(pubIter == pubImages_.end()) {
      continue;
    }
    pubIter->second->publish(*msg);
  }
  return true;
}

void Publisher::setupNetworkTopics(const std::string & topicName) {
  // TODO: properly set topic names
  std::string name = topicName + "Depth";
  pubImages_[name] = node_->create_publisher<sensor_msgs::msg::Image>("network_depth", rclcpp::SensorDataQoS());

  name = topicName + "Sigma";
  pubImages_[name] = node_->create_publisher<sensor_msgs::msg::Image>("network_sigma", rclcpp::SensorDataQoS());
}

void Publisher::publishSubmapsAsCallback(std::unordered_map<uint64_t, okvis::kinematics::Transformation, std::hash<uint64_t>, std::equal_to<uint64_t>, Eigen::aligned_allocator<std::pair<const uint64_t, okvis::kinematics::Transformation>>> submapPoseLookup,
                                         std::unordered_map<uint64_t, std::shared_ptr<okvis::SupereightMapType>> submapLookup,
                                         std::shared_ptr<okvis::ObjectMap> objectMap) 
{ 
  constexpr size_t n = okvis::SupereightMapType::SurfaceMesh::value_type::num_vertexes;

  std_msgs::msg::Header header;
  header.stamp = node_->now();
  header.frame_id = "world";

  for (const auto& submapPose : submapPoseLookup) {
    submapPoses_[submapPose.first] = submapPose.second.T().cast<float>();
  }

  nav_msgs::msg::Path poseGraph;
  poseGraph.header = header;
  poseGraph.poses.reserve(submapPoses_.size());
  for (const auto& submapPose : submapPoses_) {
    geometry_msgs::msg::PoseStamped pose;
    pose.header.stamp = header.stamp;
    pose.header.frame_id = "keyframe_" + std::to_string(submapPose.first);
    const Eigen::Vector3f r_WK = submapPose.second.topRightCorner<3, 1>();
    Eigen::Quaternionf q_WK(submapPose.second.topLeftCorner<3, 3>());
    q_WK.normalize();
    pose.pose.position.x = r_WK.x();
    pose.pose.position.y = r_WK.y();
    pose.pose.position.z = r_WK.z();
    pose.pose.orientation.x = q_WK.x();
    pose.pose.orientation.y = q_WK.y();
    pose.pose.orientation.z = q_WK.z();
    pose.pose.orientation.w = q_WK.w();
    poseGraph.poses.push_back(pose);
  }
  pubPoseGraph_->publish(poseGraph);

  if (submapLookup.empty()) {
    return;
  }
  const auto latestSubmapIt = std::max_element(
      submapLookup.begin(), submapLookup.end(),
      [](const auto& lhs, const auto& rhs) {
        return lhs.first < rhs.first;
      });
  const uint64_t latestSubmapId = latestSubmapIt->first;

  // Only publish the newest submap from the OKVIS process. A separate process
  // caches these okvis_msgs representations and republishes MarkerArrays for RViz.
  for (auto& it: submapLookup) {
    if (it.first != latestSubmapId) {
      continue;
    }
    const bool containsObjects = objectMap && objectMap->containsMap(it.first);

    auto mesh = se::algorithms::marching_cube(it.second->getOctree());

    okvis_msgs::msg::SubmapVisualMesh visualMesh;
    visualMesh.header = header;
    visualMesh.header.frame_id = "keyframe_" + std::to_string(it.first);
    visualMesh.submap_id = it.first;
    visualMesh.points.resize(n * mesh.size());

    Eigen::Matrix4f T_KM = it.second->getTWM().matrix();
    T_KM.topLeftCorner<3, 3>() *= it.second->getRes();

    size_t valMeshCnt = 0;
    std::vector<uint32_t> triangleObjectIds;
    triangleObjectIds.reserve(mesh.size());

    if (containsObjects) {
      okvis_msgs::msg::SubmapObjectTable objectTable;
      objectTable.header = visualMesh.header;
      objectTable.submap_id = it.first;
      const auto& submapObjects = objectMap->submapObjects(it.first);
      objectTable.objects.reserve(submapObjects.size());
      for (const auto& objectEntry : submapObjects) {
        okvis_msgs::msg::ObjectDescriptor objectDescriptor;
        objectDescriptor.object_id = static_cast<uint32_t>(objectEntry.first);
        objectDescriptor.descriptor_dim =
            static_cast<uint32_t>(Descriptor::SizeAtCompileTime);
        objectDescriptor.num_pixels = static_cast<uint32_t>(std::min<size_t>(
            objectEntry.second.num_pixels_, std::numeric_limits<uint32_t>::max()));
        const Eigen::Index descriptorSize = std::min<Eigen::Index>(
            Descriptor::SizeAtCompileTime,
            static_cast<Eigen::Index>(objectDescriptor.descriptor.size()));
        for (Eigen::Index descriptorIdx = 0; descriptorIdx < descriptorSize;
             ++descriptorIdx) {
          objectDescriptor.descriptor[static_cast<size_t>(descriptorIdx)] =
              objectEntry.second.vl_feature_[descriptorIdx];
        }
        objectTable.objects.push_back(objectDescriptor);
      }
      pubSubmapObjectTable_->publish(objectTable);
    }

    #ifdef OKVIS_COLIDMAP
    std_msgs::msg::ColorRGBA defaultColor;
    defaultColor.r = 0.8;
    defaultColor.g = 0.8;
    defaultColor.b = 0.8;
    defaultColor.a = 1.0;
    visualMesh.vertex_colors.resize(n * mesh.size());
    for (size_t i = 0; i < mesh.size(); i++) {
      if constexpr(okvis::SupereightMapType::SurfaceMesh::value_type::col_ == se::Colour::On) {
        if(skip_uncolored_ && !mesh[i].colour.vertexes) {
          continue;
        }
      }

      const Eigen::Vector3f v0_K = (T_KM * (mesh[i].vertexes[0].homogeneous())).template head<3>();
      const Eigen::Vector3f v1_K = (T_KM * (mesh[i].vertexes[1].homogeneous())).template head<3>();
      const Eigen::Vector3f v2_K = (T_KM * (mesh[i].vertexes[2].homogeneous())).template head<3>();

      tf::pointEigenToMsg(v0_K.template cast<double>(), visualMesh.points[n * valMeshCnt + 0]);
      tf::pointEigenToMsg(v1_K.template cast<double>(), visualMesh.points[n * valMeshCnt + 1]);
      tf::pointEigenToMsg(v2_K.template cast<double>(), visualMesh.points[n * valMeshCnt + 2]);
      triangleObjectIds.push_back(static_cast<uint32_t>(mesh[i].id.id));

      for(size_t v = 0; v < n; v++) {
        visualMesh.vertex_colors[n * valMeshCnt + v] = defaultColor;
      }
      if constexpr(okvis::SupereightMapType::SurfaceMesh::value_type::col_ == se::Colour::On) {
        if(mesh[i].colour.vertexes) {
          for(size_t v = 0; v < n; v++) {
            auto& msgColour = visualMesh.vertex_colors[n * valMeshCnt + v];
            const auto& meshColour = mesh[i].colour.vertexes.value()[v];
            msgColour.r = float(meshColour.r) / UINT8_MAX;
            msgColour.g = float(meshColour.g) / UINT8_MAX;
            msgColour.b = float(meshColour.b) / UINT8_MAX;
            msgColour.a = 1.0;
          }
        }
      }
      valMeshCnt ++;
    }
    visualMesh.points.resize(n * valMeshCnt);
    visualMesh.vertex_colors.resize(n * valMeshCnt);
    #else
    for (size_t i = 0; i < mesh.size(); i++) {
      const Eigen::Vector3f v0_K = (T_KM * (mesh[i].vertexes[0].homogeneous())).template head<3>();
      const Eigen::Vector3f v1_K = (T_KM * (mesh[i].vertexes[1].homogeneous())).template head<3>();
      const Eigen::Vector3f v2_K = (T_KM * (mesh[i].vertexes[2].homogeneous())).template head<3>();
  
      tf::pointEigenToMsg(v0_K.template cast<double>(), visualMesh.points[n * valMeshCnt + 0]);
      tf::pointEigenToMsg(v1_K.template cast<double>(), visualMesh.points[n * valMeshCnt + 1]);
      tf::pointEigenToMsg(v2_K.template cast<double>(), visualMesh.points[n * valMeshCnt + 2]);
      valMeshCnt ++;
    }
    visualMesh.points.resize(n * valMeshCnt);
    #endif

    visualMesh.triangle_object_ids = triangleObjectIds;
    pubSubmapVisualMesh_->publish(visualMesh);
  }
  
  return;
}

void Publisher::publishFieldSliceAsCallback(
    const State& latest_state,
    const AlignedUnorderedMap<uint64_t, se::Submap<okvis::SupereightMapType>>& seSubmapLookup)
{
  // Get the latest submap.
  const auto it = std::max_element(seSubmapLookup.begin(),
                                   seSubmapLookup.end(),
                                   [](const auto& lhs, const auto& rhs) -> bool {
                                     return lhs.first < rhs.first;
                                   });
  if (it == seSubmapLookup.end()) {
    return;
  }
  const kinematics::Transformation T_WK(seSubmapLookup.at(it->first).T_WK.matrix().cast<double>());
  const kinematics::Transformation T_KW = T_WK.inverse();
  const Eigen::Matrix4f T_WK_e = T_WK.T().cast<float>();
  auto msg = std::make_shared<visualization_msgs::msg::Marker>();
  msg->header.stamp = toRosTime(latest_state.timestamp);
  msg->header.frame_id = "world";
  msg->ns = "field_slice";
  msg->id = 0;
  msg->type = visualization_msgs::msg::Marker::TRIANGLE_LIST; //CUBE_LIST
  msg->action = visualization_msgs::msg::Marker::ADD;
  msg->pose.orientation.w = 1;
  msg->scale.x = 1;
  msg->scale.y = 1;
  msg->scale.z = 1;
  const Eigen::Vector3d t_WB = (latest_state.T_WS * T_SB_).r();
  // The slice frame Sl is axis-aligned with the world frame W and has the same
  // origin {O} as the body frame B.
  const kinematics::Transformation T_WSl(t_WB, Eigen::Quaterniond(1, 0, 0, 0));
  Eigen::Matrix4f T_KO = (T_KW * T_WSl).T().cast<float>();
  se::QuadMesh<se::Colour::On, se::Id::Off> quad_mesh;
  quad_mesh.reserve(se::math::sq(it->second.map->getOctree().getSize()));
  const Eigen::Array3f aabb_min = it->second.map->aabb().min();
  const Eigen::Array3f aabb_max = it->second.map->aabb().max();
  const Eigen::Vector3f dim = it->second.map->getDim();
  float res = it->second.map->getRes();
  for (float y = -dim.y(); y < dim.y(); y += res) {
      for (float x = -dim.x(); x < dim.x(); x += res) {
          const Eigen::Vector3f point_O(x, y, 0);
          const Eigen::Vector3f point_W = (T_KO * point_O.homogeneous()).head<3>();
          if ((point_W.array() < aabb_min).any() || (point_W.array() > aabb_max).any()) {
              // Skip points outside the map AABB for speed.
              continue;
          }
          Eigen::Vector3i voxel_coord;
          it->second.map->pointToVoxel<se::Safe::Off>(point_W, voxel_coord);

          // Check occupancy to skip faces in unknown space
          se::field_t occ = se::get_field(se::visitor::getData(it->second.map->getOctree(), voxel_coord));
          se::RGB slice_face_color{0, 0, 0};
          if (occ > 0) {
            slice_face_color.r = 255;
          } else if (occ < -15.0f) {
            slice_face_color.g = 255;
          } else {
            continue;
          }

          quad_mesh.emplace_back();
          quad_mesh.back().colour.face = slice_face_color;
          quad_mesh.back().vertexes[0] = point_O;
          quad_mesh.back().vertexes[1] = point_O + Eigen::Vector3f(res, 0, 0);
          quad_mesh.back().vertexes[2] = point_O + Eigen::Vector3f(res, res, 0);
          quad_mesh.back().vertexes[3] = point_O + Eigen::Vector3f(0, res, 0);
          for (auto& v : quad_mesh.back().vertexes) {
              v = (T_KO * v.homogeneous()).template head<3>();
          }
      }
  }

  // Convert Mesh to triangle mesh
  auto mesh = se::quad_to_triangle_mesh(quad_mesh);
  constexpr int num_face_vertexes = 3;
  msg->points.reserve(num_face_vertexes * mesh.size());
  msg->colors.reserve(num_face_vertexes * mesh.size());
  for (const auto& face : mesh) {
    std_msgs::msg::ColorRGBA face_color;
    face_color.a = 1.0f;
    face_color.r = face.colour.face.value().r / 255.0f;
    face_color.g = face.colour.face.value().g / 255.0f;
    face_color.b = face.colour.face.value().b / 255.0f;
    for (size_t j = 0; j < num_face_vertexes; j++) {
      msg->points.emplace_back();
      const Eigen::Vector3f vertex_W = (T_WK_e * face.vertexes[j].homogeneous()).template head<3>();
      msg->points.back().x = vertex_W.x();
      msg->points.back().y = vertex_W.y();
      msg->points.back().z = vertex_W.z();
      msg->colors.push_back(face_color);
    }
  }
  pubSlice_->publish(*msg);
}

void Publisher::publishAlignmentPointsAsCallback(const okvis::Time& timestamp, const okvis::kinematics::Transformation& T_WS,
                                                 const std::vector<Eigen::Vector3f, Eigen::aligned_allocator<Eigen::Vector3f>>& alignPointCloud,
                                                 bool isMapFrame){

  // finally the landmarks
  pcl::PointCloud<pcl::PointXYZRGB> alignPoints; // Point cloud for matched points.
  alignPoints.reserve(alignPointCloud.size());

  rclcpp::Time t = toRosTime(timestamp); // Header timestamp.

  // transform points into custom world frame:
  /// \todo properly from ros params -- also landmark thresholds below
  for (const auto & pt : alignPointCloud) {

    alignPoints.push_back(pcl::PointXYZRGB());
    const Eigen::Vector3f point = T_WS.T3x4().cast<float>() * pt.homogeneous();
    alignPoints.back().x = point[0];
    alignPoints.back().y = point[1];
    alignPoints.back().z = point[2];
    if(isMapFrame){
      alignPoints.back().r = 255.0f;
      alignPoints.back().g = 140.0f;
      alignPoints.back().b = 0.0f;
    }
    else{
      alignPoints.back().r = 255.0f;
      alignPoints.back().g = 215.0f;
      alignPoints.back().b = 0.0f;
    }
  }
  alignPoints.header.frame_id = "world";

#if PCL_VERSION >= PCL_VERSION_CALC(1,7,0)
  std_msgs::msg::Header header;
  header.stamp = t;
  alignPoints.header.stamp = pcl_conversions::toPCL(header).stamp;
#else
  alignPoints.header.stamp=_t;
#endif

  // and now publish them:
  auto alignPointsMsg = std::make_shared<sensor_msgs::msg::PointCloud2>();
  pcl::toROSMsg(alignPoints, *alignPointsMsg);
  pubPointsAlignment_->publish(*alignPointsMsg);
}

void Publisher::publishMultisessionCallback(const okvis::Time& timestamp, const okvis::kinematics::Transformation& T_WprevScur,
                                            const std::vector<Eigen::Vector3f, Eigen::aligned_allocator<Eigen::Vector3f>>& src,
                                            const std::vector<Eigen::Vector3f, Eigen::aligned_allocator<Eigen::Vector3f>>& tgt) {
  // Publish the offline map only once.
  // Please note that this won't be rendered again with the up-to-date /tf in rviz,
  // since this was already published in the past.
  rclcpp::Time t = toRosTime(timestamp);
  if (!isMapPublished_ && tgt.size() > 0) {
    // Convert target pointcloud.
    pcl::PointCloud<pcl::PointXYZRGB> tgtCloud;
    tgtCloud.reserve(tgt.size());
    for (const auto& pt: tgt) {
      tgtCloud.push_back(pcl::PointXYZRGB());
      tgtCloud.back().x = pt[0];
      tgtCloud.back().y = pt[1];
      tgtCloud.back().z = pt[2];
      tgtCloud.back().r = 128;
      tgtCloud.back().g = 128;
      tgtCloud.back().b = 128;
    }
    tgtCloud.header.frame_id = "map";
    #if PCL_VERSION >= PCL_VERSION_CALC(1,7,0)
      std_msgs::msg::Header header;
      header.stamp = t;
      tgtCloud.header.stamp = pcl_conversions::toPCL(header).stamp;
    #else
      tgtCloud.header.stamp = t;
    #endif

    auto tgtCloudMsg = std::make_shared<sensor_msgs::msg::PointCloud2>();
    pcl::toROSMsg(tgtCloud, *tgtCloudMsg);
    pubMultisessionMap_->publish(*tgtCloudMsg);
    isMapPublished_ = true;
  }

  // Convert source pointcloud.
  static std::mt19937 colorGen(std::random_device{}());
  static std::uniform_int_distribution<int> colorDist(0,255);
  const uint8_t colorRed = colorDist(colorGen);
  const uint8_t colorGreen = colorDist(colorGen);
  const uint8_t colorBlue = colorDist(colorGen);
  const int downsampleRate = 20;
  size_t downsampler = 0;
  pcl::PointCloud<pcl::PointXYZRGB> srcCloud;
  srcCloud.reserve(src.size()/downsampleRate);
  for (const auto& pt: src) {
    // Do simple downsampling for visualization.
    downsampler++;
    if (downsampler % downsampleRate != 0) {
      continue;
    }
    srcCloud.push_back(pcl::PointXYZRGB());
    const Eigen::Vector3f point = T_WprevScur.T3x4().cast<float>() * pt.homogeneous();
    srcCloud.back().x = point[0];
    srcCloud.back().y = point[1];
    srcCloud.back().z = point[2];
    srcCloud.back().r = colorRed;
    srcCloud.back().g = colorGreen;
    srcCloud.back().b = colorBlue;
  }

  // Set the header.
  srcCloud.header.frame_id = "map";
  #if PCL_VERSION >= PCL_VERSION_CALC(1,7,0)
    std_msgs::msg::Header header;
    header.stamp = t;
    srcCloud.header.stamp = pcl_conversions::toPCL(header).stamp;
  #else
    srcCloud.header.stamp = t;
  #endif

  // and now publish them:
  auto srcCloudMsg = std::make_shared<sensor_msgs::msg::PointCloud2>();
  pcl::toROSMsg(srcCloud, *srcCloudMsg);
  pubMultisessionMatched_->publish(*srcCloudMsg);
}

void Publisher::publishRealTimePropagation(const okvis::Time& time, const Eigen::Vector3d& position, const Eigen::Quaterniond& orientation, 
                                           const Eigen::Vector3d& linear_velocity, const Eigen::Vector3d& angular_velocity)
{
  rclcpp::Time t = toRosTime(time);
  
  // publish odometry
  auto odometryMsg = std::make_shared<nav_msgs::msg::Odometry>();  // Odometry message.
  odometryMsg->header.frame_id = "world";
  odometryMsg->child_frame_id = "body";
  odometryMsg->header.stamp = t;

  odometryMsg->pose.pose.orientation.x = orientation.x();
  odometryMsg->pose.pose.orientation.y = orientation.y();
  odometryMsg->pose.pose.orientation.z = orientation.z();
  odometryMsg->pose.pose.orientation.w = orientation.w();

  odometryMsg->pose.pose.position.x = position[0];
  odometryMsg->pose.pose.position.y = position[1];
  odometryMsg->pose.pose.position.z = position[2];

  odometryMsg->twist.twist.linear.x = linear_velocity[0];
  odometryMsg->twist.twist.linear.y = linear_velocity[1];
  odometryMsg->twist.twist.linear.z = linear_velocity[2];

  odometryMsg->twist.twist.angular.x = angular_velocity[0];
  odometryMsg->twist.twist.angular.y = angular_velocity[1];
  odometryMsg->twist.twist.angular.z = angular_velocity[2];

  pubOdometry_->publish(*odometryMsg);
  lastOdom_ = *odometryMsg;

  // publish mesh
  meshMsg_->header.frame_id = "world";
  meshMsg_->header.stamp = t;
  //if ((node_->now() - t).seconds() > 10.0)
  //  meshMsg_->header.stamp = node_->now(); // hack for dataset processing
  meshMsg_->type = visualization_msgs::msg::Marker::MESH_RESOURCE;
  
  meshMsg_->pose.position.x = position[0];
  meshMsg_->pose.position.y = position[1];
  meshMsg_->pose.position.z = position[2];

  meshMsg_->pose.orientation.x = orientation.x();
  meshMsg_->pose.orientation.y = orientation.y();
  meshMsg_->pose.orientation.z = orientation.z();
  meshMsg_->pose.orientation.w = orientation.w();

  if(!meshMsg_->mesh_resource.empty())
    pubMesh_->publish(*meshMsg_);  //publish stamped mesh

}

}  // namespace okvis
