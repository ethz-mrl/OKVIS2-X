#include <algorithm>
#include <array>
#include <chrono>
#include <cctype>
#include <cstdint>
#include <exception>
#include <cmath>
#include <cstdlib>
#include <limits>
#include <map>
#include <memory>
#include <functional>
#include <optional>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/path.hpp>
#include <okvis_msgs/msg/language_query.hpp>
#include <okvis_msgs/msg/submap_object_table.hpp>
#include <okvis_msgs/msg/submap_visual_mesh.hpp>
#include <okvis_msgs/srv/set_mesh_cutoff.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/color_rgba.hpp>
#include <std_srvs/srv/set_bool.hpp>
#include <visualization_msgs/msg/marker.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

/**
 * @brief Cache OKVIS submap meshes and republish RViz markers using the latest
 * pose graph alignment.
 *
 * The OKVIS node publishes each submap mesh once in its local keyframe frame.
 * This node keeps the unmodified mesh, listens to the pose graph, and republishes
 * MarkerArray updates whenever the mesh, pose, language coloring, or cutoff
 * changes. 
 *
 * Parameters:
 * - visual_mesh_topic: topic carrying okvis_msgs/SubmapVisualMesh from OKVIS.
 * - object_table_topic: semantic object descriptors keyed by submap/object id.
 * - language_query_topic: optional language query used for activation coloring.
 * - pose_graph_topic: nav_msgs/Path with latest keyframe poses in world frame.
 * - output_topic: MarkerArray topic consumed by RViz.
 * - republish_service: std_srvs/SetBool service name for manual full republish.
 * - mesh_cutoff_service: okvis_msgs/SetMeshCutoff service name for runtime
 *   cutoff updates. A changed cutoff triggers a full republish.
 * - mesh_cutoff_z: maximum allowed triangle vertex z in the current world frame.
 * - qos_depth: queue depth for mesh-related durable subscriptions and output.
 * - position_tolerance_m, orientation_tolerance_rad: pose-change thresholds
 *   used to avoid republishing on numerically insignificant pose graph updates.
 */
class SubmapMeshRepublisher : public rclcpp::Node
{
 public:
  SubmapMeshRepublisher()
      : rclcpp::Node("submap_mesh_republisher")
  {
    const std::string visualMeshTopic = declare_parameter<std::string>("visual_mesh_topic", "submap_visual_mesh");
    const std::string objectTableTopic = declare_parameter<std::string>("object_table_topic", "submap_object_table");
    const std::string languageQueryTopic =
        declare_parameter<std::string>("language_query_topic", "/language_processor/embedding");
    const std::string poseGraphTopic = declare_parameter<std::string>("pose_graph_topic", "pose_graph");
    const std::string outputTopic = declare_parameter<std::string>("output_topic", "okvis_submap_mesh");
    const std::string republishService = declare_parameter<std::string>("republish_service", "republish_submap_meshes");
    const std::string meshCutoffService =
        declare_parameter<std::string>("mesh_cutoff_service", "set_mesh_cutoff");
    const int qosDepth = declare_parameter<int>("qos_depth", 256);
    meshCutoffZ_ = declare_parameter<double>("mesh_cutoff_z", std::numeric_limits<double>::max());
    positionToleranceM_ = declare_parameter<double>("position_tolerance_m", 1.0e-4);
    orientationToleranceRad_ = declare_parameter<double>("orientation_tolerance_rad", 1.0e-4);

    auto outputQos = rclcpp::QoS(rclcpp::KeepLast(qosDepth));
    outputQos.reliable();
    auto durableSubmapQos = rclcpp::QoS(rclcpp::KeepLast(qosDepth));
    durableSubmapQos.reliable().transient_local();
    auto durablePoseGraphQos = rclcpp::QoS(rclcpp::KeepLast(1));
    durablePoseGraphQos.reliable().transient_local();
    publisher_ = create_publisher<visualization_msgs::msg::MarkerArray>(outputTopic, outputQos);
    visualMeshSubscription_ = create_subscription<okvis_msgs::msg::SubmapVisualMesh>(
        visualMeshTopic, durableSubmapQos,
        std::bind(&SubmapMeshRepublisher::visualMeshCallback, this, std::placeholders::_1));
    objectTableSubscription_ = create_subscription<okvis_msgs::msg::SubmapObjectTable>(
        objectTableTopic, durableSubmapQos,
        std::bind(&SubmapMeshRepublisher::objectTableCallback, this, std::placeholders::_1));
    languageQuerySubscription_ = create_subscription<okvis_msgs::msg::LanguageQuery>(
        languageQueryTopic, outputQos,
        std::bind(&SubmapMeshRepublisher::languageQueryCallback, this, std::placeholders::_1));
    poseGraphSubscription_ = create_subscription<nav_msgs::msg::Path>(
        poseGraphTopic, durablePoseGraphQos,
        std::bind(&SubmapMeshRepublisher::poseGraphCallback, this, std::placeholders::_1));
    republishService_ = create_service<std_srvs::srv::SetBool>(
        republishService,
        std::bind(
            &SubmapMeshRepublisher::republishServiceCallback,
            this,
            std::placeholders::_1,
            std::placeholders::_2));
    meshCutoffService_ = create_service<okvis_msgs::srv::SetMeshCutoff>(
        meshCutoffService,
        std::bind(
            &SubmapMeshRepublisher::meshCutoffServiceCallback,
            this,
            std::placeholders::_1,
            std::placeholders::_2));
  }

 private:
  using Marker = visualization_msgs::msg::Marker;
  using MarkerArray = visualization_msgs::msg::MarkerArray;
  using Path = nav_msgs::msg::Path;
  using PoseStamped = geometry_msgs::msg::PoseStamped;
  using Color = std_msgs::msg::ColorRGBA;
  using LanguageQuery = okvis_msgs::msg::LanguageQuery;
  using SubmapObjectTable = okvis_msgs::msg::SubmapObjectTable;
  using SubmapVisualMesh = okvis_msgs::msg::SubmapVisualMesh;
  using SetBool = std_srvs::srv::SetBool;
  using SetMeshCutoff = okvis_msgs::srv::SetMeshCutoff;
  static constexpr size_t kDescriptorCapacity = 768;

  struct DescriptorCache
  {
    std::array<float, kDescriptorCapacity> values{};
    size_t dimension = 0;
  };

  struct SemanticMesh
  {
    Marker marker;
    std::vector<uint32_t> triangleObjectIds;
  };

  struct PublishStats
  {
    size_t requestedSubmaps = 0;
    size_t republishedSubmaps = 0;
    size_t markerArrays = 0;
  };

  static const char* ordinalSuffix(const size_t value)
  {
    const size_t mod100 = value % 100;
    if (mod100 >= 11 && mod100 <= 13) {
      return "th";
    }

    switch (value % 10) {
      case 1:
        return "st";
      case 2:
        return "nd";
      case 3:
        return "rd";
      default:
        return "th";
    }
  }

  static std::optional<int32_t> toMarkerId(const uint64_t submapId)
  {
    if (submapId > static_cast<uint64_t>(std::numeric_limits<int32_t>::max())) {
      return std::nullopt;
    }
    return static_cast<int32_t>(submapId);
  }

  static std::optional<int32_t> parseKeyframeId(const std::string& frameId)
  {
    const auto firstDigit = frameId.find_first_of("0123456789");
    if (firstDigit == std::string::npos) {
      return std::nullopt;
    }
    const std::string idText = frameId.substr(firstDigit);
    if (!std::all_of(idText.begin(), idText.end(), [](const char c) {
          return std::isdigit(static_cast<unsigned char>(c));
        })) {
      return std::nullopt;
    }
    try {
      return static_cast<int32_t>(std::stoll(idText));
    } catch (const std::exception&) {
      return std::nullopt;
    }
  }

  void visualMeshCallback(const SubmapVisualMesh::SharedPtr msg)
  {
    const auto markerId = toMarkerId(msg->submap_id);
    if (!markerId.has_value()) {
      RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 5000,
          "Ignoring submap_visual_mesh with id outside visualization_msgs/Marker int32 range.");
      return;
    }

    Marker marker;
    marker.header = msg->header;
    marker.pose.orientation.w = 1.0;
    marker.ns = "submaps";
    marker.id = *markerId;
    marker.scale.x = 1.0;
    marker.scale.y = 1.0;
    marker.scale.z = 1.0;
    marker.color = defaultMeshColor();
    marker.lifetime = rclcpp::Duration(std::chrono::seconds(0));
    marker.type = Marker::TRIANGLE_LIST;
    marker.action = Marker::ADD;
    marker.points = msg->points;
    marker.colors = msg->vertex_colors;
    ensureVertexColors(marker);

    logReceivedVisualSubmap(*msg, *markerId);
    semanticMeshes_[*markerId] = SemanticMesh{std::move(marker), msg->triangle_object_ids};
    PublishStats stats;
    addPublishResult(stats, publishMesh(*markerId));
    logPublishStats("submap visual mesh update", stats);
  }

  void objectTableCallback(const SubmapObjectTable::SharedPtr msg)
  {
    const auto markerId = toMarkerId(msg->submap_id);
    if (!markerId.has_value()) {
      RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 5000,
          "Ignoring submap_object_table with id outside visualization_msgs/Marker int32 range.");
      return;
    }

    auto& descriptors = objectDescriptorsBySubmap_[*markerId];
    descriptors.clear();
    for (const auto& object : msg->objects) {
      DescriptorCache descriptor;
      descriptor.dimension = std::min({
          kDescriptorCapacity,
          static_cast<size_t>(object.descriptor_dim),
          object.descriptor.size()});
      for (size_t i = 0; i < descriptor.dimension; ++i) {
        descriptor.values[i] = object.descriptor[i];
      }
      descriptors[object.object_id] = descriptor;
    }

    if (currentRenderMode_ == LanguageQuery::RENDER_MODE_LANGUAGE_ACTIVATION) {
      PublishStats stats;
      addPublishResult(stats, publishMesh(*markerId));
      logPublishStats("object table language recolor", stats);
    }
  }

  void languageQueryCallback(const LanguageQuery::SharedPtr msg)
  {
    currentRenderMode_ = msg->render_mode;
    queryDescriptor_.dimension = std::min({
        kDescriptorCapacity,
        static_cast<size_t>(msg->descriptor_dim),
        msg->descriptor.size()});
    queryDescriptor_.values.fill(0.0f);
    for (size_t i = 0; i < queryDescriptor_.dimension; ++i) {
      queryDescriptor_.values[i] = msg->descriptor[i];
    }
    currentColormap_ = lowercase(msg->colormap);
    clampLow_ = msg->clamp_low;
    clampHigh_ = msg->clamp_high;
    if (!(clampHigh_ > clampLow_)) {
      clampLow_ = 0.1f;
      clampHigh_ = 0.5f;
    }
    enableShading_ = msg->enable_shading;

    PublishStats stats;
    for (const auto& meshEntry : semanticMeshes_) {
      addPublishResult(stats, publishMesh(meshEntry.first));
    }
    logPublishStats("language query update", stats);
  }

  void poseGraphCallback(const Path::SharedPtr msg)
  {
    poseGraphFrameId_ = msg->header.frame_id;
    std::vector<int32_t> changedIds;
    for (const auto& pose : msg->poses) {
      const auto keyframeId = parseKeyframeId(pose.header.frame_id);
      if (!keyframeId.has_value()) {
        continue;
      }
      const auto previousPose = posesByKeyframeId_.find(*keyframeId);
      if (previousPose == posesByKeyframeId_.end()
          || !posesEquivalent(previousPose->second, pose)) {
        changedIds.push_back(*keyframeId);
      }
      posesByKeyframeId_[*keyframeId] = pose;
    }
    PublishStats stats;
    for (const int32_t changedId : changedIds) {
      addPublishResult(stats, publishMesh(changedId));
    }
    if (!changedIds.empty()) {
      logPublishStats("pose graph update", stats);
    }
  }

  bool posesEquivalent(const PoseStamped& lhs, const PoseStamped& rhs) const
  {
    const double dx = lhs.pose.position.x - rhs.pose.position.x;
    const double dy = lhs.pose.position.y - rhs.pose.position.y;
    const double dz = lhs.pose.position.z - rhs.pose.position.z;
    const double positionDelta = std::sqrt(dx * dx + dy * dy + dz * dz);
    if (positionDelta > positionToleranceM_) {
      return false;
    }

    const double dot =
        lhs.pose.orientation.x * rhs.pose.orientation.x
        + lhs.pose.orientation.y * rhs.pose.orientation.y
        + lhs.pose.orientation.z * rhs.pose.orientation.z
        + lhs.pose.orientation.w * rhs.pose.orientation.w;
    const double clampedAbsDot = std::min(1.0, std::max(-1.0, std::abs(dot)));
    const double angleDelta = 2.0 * std::acos(clampedAbsDot);
    return angleDelta <= orientationToleranceRad_;
  }

  static std::string lowercase(std::string text)
  {
    std::transform(text.begin(), text.end(), text.begin(), [](const unsigned char c) {
      return static_cast<char>(std::tolower(c));
    });
    return text;
  }

  static Color defaultMeshColor()
  {
    Color color;
    color.r = 0.8f;
    color.g = 0.8f;
    color.b = 0.8f;
    color.a = 1.0f;
    return color;
  }

  static Color makeColor(const double r, const double g, const double b)
  {
    Color color;
    color.r = static_cast<float>(std::clamp(r, 0.0, 1.0));
    color.g = static_cast<float>(std::clamp(g, 0.0, 1.0));
    color.b = static_cast<float>(std::clamp(b, 0.0, 1.0));
    color.a = 1.0f;
    return color;
  }

  Color colormapColor(const double value) const
  {
    const double x = std::clamp(value, 0.0, 1.0);
    if (currentColormap_ == "gray" || currentColormap_ == "grey"
        || currentColormap_ == "grayscale") {
      return makeColor(x, x, x);
    }

    const auto jetChannel = [x](const double center) {
      return std::clamp(1.5 - std::abs(4.0 * x - center), 0.0, 1.0);
    };
    return makeColor(jetChannel(3.0), jetChannel(2.0), jetChannel(1.0));
  }

  static double normalizedDot(const DescriptorCache& lhs, const DescriptorCache& rhs)
  {
    const size_t dimension = std::min(lhs.dimension, rhs.dimension);
    if (dimension == 0) {
      return 0.0;
    }

    double dot = 0.0;
    double lhsNormSquared = 0.0;
    double rhsNormSquared = 0.0;
    for (size_t i = 0; i < dimension; ++i) {
      dot += static_cast<double>(lhs.values[i]) * rhs.values[i];
      lhsNormSquared += static_cast<double>(lhs.values[i]) * lhs.values[i];
      rhsNormSquared += static_cast<double>(rhs.values[i]) * rhs.values[i];
    }
    if (lhsNormSquared == 0.0 || rhsNormSquared == 0.0) {
      return 0.0;
    }
    return dot / (std::sqrt(lhsNormSquared) * std::sqrt(rhsNormSquared));
  }

  static void ensureVertexColors(Marker& marker)
  {
    if (marker.colors.size() == marker.points.size()) {
      return;
    }
    marker.colors.assign(marker.points.size(), marker.color);
  }

  Color applyShading(
      Color color,
      const geometry_msgs::msg::Point& a,
      const geometry_msgs::msg::Point& b,
      const geometry_msgs::msg::Point& c) const
  {
    if (!enableShading_) {
      return color;
    }

    const double ux = b.x - a.x;
    const double uy = b.y - a.y;
    const double uz = b.z - a.z;
    const double vx = c.x - a.x;
    const double vy = c.y - a.y;
    const double vz = c.z - a.z;
    double nx = uy * vz - uz * vy;
    double ny = uz * vx - ux * vz;
    double nz = ux * vy - uy * vx;
    const double normalNorm = std::sqrt(nx * nx + ny * ny + nz * nz);
    if (normalNorm == 0.0) {
      return color;
    }
    nx /= normalNorm;
    ny /= normalNorm;
    nz /= normalNorm;

    constexpr double lightNorm = 1.4142135623730951;
    const double lx = 0.0;
    const double ly = -1.0 / lightNorm;
    const double lz = -1.0 / lightNorm;
    const double diffuse = std::max(0.0, nx * lx + ny * ly + nz * lz);
    const double factor = 0.25 + 0.75 * diffuse;
    color.r = static_cast<float>(std::clamp(color.r * factor, 0.0, 1.0));
    color.g = static_cast<float>(std::clamp(color.g * factor, 0.0, 1.0));
    color.b = static_cast<float>(std::clamp(color.b * factor, 0.0, 1.0));
    return color;
  }

  void recolorByLanguage(
      const int32_t id,
      const std::vector<uint32_t>& triangleObjectIds,
      Marker& marker) const
  {
    ensureVertexColors(marker);
    if (queryDescriptor_.dimension == 0) {
      return;
    }

    const auto descriptorTableIt = objectDescriptorsBySubmap_.find(id);
    if (descriptorTableIt == objectDescriptorsBySubmap_.end()) {
      return;
    }

    const auto& descriptorTable = descriptorTableIt->second;
    const size_t triangleCount = std::min(
        triangleObjectIds.size(), marker.points.size() / 3);
    for (size_t triangleIdx = 0; triangleIdx < triangleCount; ++triangleIdx) {
      Color color = colormapColor(0.0);
      const auto descriptorIt =
          descriptorTable.find(triangleObjectIds[triangleIdx]);
      if (descriptorIt != descriptorTable.end()) {
        const double score = normalizedDot(queryDescriptor_, descriptorIt->second);
        const double scoreClamped = std::clamp(
            score, static_cast<double>(clampLow_), static_cast<double>(clampHigh_));
        const double scoreUnit =
            (scoreClamped - clampLow_) / (clampHigh_ - clampLow_);
        color = colormapColor(scoreUnit);
      }

      const size_t firstVertex = 3 * triangleIdx;
      color = applyShading(
          color,
          marker.points[firstVertex + 0],
          marker.points[firstVertex + 1],
          marker.points[firstVertex + 2]);
      marker.colors[firstVertex + 0] = color;
      marker.colors[firstVertex + 1] = color;
      marker.colors[firstVertex + 2] = color;
    }
  }

  bool applyLatestPose(Marker& marker) const
  {
    const auto poseIt = posesByKeyframeId_.find(marker.id);
    if (poseIt == posesByKeyframeId_.end()) {
      return false;
    }

    marker.header.frame_id = poseGraphFrameId_;
    marker.header.stamp = poseIt->second.header.stamp;
    marker.pose = poseIt->second.pose;
    return true;
  }

  static geometry_msgs::msg::Point transformPoint(
      const geometry_msgs::msg::Pose& pose,
      const geometry_msgs::msg::Point& point)
  {
    const double qx = pose.orientation.x;
    const double qy = pose.orientation.y;
    const double qz = pose.orientation.z;
    const double qw = pose.orientation.w;

    const double tx = 2.0 * (qy * point.z - qz * point.y);
    const double ty = 2.0 * (qz * point.x - qx * point.z);
    const double tz = 2.0 * (qx * point.y - qy * point.x);

    geometry_msgs::msg::Point transformed;
    transformed.x = point.x + qw * tx + (qy * tz - qz * ty) + pose.position.x;
    transformed.y = point.y + qw * ty + (qz * tx - qx * tz) + pose.position.y;
    transformed.z = point.z + qw * tz + (qx * ty - qy * tx) + pose.position.z;
    return transformed;
  }

  void applyMeshCutoff(Marker& marker, std::vector<uint32_t>& triangleObjectIds) const
  {
    if (marker.points.empty() || meshCutoffZ_ == std::numeric_limits<double>::max()) {
      return;
    }

    Marker filtered = marker;
    filtered.points.clear();
    filtered.colors.clear();
    std::vector<uint32_t> filteredTriangleObjectIds;
    filtered.points.reserve(marker.points.size());
    filtered.colors.reserve(marker.colors.size());
    filteredTriangleObjectIds.reserve(triangleObjectIds.size());

    const size_t triangleCount = marker.points.size() / 3;
    for (size_t triangleIdx = 0; triangleIdx < triangleCount; ++triangleIdx) {
      const size_t firstVertex = 3 * triangleIdx;
      const auto v0 = transformPoint(marker.pose, marker.points[firstVertex + 0]);
      const auto v1 = transformPoint(marker.pose, marker.points[firstVertex + 1]);
      const auto v2 = transformPoint(marker.pose, marker.points[firstVertex + 2]);
      const double triangleMaxWorldZ = std::max({v0.z, v1.z, v2.z});
      if (triangleMaxWorldZ > meshCutoffZ_) {
        continue;
      }

      filtered.points.push_back(marker.points[firstVertex + 0]);
      filtered.points.push_back(marker.points[firstVertex + 1]);
      filtered.points.push_back(marker.points[firstVertex + 2]);
      if (marker.colors.size() >= firstVertex + 3) {
        filtered.colors.push_back(marker.colors[firstVertex + 0]);
        filtered.colors.push_back(marker.colors[firstVertex + 1]);
        filtered.colors.push_back(marker.colors[firstVertex + 2]);
      }
      if (triangleIdx < triangleObjectIds.size()) {
        filteredTriangleObjectIds.push_back(triangleObjectIds[triangleIdx]);
      }
    }

    marker = std::move(filtered);
    triangleObjectIds = std::move(filteredTriangleObjectIds);
    ensureVertexColors(marker);
  }

  void publishMarker(Marker marker)
  {
    MarkerArray markerArray;
    markerArray.markers.reserve(1);
    markerArray.markers.push_back(std::move(marker));
    publisher_->publish(markerArray);
  }

  static void addPublishResult(PublishStats& stats, const size_t markerArrays)
  {
    ++stats.requestedSubmaps;
    stats.markerArrays += markerArrays;
    if (markerArrays > 0) {
      ++stats.republishedSubmaps;
    }
  }

  void logReceivedVisualSubmap(const SubmapVisualMesh& msg, const int32_t markerId)
  {
    ++receivedSubmapCount_;
    RCLCPP_INFO(
        get_logger(),
        "received %zu%s submap: source=submap_visual_mesh submap_id=%llu marker_id=%d "
        "frame='%s' stamp=%d.%09u points=%zu triangles=%zu vertex_colors=%zu "
        "triangle_object_ids=%zu pose_cached=%s",
        receivedSubmapCount_,
        ordinalSuffix(receivedSubmapCount_),
        static_cast<unsigned long long>(msg.submap_id),
        markerId,
        msg.header.frame_id.c_str(),
        msg.header.stamp.sec,
        msg.header.stamp.nanosec,
        msg.points.size(),
        msg.points.size() / 3,
        msg.vertex_colors.size(),
        msg.triangle_object_ids.size(),
        posesByKeyframeId_.count(markerId) > 0 ? "true" : "false");
  }

  void logPublishStats(const char* reason, const PublishStats& stats)
  {
    totalRepublishedSubmaps_ += stats.republishedSubmaps;
    RCLCPP_INFO(
        get_logger(),
        "%s: republished %zu/%zu submap(s) (%zu marker array publish(es)); "
        "total republished submaps=%zu cached_semantic_submaps=%zu cached_poses=%zu",
        reason,
        stats.republishedSubmaps,
        stats.requestedSubmaps,
        stats.markerArrays,
        totalRepublishedSubmaps_,
        semanticMeshes_.size(),
        posesByKeyframeId_.size());
  }

  size_t publishMesh(const int32_t id)
  {
    const auto semanticMeshIt = semanticMeshes_.find(id);
    if (semanticMeshIt == semanticMeshes_.end()) {
      return 0u;
    }

    Marker marker = semanticMeshIt->second.marker;
    if (!applyLatestPose(marker)) {
      return 0u;
    }

    ensureVertexColors(marker);
    std::vector<uint32_t> triangleObjectIds = semanticMeshIt->second.triangleObjectIds;
    applyMeshCutoff(marker, triangleObjectIds);
    if (currentRenderMode_ == LanguageQuery::RENDER_MODE_LANGUAGE_ACTIVATION) {
      recolorByLanguage(id, triangleObjectIds, marker);
    }
    publishMarker(std::move(marker));
    return 1u;
  }

  PublishStats publishAllMeshes()
  {
    std::set<int32_t> ids;
    for (const auto& meshEntry : semanticMeshes_) {
      ids.insert(meshEntry.first);
    }

    PublishStats stats;
    for (const int32_t id : ids) {
      addPublishResult(stats, publishMesh(id));
    }
    return stats;
  }

  void republishServiceCallback(
      const SetBool::Request::SharedPtr request,
      SetBool::Response::SharedPtr response)
  {
    if (!request->data) {
      response->success = true;
      response->message = "Republish request ignored because data=false.";
      return;
    }

    const PublishStats stats = publishAllMeshes();
    logPublishStats("manual republish service", stats);
    response->success = stats.republishedSubmaps > 0;
    response->message = "Republished " + std::to_string(stats.republishedSubmaps)
                        + "/" + std::to_string(stats.requestedSubmaps)
                        + " cached submap(s) via "
                        + std::to_string(stats.markerArrays)
                        + " marker array publish(es).";
  }

  void meshCutoffServiceCallback(
      const SetMeshCutoff::Request::SharedPtr request,
      SetMeshCutoff::Response::SharedPtr response)
  {
    if (!std::isfinite(request->mesh_cutoff_z)) {
      response->success = false;
      response->changed = false;
      response->message = "Rejected non-finite mesh_cutoff_z.";
      return;
    }

    if (std::abs(meshCutoffZ_ - request->mesh_cutoff_z) <= std::numeric_limits<double>::epsilon()) {
      response->success = true;
      response->changed = false;
      response->message = "Mesh cutoff unchanged.";
      return;
    }

    meshCutoffZ_ = request->mesh_cutoff_z;
    set_parameter(rclcpp::Parameter("mesh_cutoff_z", meshCutoffZ_));
    const PublishStats stats = publishAllMeshes();
    logPublishStats("mesh cutoff update service", stats);
    response->success = true;
    response->changed = true;
    response->message = "Updated mesh cutoff to " + std::to_string(meshCutoffZ_)
                        + " and republished " + std::to_string(stats.republishedSubmaps)
                        + "/" + std::to_string(stats.requestedSubmaps)
                        + " cached submap(s).";
  }

  std::map<int32_t, SemanticMesh> semanticMeshes_;
  std::map<int32_t, std::map<uint32_t, DescriptorCache>> objectDescriptorsBySubmap_;
  std::map<int32_t, PoseStamped> posesByKeyframeId_;
  std::string poseGraphFrameId_ = "world";
  std::string currentColormap_ = "jet";
  DescriptorCache queryDescriptor_;
  uint8_t currentRenderMode_ = LanguageQuery::RENDER_MODE_COLOR;
  float clampLow_ = 0.1f;
  float clampHigh_ = 0.5f;
  bool enableShading_ = false;
  double meshCutoffZ_ = std::numeric_limits<double>::max();
  double positionToleranceM_ = 1.0e-4;
  double orientationToleranceRad_ = 1.0e-4;
  size_t receivedSubmapCount_ = 0;
  size_t totalRepublishedSubmaps_ = 0;
  rclcpp::Subscription<SubmapVisualMesh>::SharedPtr visualMeshSubscription_;
  rclcpp::Subscription<SubmapObjectTable>::SharedPtr objectTableSubscription_;
  rclcpp::Subscription<LanguageQuery>::SharedPtr languageQuerySubscription_;
  rclcpp::Subscription<Path>::SharedPtr poseGraphSubscription_;
  rclcpp::Service<SetBool>::SharedPtr republishService_;
  rclcpp::Service<SetMeshCutoff>::SharedPtr meshCutoffService_;
  rclcpp::Publisher<MarkerArray>::SharedPtr publisher_;
};

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<SubmapMeshRepublisher>());
  rclcpp::shutdown();
  return 0;
}
