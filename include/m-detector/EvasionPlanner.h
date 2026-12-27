#pragma once

#include <algorithm>
#include <cmath>
#include <optional>
#include <stdexcept>
#include <vector>
#include <Eigen/Core>
#include <geometry_msgs/Vector3Stamped.h>
#include <m_detector/Track.h>
#include <ros/ros.h>
#include <m-detector/StaticCloudWindow.h>

namespace m_detector {
class EvasionPlanner {
  using XY = Eigen::Vector2d;
  StaticCloudWindow history;
  std::vector<XY> directions;
  double distance, minimum, width, height, evade_weight, free_weight, rearm;
  std::optional<uint32_t> fired;
  std::optional<double> clear_since;
  double last_time = -1;

 public:
  explicit EvasionPlanner(const ros::NodeHandle& nh) {
    history.configure(nh.param("static_accu_frames", 5), 0.f);
    const double step = nh.param("angle_resolution", 5.);
    distance = nh.param("evaluation_distance", 3.);
    minimum = nh.param("min_clearance", 1.5);
    width = nh.param("corridor_half_width", .5);
    height = nh.param("corridor_half_height", .4);
    evade_weight = nh.param("weight_evade", .6);
    free_weight = nh.param("weight_free", .4);
    rearm = nh.param("rearm_time", .5);
    if (!(step >= .1 && step <= 90 && minimum > 0 && distance >= minimum &&
          width > 0 && height > 0 && rearm > 0 && evade_weight >= 0 && free_weight > 0) ||
        !std::isfinite(distance + width + height + rearm + evade_weight + free_weight))
      throw std::invalid_argument("Invalid evasion parameters");
    const int count = std::lround(360. / step);
    for (int i = 0; i < count; ++i) {
      const double a = 2. * M_PI * i / count;
      directions.emplace_back(std::cos(a), std::sin(a));
    }
  }

  void cacheStatic(const PointCloudXYZI::ConstPtr& cloud, const ros::Time& stamp) {
    history.push(cloud, stamp);
  }

  std::optional<geometry_msgs::Vector3Stamped> update(
      const Track& track, const Eigen::Vector3d& position,
      const Eigen::Vector3d& velocity) {
    const double t = track.header.stamp.toSec();
    if (t < last_time || !track.valid || (fired && *fired != track.id)) {
      fired.reset();
      clear_since.reset();
    }
    last_time = t;
    if (!track.valid) return std::nullopt;
    if (!track.alert) {
      if (!clear_since) clear_since = t;
      if (t - *clear_since >= rearm) fired.reset();
      return std::nullopt;
    }
    clear_since.reset();
    if (fired) return std::nullopt;

    XY approach(track.velocity.x - velocity.x(), track.velocity.y - velocity.y());
    if (!approach.allFinite()) return std::nullopt;
    const bool horizontal = approach.norm() > 1e-6;
    if (horizontal) approach.normalize();

    // Near-horizontal returns beyond the minimum range provide coverage evidence.
    // A lack of nearby obstacles alone does not establish visibility.
    const double slope = std::tan(5. * M_PI / 180.);
    double best_score = -1, best_clearance = 0;
    XY best = XY::Zero();
    for (const XY& d : directions) {
      double clearance = distance;
      bool observed = false;
      // Inspect raw static returns in place, without merging or voxelizing.
      for (const auto& cloud : history.frames()) {
        for (const auto& p : *cloud) {
          const double x = p.x - position.x(), y = p.y - position.y();
          const double z = std::abs(p.z - position.z());
          const double along = x * d.x() + y * d.y();
          if (!(along > 0)) continue;
          const double side = std::abs(x * d.y() - y * d.x());
          if (along >= minimum && side <= along * slope && z <= along * slope)
            observed = true;
          if (side <= width && z <= height) {
            clearance = std::min(clearance, along);
            if (clearance < minimum) break;
          }
        }
        if (clearance < minimum) break;
      }
      if (!observed || clearance < minimum) continue;
      const double lateral = horizontal ? 1. - std::abs(d.dot(approach)) : 0.;
      const double score = evade_weight * lateral + free_weight * clearance / distance;
      if (score > best_score + 1e-9 ||
          (std::abs(score - best_score) <= 1e-9 && clearance > best_clearance + 1e-9)) {
        best_score = score;
        best_clearance = clearance;
        best = d;
      }
    }
    if (best_score < 0) return std::nullopt;
    geometry_msgs::Vector3Stamped msg;
    msg.header = track.header;
    msg.vector.x = best.x();
    msg.vector.y = best.y();
    msg.vector.z = 0.;
    fired = track.id;
    return msg;
  }
};
}  // namespace m_detector
