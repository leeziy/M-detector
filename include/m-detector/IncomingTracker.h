#pragma once

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <optional>
#include <vector>
#include <Eigen/Dense>
#include <ros/ros.h>
#include <types.h>
#include <m_detector/Track.h>

namespace m_detector {
class IncomingTracker {
  using Point = Eigen::Vector3d;
  using Points = std::vector<Point>;
  using Matrix = Eigen::Matrix<double, 6, 6>;

  struct Filter {
    uint32_t id;
    double last_seen;
    int hits = 1;
    Eigen::Matrix<double, 6, 1> state;
    Matrix covariance = Matrix::Identity();

    Filter(uint32_t number, double t, const Point& p) : id(number), last_seen(t) {
      state << p, Point::Zero();
      covariance.diagonal().head<3>().setConstant(0.04 * 0.04);
      covariance.diagonal().tail<3>().setConstant(25.);
    }

    void predict(double dt) {
      Matrix f = Matrix::Identity();
      f.topRightCorner<3, 3>().diagonal().setConstant(dt);
      Eigen::Matrix<double, 6, 3> g;
      g << 0.5 * dt * dt * Eigen::Matrix3d::Identity(), dt * Eigen::Matrix3d::Identity();
      state = f * state;
      covariance = f * covariance * f.transpose() + 4.0 * g * g.transpose();
    }

    void correct(double t, const Point& p) {
      const Eigen::Matrix3d r = 0.04 * 0.04 * Eigen::Matrix3d::Identity();
      const Eigen::Matrix<double, 6, 3> gain = covariance.leftCols<3>() *
          (covariance.topLeftCorner<3, 3>() + r).inverse();
      const Point residual = p - state.head<3>();
      state += gain * residual;
      Matrix a = Matrix::Identity();
      a.leftCols<3>() -= gain;
      covariance = a * covariance * a.transpose() + gain * r * gain.transpose();
      last_seen = t;
      ++hits;
    }
  };

  struct Cluster {
    Point centroid;
    size_t count;
  };
  using Clusters = std::vector<Cluster>;

  std::optional<Filter> target;
  Clusters seeds;
  double seed_time = 0;
  uint32_t next_id = 1;
  double previous = -1;
  std::string frame;
  Point ego_position, ego_velocity;
  double gate, timeout, coast, min_speed, horizon, radius, cluster_radius, alert_distance;
  int min_hits;

  // Flood fill over Euclidean neighbors. A singleton is a valid observation.
  Clusters cluster(const Points& points) const {
    Clusters result;
    std::vector<bool> used(points.size());
    std::vector<size_t> queue;
    for (size_t i = 0; i < points.size(); ++i) {
      if (used[i]) continue;
      used[i] = true;
      queue.assign(1, i);
      Point sum = Point::Zero();
      for (size_t k = 0; k < queue.size(); ++k) {
        const Point& p = points[queue[k]];
        sum += p;
        for (size_t j = i + 1; j < points.size(); ++j) {
          if (!used[j] && (p - points[j]).squaredNorm() <= cluster_radius * cluster_radius) {
            used[j] = true;
            queue.push_back(j);
          }
        }
      }
      result.push_back({sum / double(queue.size()), queue.size()});
    }
    return result;
  }

  const Cluster* nearest(const Clusters& observations, const Point& p) const {
    const Cluster* best = nullptr;
    double limit = gate * gate;
    for (const auto& c : observations) {
      const double d = (c.centroid - p).squaredNorm();
      if (d <= limit) {
        limit = d;
        best = &c;
      }
    }
    return best;
  }

  void acquire(const Clusters& observations, double t) {
    if (observations.empty()) return;
    if (t - seed_time > timeout) seeds.clear();
    const Cluster *first = nullptr, *second = nullptr;
    double best_score = -1;
    for (const auto& c : observations) {
      const auto* prior = nearest(seeds, c.centroid);
      if (!prior) continue;
      const Point offset = c.centroid - ego_position;
      const Point relative = (c.centroid - prior->centroid) / (t - seed_time) - ego_velocity;
      const double range = offset.norm();
      const double closing = std::max(0., -offset.dot(relative) / std::max(1e-9, range));
      // Equal bounded contributions from return count, closing speed and proximity.
      const double score = c.count / (c.count + 1.) + closing / (closing + min_speed) +
                           alert_distance / (alert_distance + range);
      if (score > best_score) {
        best_score = score;
        first = prior;
        second = &c;
      }
    }
    if (!first) {
      seeds = observations;
      seed_time = t;
      return;
    }
    target.emplace(next_id++, seed_time, first->centroid);
    target->predict(t - seed_time);
    target->correct(t, second->centroid);
    seeds.clear();
  }

  void associate(const Clusters& observations, double t) {
    if (target && t - target->last_seen > timeout) target.reset();
    if (!target) {
      acquire(observations, t);
      return;
    }
    target->predict(t - previous);
    if (const auto* match = nearest(observations, target->state.head<3>()))
      target->correct(t, match->centroid);
  }

  void describe(const Filter& f, Track& m) const {
    m.valid = true;
    m.id = f.id;
    const Point p = f.state.head<3>(), v = f.state.tail<3>(), r = p - ego_position;
    const Point relative = v - ego_velocity;
    m.position.x = p.x();
    m.position.y = p.y();
    m.position.z = p.z();
    m.velocity.x = v.x();
    m.velocity.y = v.y();
    m.velocity.z = v.z();
    m.closing_speed = -r.dot(relative) / std::max(1e-9, r.norm());
    m.time_to_closest = std::max(0., -r.dot(relative) / std::max(1e-9, relative.squaredNorm()));
    m.miss_distance = (r + m.time_to_closest * relative).norm();
    m.alert = r.norm() <= alert_distance && m.closing_speed >= min_speed &&
                 m.time_to_closest > 0 &&
                 m.time_to_closest <= horizon && m.miss_distance <= radius;
  }

 public:
  explicit IncomingTracker(const ros::NodeHandle& nh) {
    gate = nh.param("gate", 0.65);
    timeout = nh.param("timeout", 0.45);
    coast = nh.param("coast", 0.15);
    min_hits = nh.param("min_hits", 3);
    min_speed = nh.param("min_speed", 0.5);
    horizon = nh.param("horizon", 3.);
    radius = nh.param("radius", 0.5);
    cluster_radius = nh.param("cluster_radius", 0.25);
    alert_distance = nh.param("alert_distance", 5.);
    if (!std::isfinite(cluster_radius) || cluster_radius <= 0 ||
        !std::isfinite(alert_distance) || alert_distance <= 0 || gate <= 0 || timeout <= 0 ||
        coast < 0 || coast > timeout || min_hits < 2 || min_speed <= 0 ||
        horizon <= 0 || radius <= 0) throw std::invalid_argument("Invalid tracker parameters");
  }

  Track update(const PointCloudXYZI& cloud, const std_msgs::Header& header,
               const Point& position, const Point& velocity) {
    ego_position = position;
    ego_velocity = velocity;
    const double t = header.stamp.toSec();
    if (t <= previous || frame != header.frame_id) {
      target.reset();
      seeds.clear();
      frame = header.frame_id;
    }
    Points points;
    points.reserve(cloud.size());
    for (const auto& raw : cloud) {
      const Point p(raw.x, raw.y, raw.z);
      if (p.allFinite()) points.push_back(p);
    }
    associate(cluster(points), t);
    previous = t;
    Track output;
    output.header = header;
    if (target && target->hits >= min_hits && t - target->last_seen <= coast) {
      describe(*target, output);
    }
    return output;
  }
};
}  // namespace m_detector
