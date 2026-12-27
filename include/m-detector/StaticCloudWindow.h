#pragma once

#include <cmath>
#include <deque>
#include <stdexcept>
#include <pcl/filters/voxel_grid.h>
#include <ros/time.h>
#include <types.h>

namespace m_detector {
// Each frame owns its cloud. Retain only immutable references until a consumer
// needs the combined geometry, and skip concatenation for a single scan.
class StaticCloudWindow {
  std::deque<PointCloudXYZI::ConstPtr> frames_;
  ros::Time last_stamp_;
  size_t limit_ = 1;
  float leaf_ = 0;

 public:
  void configure(int count, float leaf) {
    if (count < 1 || !std::isfinite(leaf) || leaf < 0)
      throw std::invalid_argument("Invalid static cloud window or voxel size");
    limit_ = count;
    leaf_ = leaf;
    frames_.clear();
  }

  void push(const PointCloudXYZI::ConstPtr& cloud, const ros::Time& stamp) {
    if (stamp <= last_stamp_) frames_.clear();
    last_stamp_ = stamp;
    frames_.push_back(cloud);
    if (frames_.size() > limit_) frames_.pop_front();
  }

  const std::deque<PointCloudXYZI::ConstPtr>& frames() const { return frames_; }

  PointCloudXYZI::ConstPtr build() const {
    if (frames_.empty()) return {};
    PointCloudXYZI::ConstPtr input = frames_.back();
    if (frames_.size() > 1) {
      PointCloudXYZI::Ptr merged(new PointCloudXYZI);
      size_t count = 0;
      for (const auto& frame : frames_) count += frame->size();
      merged->reserve(count);
      for (const auto& frame : frames_) *merged += *frame;
      input = merged;
    }
    if (leaf_ == 0 || input->empty()) return input;
    pcl::VoxelGrid<PointType> grid;
    grid.setLeafSize(leaf_, leaf_, leaf_);
    grid.setInputCloud(input);
    PointCloudXYZI::Ptr output(new PointCloudXYZI);
    grid.filter(*output);
    return output;
  }
};
}  // namespace m_detector
