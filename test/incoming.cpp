#include <gtest/gtest.h>
#include <tuple>
#include <m-detector/IncomingTracker.h>

namespace {
PointType point(float x, float y) {
  PointType p;
  p.x = x;
  p.y = y;
  p.z = 0;
  return p;
}

TEST(IncomingTracker, MotionAndExpiry) {
  ros::NodeHandle nh("~");
  std_msgs::Header header;
  header.frame_id = "odom";
  for (const auto& scenario : std::vector<std::tuple<float, float, bool>>{
           {0, 0, false}, {1, 0, false}, {-1, 1, false}, {-1, 0, true}}) {
    auto [speed, offset, incoming] = scenario;
    m_detector::IncomingTracker tracker(nh);
    for (int i = 0; i <= 10; ++i) {
      PointCloudXYZI cloud;
      cloud.push_back(point(2 + speed * i * 0.1, offset));
      header.stamp.fromSec(1 + i * 0.1);
      auto output = tracker.update(cloud, header, V3D::Zero(), V3D::Zero());
      EXPECT_EQ(bool(output.alert), incoming && i >= 2);
      EXPECT_EQ(bool(output.valid), i >= 2);
      EXPECT_EQ(output.header.stamp, header.stamp);
      EXPECT_EQ(output.header.frame_id, header.frame_id);
    }
    header.stamp.fromSec(3);
    auto lost = tracker.update(PointCloudXYZI(), header, V3D::Zero(), V3D::Zero());
    EXPECT_FALSE(lost.valid);
    EXPECT_FALSE(lost.alert);
    EXPECT_EQ(lost.id, 0u);
    EXPECT_EQ(lost.header.stamp, header.stamp);
  }
}

TEST(IncomingTracker, OneCentroidAndRewind) {
  ros::NodeHandle nh("~");
  m_detector::IncomingTracker tracker(nh);
  std_msgs::Header header;
  m_detector::Track output;
  PointCloudXYZI cloud;
  for (int i = 0; i < 6; ++i) {
    cloud.clear();
    for (float x : {2.f, -2.f})
      for (float y : {0.f, 0.01f})
        cloud.push_back(point(x - i * 0.1f, y));
    header.stamp.fromSec(4 + i * 0.1);
    output = tracker.update(cloud, header, V3D::Zero(), V3D::Zero());
  }
  ASSERT_TRUE(output.valid);
  EXPECT_TRUE(output.alert);
  EXPECT_NEAR(output.position.y, 0.005, 1e-5);
  header.stamp.fromSec(1);
  EXPECT_FALSE(tracker.update(cloud, header, V3D::Zero(), V3D::Zero()).valid);
}

TEST(IncomingTracker, RankThenLockAndReacquire) {
  ros::NodeHandle nh("~");
  std_msgs::Header header;
  for (int criterion = 0; criterion < 3; ++criterion) {
    m_detector::IncomingTracker tracker(nh);
    uint32_t id = 0;
    for (int i = 0; i < 7; ++i) {
      PointCloudXYZI cloud;
      float x = 3.f - i * 0.1f;
      cloud.push_back(point(x, 0));
      if (criterion == 0) cloud.push_back(point(x, 0.1f));
      float other = (criterion == 2 ? 4.f : 3.f) - i * (criterion == 1 ? .05f : .1f);
      cloud.push_back(point(-other, 0));
      if (i >= 3)
        for (int j = 0; j < 10; ++j) cloud.push_back(point(-1, j * .01f));
      header.stamp.fromSec(1 + i * .1);
      auto result = tracker.update(cloud, header, V3D::Zero(), V3D::Zero());
      if (i < 2) continue;
      ASSERT_TRUE(result.valid);
      EXPECT_GT(result.position.x, 0);
      if (!id) id = result.id;
      EXPECT_EQ(id, result.id);
    }
    for (int i = 0; i < 3; ++i) {
      PointCloudXYZI cloud;
      cloud.push_back(point(-2 + .1f * i, 0));
      header.stamp.fromSec(2.2 + i * .1);
      auto result = tracker.update(cloud, header, V3D::Zero(), V3D::Zero());
      if (i == 2) {
        ASSERT_TRUE(result.valid);
        EXPECT_NE(id, result.id);
        EXPECT_LT(result.position.x, 0);
      }
    }
  }
}

TEST(IncomingTracker, FiveMeterAlertAndTransitiveClustering) {
  ros::NodeHandle nh("~");
  m_detector::IncomingTracker tracker(nh);
  std_msgs::Header header;
  for (int i = 0; i < 9; ++i) {
    PointCloudXYZI cloud;
    for (float y : {-.2f, .2f, 0.f}) cloud.push_back(point(6.1f - .2f * i, y));
    header.stamp.fromSec(1 + i * .1);
    auto result = tracker.update(cloud, header, V3D::Zero(), V3D::Zero());
    if (i < 2) continue;
    ASSERT_TRUE(result.valid);
    EXPECT_NEAR(result.position.y, 0, 1e-6);
    EXPECT_EQ(bool(result.alert), i >= 6);
  }
}
}  // namespace

int main(int argc, char** argv) {
  ros::init(argc, argv, "test_incoming");
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
