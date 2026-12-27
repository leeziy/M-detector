#include <ros/ros.h>
#include <omp.h>
#include <mutex>
#include <math.h>
#include <thread>
#include <fstream>
#include <iostream>
#include <csignal>
#include <unistd.h>
#include <Python.h>
#include <ros/ros.h>
#include <Eigen/Core>
#include <types.h>
#include <m-detector/IncomingTracker.h>
#include <m-detector/EvasionPlanner.h>
#include <memory>
#include <m-detector/DynObjFilter.h>
#include <nav_msgs/Odometry.h>
#include <nav_msgs/Path.h>
#include <visualization_msgs/Marker.h>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/io/pcd_io.h>
#include <sensor_msgs/PointCloud2.h>
#include <tf/transform_datatypes.h>
#include <tf/transform_broadcaster.h>
#include <geometry_msgs/Vector3.h>
#include <pcl/filters/random_sample.h>
#include <Eigen/Eigen>
#include <eigen_conversions/eigen_msg.h>

#include <deque>

// #include "preprocess.h"

using namespace std;

shared_ptr<DynObjFilter> DynObjFilt(new DynObjFilter());


int     QUAD_LAYER_MAX  = 1;
int     occlude_windows = 3;
int     point_index = 0;
float   VER_RESOLUTION_MAX  = 0.01;
float   HOR_RESOLUTION_MAX  = 0.01;
float   angle_noise     = 0.001;
float   angle_occlude     = 0.02;
float   dyn_windows_dur = 0.5;
bool    dyn_filter_en = true, dyn_filter_dbg_en = true;
string  points_topic, odom_topic;
string  out_folder, out_folder_origin;

int     dataset = 0;
int     cur_frame = 0;

deque<nav_msgs::OdometryConstPtr> poses;
deque<sensor_msgs::PointCloud2ConstPtr> scans;
constexpr size_t queue_limit = 30;

ros::Publisher pub_pcl_dyn, pub_pcl_std, pub_track, pub_evade;
std::unique_ptr<m_detector::IncomingTracker> tracker;
std::unique_ptr<m_detector::EvasionPlanner> planner;

void OdomCallback(const nav_msgs::OdometryConstPtr& msg)
{
    poses.push_back(msg);
    if (poses.size() > queue_limit) poses.pop_front();
}

void PointsCallback(const sensor_msgs::PointCloud2ConstPtr& msg)
{
    scans.push_back(msg);
    if (scans.size() > queue_limit) scans.pop_front();
}

void TimerCallback(const ros::TimerEvent&)
{
    // FAST-LIO stamps both streams with the scan end time. Discard unmatched
    // samples instead of applying a later pose to an earlier cloud.
    while (!scans.empty() && !poses.empty())
    {
        const auto scan = scans.front();
        const auto odom = poses.front();
        if (scan->header.stamp < odom->header.stamp) { scans.pop_front(); continue; }
        if (odom->header.stamp < scan->header.stamp) { poses.pop_front(); continue; }
        poses.pop_front();
        scans.pop_front();

        const auto& pose = odom->pose.pose;
        const auto& q = pose.orientation;
        const auto& v = odom->twist.twist.linear;
        const V3D cur_pos(pose.position.x, pose.position.y, pose.position.z);
        const V3D body_velocity(v.x, v.y, v.z);
        const Eigen::Quaterniond rotation(q.w, q.x, q.y, q.z);
        if (!rotation.coeffs().allFinite() || rotation.squaredNorm() < 1e-12 ||
            !cur_pos.allFinite() || !body_velocity.allFinite()) continue;
        const M3D cur_rot = rotation.normalized().toRotationMatrix();
        const V3D velocity = cur_rot * body_velocity;
        auto header = odom->header;
        if (planner && (header.frame_id != "odom" || scan->header.frame_id != "base_link")) {
            ROS_WARN_THROTTLE(1., "Expected odom pose and base_link point cloud");
            continue;
        }
        header.frame_id = DynObjFilt->frame_id;
        PointCloudXYZI::Ptr cur_pc(new PointCloudXYZI);
        pcl::fromROSMsg(*scan, *cur_pc);
        string file_name = out_folder;
        stringstream ss;
        ss << setw(6) << setfill('0') << cur_frame ;
        file_name += ss.str(); 
        file_name.append(".label");
        string file_name_origin = out_folder_origin;
        stringstream sss;
        sss << setw(6) << setfill('0') << cur_frame ;
        file_name_origin += sss.str(); 
        file_name_origin.append(".label");

        if(file_name.length() > 15 || file_name_origin.length() > 15)
            DynObjFilt->set_path(file_name, file_name_origin);

        const double start = omp_get_wtime();
        DynObjFilt->filter(cur_pc, cur_rot, cur_pos, header.stamp.toSec());
        if (planner) planner->cacheStatic(DynObjFilt->laserCloudSteadObj, header.stamp);
        const double detected = omp_get_wtime();
        double tracked = detected, decided = detected;
        bool sent = false;
        if (tracker) {
            const auto track = tracker->update(*DynObjFilt->laserCloudDynObj_world, header,
                                               cur_pos, velocity);
            tracked = omp_get_wtime();
            if (planner) {
                const auto direction = planner->update(track, cur_pos, velocity);
                if (direction) {
                    pub_evade.publish(*direction);
                    sent = true;
                }
            }
            decided = omp_get_wtime();
            pub_track.publish(track);
        }
        // Keep point cloud conversion and navigation downsampling off the
        // current scan's evasion path. All work stays in this ROS callback.
        DynObjFilt->publish_dyn(pub_pcl_dyn, pub_pcl_std, header.stamp);
        ROS_DEBUG("scan=%.9f detect_ms=%.3f track_ms=%.3f decision_ms=%.3f "
                  "evade_sent=%d detect_to_evade_ms=%.3f",
                  header.stamp.toSec(), 1000 * (detected - start), 1000 * (tracked - detected),
                  1000 * (decided - tracked), int(sent), sent ? 1000 * (decided - start) : -1.);
        ++cur_frame;
        break;
    }
}

int main(int argc, char** argv)
{
    ros::init(argc, argv, "dynfilter_odom");
    ros::NodeHandle nh;
    nh.param<string>("dyn_obj/points_topic", points_topic, "");
    nh.param<string>("dyn_obj/odom_topic", odom_topic, "");
    nh.param<string>("dyn_obj/out_file", out_folder,"");
    nh.param<string>("dyn_obj/out_file_origin", out_folder_origin, "");

    DynObjFilt->init(nh);
    ros::NodeHandle incoming_nh("incoming_detector");
    if (incoming_nh.param("enabled", true))
    {
        tracker = std::make_unique<m_detector::IncomingTracker>(incoming_nh);
        pub_track = nh.advertise<m_detector::Track>("/m_detector/track", 30);
        ros::NodeHandle evasion_nh("evasion");
        if (evasion_nh.param("enabled", false) && DynObjFilt->frame_id == "odom") {
            planner = std::make_unique<m_detector::EvasionPlanner>(evasion_nh);
            pub_evade = nh.advertise<geometry_msgs::Vector3Stamped>("/m_detector/evade_direction", 1);
        }
    }
    pub_pcl_dyn = nh.advertise<sensor_msgs::PointCloud2>("/m_detector/point_out", 100000);
    // pub_pcl_dyn_extend = nh.advertise<sensor_msgs::PointCloud2>("/m_detector/frame_out", 10000);
    pub_pcl_std = nh.advertise<sensor_msgs::PointCloud2>("/m_detector/std_points", 100000);
    ros::Subscriber sub_pcl = nh.subscribe(points_topic, queue_limit, PointsCallback);
    ros::Subscriber sub_odom = nh.subscribe(odom_topic, queue_limit, OdomCallback);
    ros::Timer timer = nh.createTimer(ros::Duration(0.01), TimerCallback);

    ros::spin();
    return 0;
}
