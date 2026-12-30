#include <chrono>
#include <cstdint>
#include <deque>
#include <iomanip>
#include <memory>
#include <mutex>
#include <sstream>
#include <utility>
#include <pthread.h>
#include <sys/syscall.h>
#include <unistd.h>
#include <ros/ros.h>
#include <ros/callback_queue.h>
#include <std_msgs/Empty.h>
#include <nav_msgs/Odometry.h>
#include <pcl_conversions/pcl_conversions.h>
#include <m-detector/StaticCloudWindow.h>
#include <m-detector/IncomingTracker.h>
#include <m-detector/EvasionPlanner.h>
#include <m-detector/DynObjFilter.h>

namespace {
using Clock = std::chrono::steady_clock;
using CloudMsg = sensor_msgs::PointCloud2;
using Odom = nav_msgs::Odometry;
using Trigger = std_msgs::Empty;
constexpr size_t queue_limit = 30;

double elapsedMs(Clock::time_point start)
{
    return std::chrono::duration<double, std::milli>(Clock::now() - start).count();
}

struct InputFrame {
    CloudMsg::ConstPtr scan;
    Odom::ConstPtr odom;
    uint64_t id;
};

struct FilterFrame {
    uint64_t id;
    Clock::time_point start;
    std_msgs::Header header;
    V3D position, velocity;
    M3D rotation;
    PointCloudXYZI::ConstPtr dynamic_cloud, static_cloud;
};

struct TrackFrame {
    m_detector::Track track;
    std::shared_ptr<const FilterFrame> frame;
};

// Each edge has one consumer. A trigger consumes at most one pending frame.
// Release the replaced cloud after unlocking, even if this was its last owner.
template<class T>
class Latest {
    std::mutex mutex;
    std::shared_ptr<const T> pending;
    uint64_t overwritten = 0;
    // Only the single consumer for this edge updates these counters.
    uint64_t empty = 0, consumed = 0;
    Clock::time_point next_report{};

public:
    void put(std::shared_ptr<const T> value)
    {
        std::lock_guard<std::mutex> lock(mutex);
        if (pending) ++overwritten;
        pending.swap(value);
    }

    std::shared_ptr<const T> take(const char* name)
    {
        std::shared_ptr<const T> result;
        uint64_t dropped;
        {
            std::lock_guard<std::mutex> lock(mutex);
            result.swap(pending);
            dropped = overwritten;
        }
        if (result) ++consumed;
        else ++empty;
        const auto now = Clock::now();
        if (now >= next_report) {
            next_report = now + std::chrono::seconds(1);
            ROS_DEBUG("%s consumed=%lu empty_trigger_count=%lu overwritten_frame_count=%lu",
                      name, (unsigned long)consumed, (unsigned long)empty, (unsigned long)dropped);
        }
        return result;
    }
};

Latest<InputFrame> filter_input;
Latest<FilterFrame> track_input, map_input;
Latest<TrackFrame> evade_input;
std::mutex input_mutex;
std::deque<Odom::ConstPtr> poses;
std::deque<CloudMsg::ConstPtr> scans;

std::unique_ptr<DynObjFilter> detector;
std::unique_ptr<m_detector::IncomingTracker> tracker;
std::unique_ptr<m_detector::EvasionPlanner> planner;
m_detector::StaticCloudWindow navigation_cloud;
std::string out_folder, out_folder_origin;
ros::Publisher pub_dyn, pub_std, pub_track, pub_evade;
ros::Publisher trigger_filter, trigger_track, trigger_evade, trigger_map;
const Trigger::ConstPtr trigger_msg(new Trigger);

struct Trace {
    const int marker;
    const char* name;
    const uint64_t id;
    const ros::Time stamp;
    const Clock::time_point start = Clock::now();

    Trace(int marker, const char* name, uint64_t id, ros::Time stamp)
        : marker(marker), name(name), id(id), stamp(stamp)
    {
        syscall(SYS_kill, marker, 0);
    }

    ~Trace()
    {
        syscall(SYS_kill, marker + 1, 0);
        const double ms = elapsedMs(start);
        ROS_DEBUG("frame=%lu scan=%.9f %s_ms=%.3f", (unsigned long)id, stamp.toSec(), name, ms);
    }
};

// Both subscriptions serialize matching AND handoff so an older pair cannot
// replace a newer pair. Each arrival completes at most one pair.
bool TrySync()
{
    static uint64_t next_id = 0;
    while (!scans.empty() && !poses.empty()) {
        const auto& scan = scans.front();
        const auto& odom = poses.front();
        if (scan->header.stamp < odom->header.stamp) { scans.pop_front(); continue; }
        if (odom->header.stamp < scan->header.stamp) { poses.pop_front(); continue; }
        filter_input.put(std::make_shared<InputFrame>(InputFrame{scan, odom, next_id++}));
        scans.pop_front();
        poses.pop_front();
        return true;
    }
    return false;
}

template<class Msg>
void enqueue(std::deque<Msg>& queue, const Msg& msg)
{
    {
        std::lock_guard<std::mutex> lock(input_mutex);
        queue.push_back(msg);
        if (queue.size() > queue_limit) queue.pop_front();
        if (!TrySync()) return;
    }
    const auto start = Clock::now();
    trigger_filter.publish(trigger_msg);
    ROS_DEBUG("filter_trigger_ms=%.3f", elapsedMs(start));
}

void OdomCallback(const Odom::ConstPtr& msg) { enqueue(poses, msg); }
void PointsCallback(const CloudMsg::ConstPtr& msg) { enqueue(scans, msg); }

void publishCloud(const ros::Publisher& pub, const PointCloudXYZI& cloud,
                  const std_msgs::Header& header)
{
    CloudMsg msg;
    pcl::toROSMsg(cloud, msg);
    msg.header = header;
    pub.publish(msg);
}

void publishDynamic(const FilterFrame& frame)
{
    if (pub_dyn.getNumSubscribers())
        publishCloud(pub_dyn, *frame.dynamic_cloud, frame.header);
}

void publishNavigation(const FilterFrame& frame)
{
    navigation_cloud.push(frame.static_cloud, frame.header.stamp);
    if (pub_std.getNumSubscribers())
        publishCloud(pub_std, *navigation_cloud.build(), frame.header);
}

void FilterCallback(const Trigger::ConstPtr&)
{
    const auto input = filter_input.take("filter");
    if (!input) return;
    const auto& odom = *input->odom;
    Trace trace(0x111111b0, "filter", input->id, odom.header.stamp);
    const auto& pose = odom.pose.pose;
    const auto& q = pose.orientation;
    const auto& v = odom.twist.twist.linear;
    const V3D position(pose.position.x, pose.position.y, pose.position.z);
    const V3D body_velocity(v.x, v.y, v.z);
    const Eigen::Quaterniond rotation(q.w, q.x, q.y, q.z);
    if (!rotation.coeffs().allFinite() || rotation.squaredNorm() < 1e-12 ||
        !position.allFinite() || !body_velocity.allFinite()) return;
    if (planner && (odom.header.frame_id != "odom" || input->scan->header.frame_id != "base_link")) {
        ROS_WARN_THROTTLE(1., "Expected odom pose and base_link point cloud");
        return;
    }

    auto header = odom.header;
    header.frame_id = detector->frame_id;
    const M3D rot = rotation.normalized().toRotationMatrix();
    PointCloudXYZI::Ptr cloud(new PointCloudXYZI);
    pcl::fromROSMsg(*input->scan, *cloud);
    static uint64_t processed = 0;
    std::ostringstream label;
    label << std::setw(6) << std::setfill('0') << processed++ << ".label";
    const auto path = out_folder + label.str();
    const auto origin = out_folder_origin + label.str();
    if (path.size() > 15 || origin.size() > 15) detector->set_path(path, origin);

    detector->filter(cloud, rot, position, header.stamp.toSec());
    // filter() allocates fresh output clouds on each invocation.
    const auto frame = std::make_shared<const FilterFrame>(FilterFrame{
        input->id, trace.start, header, position, rot * body_velocity, rot,
        detector->laserCloudDynObj_world, detector->laserCloudSteadObj});
    if (tracker) track_input.put(frame);
    map_input.put(frame);
    const auto start = Clock::now();
    if (tracker) trigger_track.publish(trigger_msg);
    trigger_map.publish(trigger_msg);
    ROS_DEBUG("track_map_trigger_ms=%.3f", elapsedMs(start));
    publishDynamic(*frame);
}

void TrackCallback(const Trigger::ConstPtr&)
{
    if (!tracker) return;
    const auto frame = track_input.take("track");
    if (!frame) return;
    Trace trace(0x111111c0, "track", frame->id, frame->header.stamp);
    const auto track = tracker->update(*frame->dynamic_cloud, frame->header,
                                       frame->position, frame->velocity);
    if (planner) {
        evade_input.put(std::make_shared<TrackFrame>(TrackFrame{track, frame}));
        const auto start = Clock::now();
        trigger_evade.publish(trigger_msg);
        ROS_DEBUG("evade_trigger_ms=%.3f", elapsedMs(start));
    }
    pub_track.publish(track);
}

void EvadeCallback(const Trigger::ConstPtr&)
{
    if (!planner) return;
    const auto input = evade_input.take("evade");
    if (!input) return;
    const auto& frame = *input->frame;
    Trace trace(0x111111d0, "evade", frame.id, frame.header.stamp);
    planner->cacheStatic(frame.static_cloud, frame.header.stamp);
    const auto direction = planner->update(input->track, frame.position, frame.velocity);
    if (direction) pub_evade.publish(*direction);
    ROS_DEBUG("frame=%lu evade_sent=%d detect_to_evade_ms=%.3f", (unsigned long)frame.id,
              int(bool(direction)), direction ? elapsedMs(frame.start) : -1.);
}

void MapCallback(const Trigger::ConstPtr&)
{
    const auto frame = map_input.take("map");
    if (!frame) return;
    Trace trace(0x111111e0, "map", frame->id, frame->header.stamp);
    publishNavigation(*frame);
}

struct Worker {
    ros::CallbackQueue queue;
    ros::NodeHandle nh;
    ros::Subscriber sub;
    ros::AsyncSpinner spinner{1, &queue};

    Worker(const char* name, void (*callback)(const Trigger::ConstPtr&))
    {
        nh.setCallbackQueue(&queue);
        sub = nh.subscribe(std::string("/") + name + "_trigger", 1, callback,
                           ros::TransportHints().tcpNoDelay());
        pthread_setname_np(pthread_self(), name);
        spinner.start();
        pthread_setname_np(pthread_self(), "md_ros");
    }
};
} // namespace

int main(int argc, char** argv)
{
    pthread_setname_np(pthread_self(), "md_ros");
    ros::init(argc, argv, "dynfilter_odom");
    ros::NodeHandle nh;
    std::string points_topic, odom_topic;
    nh.param<std::string>("dyn_obj/points_topic", points_topic, "");
    nh.param<std::string>("dyn_obj/odom_topic", odom_topic, "");
    nh.param<std::string>("dyn_obj/out_file", out_folder, "");
    nh.param<std::string>("dyn_obj/out_file_origin", out_folder_origin, "");
    detector = std::make_unique<DynObjFilter>();
    detector->init(nh);
    navigation_cloud.configure(nh.param("dyn_obj/laserCloudSteadObj_accu_limit", 5),
                               nh.param("dyn_obj/voxel_filter_size", 0.1f));
    ros::NodeHandle incoming_nh("incoming_detector");
    if (incoming_nh.param("enabled", true)) {
        tracker = std::make_unique<m_detector::IncomingTracker>(incoming_nh);
        pub_track = nh.advertise<m_detector::Track>("/m_detector/track", 30);
        ros::NodeHandle evasion_nh("evasion");
        if (evasion_nh.param("enabled", false) && detector->frame_id == "odom") {
            planner = std::make_unique<m_detector::EvasionPlanner>(evasion_nh);
            pub_evade = nh.advertise<geometry_msgs::Vector3Stamped>("/m_detector/evade_direction", 1);
        }
    }
    pub_dyn = nh.advertise<CloudMsg>("/m_detector/point_out", 100000);
    pub_std = nh.advertise<CloudMsg>("/m_detector/std_points", 100000);

    md_parallel::warmup();
    Worker filter("md_filter", FilterCallback), track("md_track", TrackCallback);
    Worker evade("md_evade", EvadeCallback), map("md_map", MapCallback);
    trigger_filter = nh.advertise<Trigger>("/md_filter_trigger", 1);
    trigger_track = nh.advertise<Trigger>("/md_track_trigger", 1);
    trigger_evade = nh.advertise<Trigger>("/md_evade_trigger", 1);
    trigger_map = nh.advertise<Trigger>("/md_map_trigger", 1);

    auto sub_pcl = nh.subscribe(points_topic, queue_limit, PointsCallback);
    auto sub_odom = nh.subscribe(odom_topic, queue_limit, OdomCallback, ros::TransportHints().tcpNoDelay());
    pthread_setname_np(pthread_self(), "md_sub");
    ros::AsyncSpinner subscribers(2);
    subscribers.start();
    pthread_setname_np(pthread_self(), "md_ros");
    ros::waitForShutdown();
    subscribers.stop();
    filter.spinner.stop();
    track.spinner.stop();
    evade.spinner.stop();
    map.spinner.stop();
    return 0;
}
