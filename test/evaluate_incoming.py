"""Replay synchronized inputs into a freshly started MID360 dynfilter."""
from bisect import bisect_left
from math import dist, hypot
from queue import Queue
from statistics import mean, median
import sys
import time

import rosbag
import rospy
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2
from m_detector.msg import Track


def xyz(v):
    return v.x, v.y, v.z


def nearest(times, t):
    i = bisect_left(times, t)
    if i == len(times) or (i and t - times[i-1] < times[i] - t):
        return i - 1
    return i


def evaluate(source):
    with rosbag.Bag(source) as bag:
        ego = [(m.header.stamp.to_sec(), xyz(m.pose.pose.position))
               for _, m, _ in bag.read_messages('/Odometry_GT')]
        ego_times = [e[0] for e in ego]
        times, ranges, speeds, passes = [], [], [], []
        for _, m, _ in bag.read_messages('/Odometry_GT_ball'):
            t = m.header.stamp.to_sec()
            r = dist(xyz(m.pose.pose.position), ego[nearest(ego_times, t)][1])
            if ranges and r > ranges[-1] + 5:
                passes.append(t)
            times.append(t)
            ranges.append(r)
            speeds.append(hypot(*xyz(m.twist.twist.linear)))
        expected = bag.get_message_count('/cloud_registered_body')

    first, errors = {}, []
    frames = alerts = unmatched = 0
    alert_distance = rospy.get_param("/incoming_detector/alert_distance", 5.)
    with rosbag.Bag(source) as bag:
        poses = {m.header.stamp: m for _, m, _ in bag.read_messages('/Odometry')}
        for _, cloud, _ in bag.read_messages('/cloud_registered_body'):
            stamp = cloud.header.stamp
            odom.publish(poses[stamp])
            pub.publish(cloud)
            result = results.get(timeout=10)
            assert abs((result.header.stamp - stamp).to_sec()) < 1e-6
            assert result.header.frame_id == poses[stamp].header.frame_id
            assert result.valid or (not result.alert and result.id == 0)
            for topic, queue in clouds.items():
                cloud_header, count = queue.get(timeout=10)
                assert cloud_header.stamp == result.header.stamp, topic
                assert cloud_header.frame_id == result.header.frame_id, topic
                counts[topic] += count
            frames += 1
            if not result.alert:
                continue
            alerts += 1
            t = cloud.header.stamp.to_sec()
            i = nearest(times, t)
            run = bisect_left(passes, times[i] + 1e-6)
            r = dist(xyz(result.position), xyz(poses[stamp].pose.pose.position))
            assert r <= alert_distance + 1e-6
            if abs(r - ranges[i]) <= .4:
                errors.append(abs(hypot(*xyz(result.velocity)) - speeds[i]))
                first.setdefault(run, (ranges[i], passes[run] - t if run < len(passes) else None))
            else:
                unmatched += 1
    assert frames == expected
    assert "/m_detector/frame_out" not in dict(rospy.get_published_topics())
    assert all(counts.values()), counts
    print("cloud point counts", counts)
    print('frames', frames, 'alerts', alerts, 'unmatched frames', unmatched)
    complete = [first[k] for k in range(1, len(passes)) if k in first]
    print('complete passes detected', len(complete), '/', len(passes)-1)
    print('first detections (pass, GT range, seconds to reset)', first)
    if complete:
        print('mean range, lead', *map(mean, zip(*complete)))
        print('median range, lead', *map(median, zip(*complete)))
        print('speed MAE', mean(errors))
    assert complete and len(complete) == len(passes) - 1, 'missed a complete pass'


source, = sys.argv[1:]
rospy.init_node('evaluate_incoming')
results = Queue()
sub = rospy.Subscriber('/m_detector/track', Track, results.put)
clouds = {topic: Queue() for topic in ('point_out', 'std_points')}
counts = dict.fromkeys(clouds, 0)
cloud_subs = [
    rospy.Subscriber('/m_detector/' + topic, PointCloud2,
                     lambda msg, q=queue: q.put((msg.header, msg.width * msg.height)))
    for topic, queue in clouds.items()
]
odom = rospy.Publisher('/Odometry', Odometry, queue_size=10)
pub = rospy.Publisher('/cloud_registered_body', PointCloud2, queue_size=10)
deadline = time.monotonic() + 60
while not all(p.get_num_connections() for p in (pub, odom, sub, *cloud_subs)):
    if time.monotonic() > deadline:
        raise RuntimeError('Detector connection timeout')
    time.sleep(.05)
evaluate(source)
