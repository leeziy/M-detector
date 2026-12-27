# MID360 来袭检测

ROS Noetic 静态来袭检测。dynfilter 在帧级修正前直接使用世界坐标系动态点。
保护点必须与点云同坐标系，节点不做 TF 变换或自机运动补偿。
MID360 启动文件按录包设置保护点为 odom 下的 (0, 0, 2) m。可用 `center_z:=2.0` 调整高度，
跟踪默认开启。MID360 启动时传入 `incoming:=false` 仅关闭跟踪，点云继续发布。

从工作区根目录编译并启动：

```bash
catkin_make --force-cmake -j3 dynfilter
source devel/setup.bash
roslaunch m_detector detector_mid360.launch rviz:=false
```

## MID360 输出话题

| 话题 | 消息类型 | 内容 |
|---|---|---|
| `/m_detector/point_out` | `sensor_msgs/PointCloud2` | 逐点检测得到的动态点，供跟踪器使用 |
| `/m_detector/std_points` | `sensor_msgs/PointCloud2` | 有效静态点，默认累积 5 帧并按 0.1 m 体素降采样 |
| `/m_detector/track` | `m_detector/Track` | 单目标跟踪状态和告警 |

已停用帧级体素聚类及其对历史深度图的分类修正。跟踪器仍对动态点做欧式聚类。

## 单目标消息

运行 `rostopic echo /m_detector/track` 查看 `m_detector/Track`。旧订阅方需改用单条消息，重新编译并重启。
每个处理帧发布一次，直接读取消息字段。

| 字段 | 含义 |
|---|---|
| `header` | 本帧时间戳和输出坐标系 |
| `valid` | 已确认目标且仍在允许的预测时间内 |
| `alert` | 有效目标满足 5 m 距离和来袭判定条件 |
| `id` | 当前锁定目标编号 |
| `position`、`velocity` | 三维位置 (m) 和速度 (m/s) |
| `closing_speed` | 径向接近速度 (m/s)，正值表示接近 |
| `time_to_closest`、`miss_distance` | 预计到达最近点的时间 (s) 和最近距离 (m) |

`valid=false` 时 `alert=false`，目标字段清零。输入停发时无新输出，订阅方应检查时间戳。

## 算法和参数（/incoming_detector 命名空间）

- `center_x/y/z` 指定固定保护点。`cluster_radius=0.25` m 为三维欧式聚类的邻接距离。
  最小簇大小固定为 1，孤立回波也保留。每个簇只提供一次质心观测。
- 搜索时从两次非空观测中选择候选，两次间隔不超过 `timeout`。对每个当前簇，
  在 `gate` 内寻找上次最近的质心，用距离变化估算径向接近速度。
  令 n 为当前簇点数，v 为接近速度（负值按 0 计），d 为质心到保护点的三维距离。
  选择等权评分 `n/(n+1) + v/(v+min_speed) + alert_distance/(alert_distance+d)` 最高的簇。
  点数反映回波数量，受距离和遮挡影响。
- 锁定后只维护一个六维匀速 Kalman 滤波，位置测量标准差 0.04 m，逐步随机加速度标准差
  2 m/s²。预测后在 `gate=0.65` m 内选最近的质心更新，超时后重新评分。
  累计 `min_hits=3` 次测量确认，最多外推发布 `coast=0.15` s，
  未命中超过 `timeout=0.45` s 后删除。时间回退、重复或坐标系变化时清空轨迹。
- `alert_distance=5.0` m 是滤波位置到保护点的三维距离上限，可通过启动参数
  `alert_distance:=5.0` 调整。范围外仍跟踪，范围内还需满足下列来袭条件。
- 令 r 为目标相对保护点的位置，v 为估计速度。接近速度 -r·v/|r| 至少为
  `min_speed=0.5` m/s，最近点时间 t = -r·v/|v|² 在 (0, `horizon=3`] s 内，
  且 |r+vt| 不超过 `radius=0.5` m 时告警。最近点时间不等于进入保护球的时间。

## 静态复测

在独立 ROS master 上全新启动上述节点，避免同时接入其他传感器。另开终端从工作区根目录执行：

```bash
source devel/setup.bash
python3 src/M-detector/test/evaluate_incoming.py src/M-detector/2026-12-27-18-58-46.bag
```

脚本按时间戳配对 /cloud_registered_body 和 /Odometry，每帧等待一条 Track 消息。
合成运动测试可用 `catkin_make run_tests_m_detector_rostest_test_incoming.test` 运行。
真值只用于评估。用 /Odometry_GT_ball 和 /Odometry_GT 的最近时间样本计算相对距离，
以距离突增超过 5 m 划分球体重置，排除首尾不完整段。
告警目标到保护点的距离与真值相差不超过 0.4 m 视为距离匹配。

以下为改用单目标聚类前的历史结果。旧版本回放共 1,724 帧。14 次完整来袭均至少有一次距离匹配告警。
首次告警真值距离均值 3.05 m，中位数 2.67 m，距下一次球体重置中位数 1.72 s。
270 帧告警均有距离匹配，其中 105 帧同时出现多条来袭轨迹。
匹配轨迹的速率绝对误差均值为 0.029 m/s。提前量按消息时间计算，未扣除实际处理延迟。
单球重复直冲场景无法验证复杂环境误报率。

## 停用帧级聚类后的单目标回放结果

用 `2026-12-27-18-58-46.bag` 的原始点云和里程计回放 880 帧，每帧最多一条轨迹。
14 次完整接近均触发距离匹配告警。首次匹配告警真值距离中位数 4.78 m，
到下次重置的时间中位数 1.56 s。382 帧告警中有 20 帧距离不匹配，
评估脚本使用最近真值样本，
重置前可能匹配到下一轮真值，重置后短时外推也可能继续发布上一轮告警。
