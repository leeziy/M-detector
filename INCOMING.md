# MID360 来袭检测

ROS Noetic 下使用 FAST-LIO 提供的同时间戳 `/cloud_registered_body` 和 `/Odometry`。
MID360 使用 `base_link` 点云和 `odom` 位姿。将机体系线速度按姿态旋转到 ENU，
在 `odom` 中跟踪目标。来袭判定使用目标相对当前无人机的位置和速度。
启动时传入 `incoming:=false` 可关闭跟踪及方向决策，两个点云输出保留。

从工作区根目录编译并启动：

```bash
catkin_make --force-cmake -j3 dynfilter
source devel/setup.bash
roslaunch m_detector detector_mid360.launch rviz:=false
```

## MID360 输出话题

| 话题 | 消息类型 | 内容 |
|---|---|---|
| `/m_detector/point_out` | `sensor_msgs/PointCloud2` | 逐点检测得到的动态点，供可视化使用。跟踪器直接读取进程内点云 |
| `/m_detector/std_points` | `sensor_msgs/PointCloud2` | 导航静态点云，MID360 默认单帧、0.5 m 体素 |
| `/m_detector/track` | `m_detector/Track` | 单目标跟踪状态和告警 |
| `/m_detector/evade_direction` | `geometry_msgs/Vector3Stamped` | 闪避事件，方向为 odom ENU 水平单位向量 |

已停用帧级体素聚类及其对历史深度图的分类修正。跟踪器仍对动态点做欧式聚类。

## 单目标消息

运行 `rostopic echo /m_detector/track` 查看 `m_detector/Track`。旧订阅方需改用单条消息，重新编译并重启。
跟踪线程每消费一帧发布一次，直接读取消息字段。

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

- `cluster_radius=0.25` m 为三维欧式聚类的邻接距离。
  最小簇大小固定为 1，孤立回波也保留。每个簇只提供一次质心观测。
- 搜索时从两次非空观测中选择候选，两次间隔不超过 `timeout`。对每个当前簇，
  在 `gate` 内寻找上次最近的质心，用两次质心差分估算目标速度，再减去当前无人机速度计算径向接近速度。
  令 n 为当前簇点数，v 为接近速度（负值按 0 计），d 为质心到无人机的三维距离。
  选择等权评分 `n/(n+1) + v/(v+min_speed) + alert_distance/(alert_distance+d)` 最高的簇。
  点数反映回波数量，受距离和遮挡影响。
- 锁定后只维护一个六维匀速 Kalman 滤波，位置测量标准差 0.04 m，逐步随机加速度标准差
  2 m/s²。预测后在 `gate=0.65` m 内选最近的质心更新，超时后重新评分。
  累计 `min_hits=3` 次测量确认，最多外推发布 `coast=0.15` s，
  未命中超过 `timeout=0.45` s 后删除。时间回退、重复或坐标系变化时清空轨迹。
- `alert_distance=5.0` m 是滤波位置到无人机的三维距离上限，可通过启动参数
  `alert_distance:=5.0` 调整。范围外仍跟踪，范围内还需满足下列来袭条件。
- 令 r 为目标相对无人机的位置，v 为目标速度减去无人机速度。接近速度 -r·v/|r| 至少为
  `min_speed=0.5` m/s，最近点时间 t = -r·v/|v|² 在 (0, `horizon=3`] s 内，
  且 |r+vt| 不超过 `radius=0.5` m 时告警。最近点时间不等于进入保护球的时间。

## 分支与任务释放

切换分支后重新编译并按上面的命令启动。三个分支使用同一组输入和业务输出。

- `leeziy` 使用原有 10 ms Timer 串行处理。
- `leeziy_DedicatedThread` 在点云与里程计时间戳精确匹配后发布 filter 触发，分类结果就绪后发布 track 和 map 触发，跟踪结果就绪后发布 evade 触发。下游关闭时跳过相应触发。外部 scheduler 的 `~md_enabled` 必须保持关闭。
- `leeziy_ManualTrigger` 仅缓存就绪数据。启动业务节点后运行 `rosrun scheduler scheduler.py _md_enabled:=true`。该命令也会触发工作区其他任务，回放时隔离控制器。四个任务默认均为 20 Hz、相位 0，下游可能在下一周期才消费结果。

两个多线程分支使用 `md_ros` 主线程、共享默认队列的两个 `md_sub` 工作线程及以下四个独立队列。每个计算队列使用一个 AsyncSpinner 工作线程，订阅队列长度为 1 的 `std_msgs/Empty`。触发消息不带点云，计算线程通过只读指针共享同一帧。

| 线程 | 触发话题 | 业务输出 | SYS_kill 开始 / 结束 |
|---|---|---|---|
| md_filter | /md_filter_trigger | point_out | 0x111111b0 / 0x111111b1 |
| md_track | /md_track_trigger | track | 0x111111c0 / 0x111111c1 |
| md_evade | /md_evade_trigger | evade_direction | 0x111111d0 / 0x111111d1 |
| md_map | /md_map_trigger | std_points | 0x111111e0 / 0x111111e1 |

输入端各保留最多 30 条未配对消息。每条计算依赖边只保留一个待消费结果，新帧可覆盖旧帧。空触发直接返回，不重用旧结果。跟踪结果携带对应帧的原始静态点云、位姿和速度，闪避线程按实际消费的帧更新历史。过载可能跳过短暂告警。分类线程先交接结果再按需发布动态点云。导航线程独立处理静态点云，不保证跨话题发布顺序。

- 闪避缓存最近 5 帧静态点云的只读引用（`evasion/static_accu_frames=5`）。
  仅在有效告警且尚未发出方向时逐帧遍历原始静态点，不拼接、不做体素降采样。
- MID360 导航使用 `dyn_obj/laserCloudSteadObj_accu_limit=1`、`dyn_obj/voxel_filter_size=0.5` m。
  没有订阅者时跳过导航降采样与发布。其他雷达配置保留原默认值。
- EgoPlanner 的 `Lidar.launch` 默认接收 `/m_detector/std_points`，依赖 M-detector 和
  FAST-LIO 的机体系点云输出。可用 `roslaunch ego_planner Lidar.launch cloud_topic:=/cloud_registered`
  切回原输入。静态点云会排除被判为动态的点，未触发闪避的运动目标也可能被排除。

DEBUG 日志用帧号和扫描时间戳关联 `filter_ms`、`track_ms`、`evade_ms`、`map_ms`。标记覆盖取到数据后的处理及发布，空触发不打标记。内部触发发布耗时另记为 `*_trigger_ms`，其中计算线程内的发布已计入该线程总耗时。每条边按消费端记录 consumed、empty_trigger_count 和 overwritten_frame_count，后者不含 ROS 层丢弃的消息。仅当 `evade_sent=1` 时，`detect_to_evade_ms` 表示从分类开始到调用方向发布完成的单调时钟耗时，包含级间等待，不含输入排队和方向消息传输。

## 水平闪避决策

MID360 配置的 `evasion.enabled` 默认为 true。每次有效告警在水平面每 5° 采样一次。
在每个方向上检查半宽 0.5 m、上下各 0.4 m 的通道，以最近静态点的前向投影评价净空，
最多计 3 m。净空小于 1.5 m 或方向附近没有足够远的回波时排除该方向。
观测判据为前向投影至少 1.5 m，水平和垂直偏移分别不超过该投影乘以 tan(5°)。
回波仅代表局部观测，无法保证整个通道无障碍。

评分为 0.6 倍横向闪避得分（1 减去方向与水平相对速度单位向量的点积绝对值）
加 0.4 倍归一化净空。水平相对速度接近零时只按净空选取。平分优先更大净空，
再按从 ENU 正 X 轴逆时针的采样顺序选取。

仅在首次找到方向时发布一次，未找到则在后续告警帧重试。
目标失效、ID 改变或持续解除告警 0.5 s 后重新允许触发。该消息不锁存，
使用检测帧时间戳。方向接收端须与检测端共用 ROS 时钟。回放时隔离实际控制器。

## 历史静态评估

真值只用于评估。用 /Odometry_GT_ball 和 /Odometry_GT 的最近时间样本计算相对距离，
以距离突增超过 5 m 划分球体重置，排除首尾不完整段。
告警目标到无人机的距离与真值相差不超过 0.4 m 视为距离匹配。

以下为改用单目标聚类前的历史结果。旧版本回放共 1,724 帧。14 次完整来袭均至少有一次距离匹配告警。
首次告警真值距离均值 3.05 m，中位数 2.67 m，距下一次球体重置中位数 1.72 s。
270 帧告警均有距离匹配，其中 105 帧同时出现多条来袭轨迹。
匹配轨迹的速率绝对误差均值为 0.029 m/s。提前量按消息时间计算，未扣除实际处理延迟。
单球重复直冲场景无法验证复杂环境误报率。

## 改用实时自机状态前的历史回放结果

用 `2026-12-27-18-58-46.bag` 的原始点云和里程计回放 880 帧，每帧最多一条轨迹。
14 次完整接近均触发距离匹配告警。首次匹配告警真值距离中位数 4.78 m，
到下次重置的时间中位数 1.56 s。382 帧告警中有 20 帧距离不匹配，
评估脚本使用最近真值样本，
重置前可能匹配到下一轮真值，重置后短时外推也可能继续发布上一轮告警。
