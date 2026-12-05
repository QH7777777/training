# Nav2 作业报告

- 姓名：祁靖博
- 学号：25307141
- 完成的作业项：6.1 A、B、C、D；6.2 自动巡逻的三个验收场景。
- 环境：Ubuntu 22.04、ROS 2 Humble、Gazebo Classic、RViz2，TurtleBot3 waffle，`nav2_bringup/tb3_simulation_launch.py` 默认地图。
- 说明：AI 辅助整理报告、编程及在本机运行验证；本报告提交至个人 training Fork：QH7777777/training；连续录屏作为 GitHub Release 附件提供。

## A. 跑通导航与动态避障观察

### 基础导航（A1）

使用 **2D Pose Estimate** 设置机器人在地图中的位置和朝向，激光与墙体基本对齐后，通过 **Nav2 Goal** 发送目标。原图中地图、机器人和代价地图可见，Navigation、Localization 均为 active，Feedback 为 **reached**，剩余距离 0.00m；这是到达后的画面，全局路径在完成任务后可能被清除，导航中的路径另见 B 组补充截图和巡逻录屏。

![A1 基础导航到达](images/A1.png)

AMCL 需要初始位姿作为在已知地图上定位的先验，才能建立合理的 `map→odom` 变换。若位置或朝向设错，激光与地图错位，规划器获得的机器人起点也可能错误，因此应先定位、核对激光，再发目标。

### 动态放障（A2）

原图在 Gazebo 的原有圆柱间增加了方箱，箱体面对机器人的边缘被激光检测到；RViz 中对应位置出现新的扫描点和扩展的局部高代价区域。Local Costmap 根据近处扫描快速更新，控制器据此减速、停车或调整轨迹；本课 Global Costmap 同样启用了 obstacle_layer，所以在传感器覆盖和更新后也可标记新障碍，触发全局重规划，静态地图 `/map` 本身不会因为放箱而改写。

![A2 动态放置箱体](images/A2.png)

单张原图只记录一个时刻，不能单独证明完整绕行过程。为补足实际运动证据，另做了一次在导航过程中把 0.35×0.35×0.6m 箱体插入当前全局路径前方约1.2m的连续实验；实测结果、代价变化与录屏见下方补充记录。

补充实测：箱体中心约 `(-1.562, 0.493)m`；该格在放箱前 Global/Local 发布值均为39，放箱后均观测到99（这是 `OccupancyGrid` 发布值，不是原始0～255代价值）。机器人调整轨迹绕过箱体，约 **24.62秒**后返回 **SUCCEEDED(4)**，内部恢复次数为0；箱体在实验结束后移除。证据见 [原始结果](evidence/A_dynamic.json) 与 [补充连续录屏](https://github.com/QH7777777/training/releases/download/nav2-assignment-2026-12-05/A_dynamic.webm)。

![A2补充实测：RViz识别新增障碍](images/A_dynamic_result.png)

下图由实际订阅的 AMCL/TF 轨迹绘制，是数据图，不是 Gazebo/RViz 截图；插入后记录的机器人中心至箱体边界最小估计距离约0.55m，仅代表本次定位估计。

![A2实测轨迹与箱体](images/A_dynamic_trajectory.png)

## B. Costmap 膨胀半径对照实验

### 实验设置

两份配置分别为 [nav2_inflation_small.yaml](config/nav2_inflation_small.yaml) 和 [nav2_inflation_large.yaml](config/nav2_inflation_large.yaml)，只修改 **global_costmap → global_costmap → ros__parameters → inflation_layer → inflation_radius** 为0.35或0.85m。局部膨胀半径保持0.55m，`cost_scaling_factor=3.0`，`robot_radius=0.22m`，规划器均为 NavfnPlanner。

补充对照在同一仿真中、机器人保持静止时修改全局参数并回读验证，用 `ComputePathToPose(use_start=true)` 明确固定起点 `(-2.0,-0.5,0)`、终点 `(2.0,0.5,0)`，消除两次采样起点不同的影响。这里只计算路径，不发送移动指令；对应参数与完整路径保存于 `evidence/B_controlled_035.json` 和 `evidence/B_controlled_085.json`。

### 0.35 m

用户提供的原图，按原文件名保留：

![用户原图 B1 0.35](images/B1（0.35）.png)

原图未展开参数读数，色带表现与文件名标注有疑点；以下补充画面同时显示**实际参数回读**和 RViz 全局路径，作为参数归属的核验依据。

![回读验证 global 0.35 local 0.55](images/B_controlled_035.png)

### 0.85 m

用户提供的原图：

![用户原图 B1 0.85](images/B1（0.85）.png)

实际参数回读与 RViz 补充画面：

![回读验证 global 0.85 local 0.55](images/B_controlled_085.png)

### 对照现象与解释

半径从0.35增大到0.85m后，全局障碍周围的非零代价色带更宽，可通行区域内的代价分布发生变化；本次固定起终点补充测试也选择了不同的通道。宽阔区域、障碍远离原路径，或最优通道没有改变时，两条路径可能几乎重合；在狭窄通道或多条代价接近的候选通道中，增大半径更容易使路径远离障碍或改走另一条通道。膨胀半径是代价场的作用范围，并非把整个半径内都变成不可通行区，也不保证路径一定更长。

本次补充规划路径长度约 **5.179m（0.35）/4.729m（0.85）**，两次 ComputePathToPose 均返回状态4。另一次此前已完成的完整导航对照也均成功：

| 全局半径 | 全局参考路径长度 | 估计实际行驶距离 | 导航耗时 | 最终结果 |
| --- | ---: | ---: | ---: | --- |
| 0.35m | 5.891m | 4.388m | 20.81s | SUCCEEDED |
| 0.85m | 4.755m | 4.392m | 19.01s | SUCCEEDED |

原始参数及结果见 [small_result.json](evidence/small_result.json)、[large_result.json](evidence/large_result.json)、[metrics.json](evidence/metrics.json)。上表来自另一轮完整导航，不能与本轮补充规划的长度混用；单次耗时差不能作为普遍性能结论，实际运动还受局部代价地图、控制器及定位影响。

![此前完整导航的数据绘图，非原生RViz截图](images/ab_comparison.png)

补充规划复现命令（已启动、完成定位，未激活 Conda 的终端，目录为 `04-nav2/`）：

```bash
source /opt/ros/humble/setup.bash
python3 patrol_node/check_inflation.py 0.35 --output /tmp/B035.json
python3 patrol_node/check_inflation.py 0.85 --output /tmp/B085.json
```

此辅助程序只动态修改全局半径；实验结束可恢复默认值：

```bash
ros2 param set /global_costmap/global_costmap inflation_layer.inflation_radius 0.55
```

## C. 关键节点与接口状态验证

### 接口与 Lifecycle 状态截图（C1）

在导航过程中执行：

```bash
ros2 action list -t
ros2 lifecycle get /planner_server
```

![C1 Action列表与planner_server active](images/C1.png)

截图可见 `/navigate_to_pose [nav2_msgs/action/NavigateToPose]`、`/compute_path_to_pose [nav2_msgs/action/ComputePathToPose]`、`/follow_path [nav2_msgs/action/FollowPath]` 等，`/planner_server` 返回 **active [3]**。终端文字备份见 [C1终端输出.txt](evidence/C1终端输出.txt)。

### 简答

BT Navigator 通过 **Action** 组织规划与跟踪：`ComputePathToPose` 的结果路径先进入行为树黑板，再作为 `FollowPath` 的目标交给 Controller；`/plan` 主要是规划器发布给 RViz 可视化与调试的路径话题。`ros2 node list` 只能证明节点已存在，Lifecycle 节点仍可能为 unconfigured 或 inactive，只有进入 active 后才真正按生命周期约定提供导航工作，因此还需检查其状态。

## D. 故障排查与 RM 实车仓库初探

### 故障排查思路

选择场景：**地图可见，但激光与墙体严重错位、机器人位置乱跳**。

1. 先在 RViz 检查 Fixed Frame=`map`，同时显示 Map、LaserScan、RobotModel、TF；对照 Gazebo 确认机器人的大致位置和朝向，排除初始位姿设置错误。
2. 检查坐标链 `map→odom→base_link→base_scan` 是否连续，坐标是否在静止时异常跳变；核对发布来源，尤其避免两套 AMCL、里程计或重复仿真发布同一条 TF。
3. 检查时钟和数据：AMCL、RViz、Nav2 是否使用仿真时间，激光、里程计是否持续更新，消息时间是否一致；若所有几何关系稳定但整体位置偏移，再重新使用 2D Pose Estimate 定位。
4. 确认 AMCL 和导航节点 active、激光与墙体稳定重合后，再发送目标，不能仅凭能看到地图就认为定位完成。

用到的命令（持续输出命令可 Ctrl+C 结束）：

```bash
ros2 run tf2_ros tf2_echo map odom
ros2 run tf2_ros tf2_echo odom base_link
ros2 run tf2_ros tf2_echo base_link base_scan
ros2 topic hz /scan
ros2 topic hz /odom
ros2 topic info /tf -v
ros2 param get /amcl use_sim_time
ros2 param get /rviz2 use_sim_time
ros2 lifecycle get /amcl
ros2 lifecycle get /planner_server
```

`/tf` 有多个发布者本身正常；应核对是否存在同一变换边的冲突发布。若 `ros2 node list` 显示 RViz 使用别的节点名，`use_sim_time` 查询相应替换为该实际节点名。

### Nav2 配置路径与插件对照

查阅 [pb2025_sentry_nav](https://github.com/SMBU-PolarBear-Robotics-Team/pb2025_sentry_nav)，核验版本为提交 `e12f7ef88ba0b52f43150846466683448982c6e0`（本机读取时间2026-12-05）。

- 实车配置：[`pb2025_nav_bringup/config/reality/nav2_params.yaml`](https://github.com/SMBU-PolarBear-Robotics-Team/pb2025_sentry_nav/blob/e12f7ef88ba0b52f43150846466683448982c6e0/pb2025_nav_bringup/config/reality/nav2_params.yaml#L343)。
- 仿真配置：[`pb2025_nav_bringup/config/simulation/nav2_params.yaml`](https://github.com/SMBU-PolarBear-Robotics-Team/pb2025_sentry_nav/blob/e12f7ef88ba0b52f43150846466683448982c6e0/pb2025_nav_bringup/config/simulation/nav2_params.yaml#L339)，该版本的 Planner/Controller 类型与实车配置相同。

| 项目 | 本课默认配置 | 北极熊战队实车配置 |
| --- | --- | --- |
| Planner 插件ID | `GridBased` | `GridBased` |
| Planner 类型 | `nav2_navfn_planner/NavfnPlanner` | `nav2_theta_star_planner/ThetaStarPlanner` |
| Controller 插件ID | `FollowPath` | `FollowPath` |
| Controller 类型 | `dwb_core::DWBLocalPlanner` | `pb_omni_pid_pursuit_controller::OmniPidPursuitController` |

实际 YAML 对应段落（实车配置第343、353、502行附近）：

```yaml
controller_plugins: ["FollowPath"]
FollowPath:
  plugin: "pb_omni_pid_pursuit_controller::OmniPidPursuitController"
# ...
planner_plugins: ["GridBased"]
GridBased:
  plugin: "nav2_theta_star_planner/ThetaStarPlanner"
```

`GridBased`、`FollowPath` 是配置中的插件ID，不是算法类型名。该仓库将全局规划换成 ThetaStar，并使用适配全向底盘的自定义 PID 跟踪控制器；本课 TurtleBot3 使用 Navfn 和 DWB，两者不能直接照搬实车参数。

## 选做：自动巡逻节点（6.2）

源码：[patrol_node/patrol_node/patrol.py](patrol_node/patrol_node/patrol.py)；依赖、构建、启动及配置说明：[patrol_node/README.md](patrol_node/README.md)。所有巡逻运行均使用 `use_sim_time=true`。

### 失败处理策略

节点逐点发送 `/navigate_to_pose` Action，必须等待最终结果：状态4才算到达，状态6识别为失败，状态5识别为取消。选择“任一点失败立即停止，不跳过、不重试”，避免漏点后误报整轮成功；单段超过120秒请求取消，Ctrl+C 也会请求取消，确认结果后退出，取消未确认会明确告警并停止发送新目标。

### 三个场景的实测结果

| 场景 | 点位配置 | 实际结果 | 进程退出码 |
| --- | --- | --- | ---: |
| 正常巡逻 | [patrol_abc.yaml](config/patrol_abc.yaml)，A→B→C | A/B/C 均 `SUCCEEDED(4)`，最终 `PATROL_SUCCEEDED` | 0 |
| 修改点位 | [patrol_modified.yaml](config/patrol_modified.yaml)，A→B→D→C | 同一源码，四点均 `SUCCEEDED(4)` | 0 |
| 失败处理 | [patrol_unreachable.yaml](config/patrol_unreachable.yaml)，A→OUTSIDE→C | A成功，OUTSIDE返回 `FAILED(6)`，巡逻停止，**没有发送C，没有报全部成功** | 1 |

正常场景约14.66秒，修改配置场景约44.59秒，失败场景约40.70秒（含回到A和Nav2内部恢复过程）。正常场景中初始位置已在A的 xy 容差内，第一段会快速成功；B、C 段实际运动由连续录屏展示。到达以 Nav2 的 goal checker 容差为准，本课默认 xy 0.25m、yaw 0.25rad，不等于落在数学坐标的精确中心。

不可达点 `(6,0)` 位于封闭外墙外，距这张地图中任一已知可通行格超过3m，大于题目要求的0.6m以及默认终点容差0.5m。Nav2 曾进行清除代价地图、旋转等内部恢复，最终返回失败，程序停止在 OUTSIDE，未隐藏该失败。

额外取消测试：使用构建后的 ROS 包可执行程序运行巡逻，发送 SIGINT 后收到取消确认，Action 最终返回 `CANCELED(5)`，输出 `PATROL_CANCELED`，退出码2。见 [取消测试日志](evidence/patrol_cancel_terminal.txt)。

逐段原始记录：

- [正常巡逻终端](evidence/patrol_abc_terminal.txt) / [JSONL](evidence/patrol_abc.jsonl)
- [修改点位终端](evidence/patrol_modified_terminal.txt) / [JSONL](evidence/patrol_modified.jsonl)
- [失败处理终端](evidence/patrol_unreachable_terminal.txt) / [JSONL](evidence/patrol_unreachable.jsonl)

标准 `ament_python` 包已通过 `colcon build`；使用构建后的程序完成了上述取消测试。自动核验摘要见 [verification.json](evidence/verification.json)。

RViz 的 Navigation2 面板可能保留此前由 RViz 自身发出的任务状态；本节点从外部发送 Action，失败场景以终端中 OUTSIDE 对应的 `SEGMENT_RESULT: FAILED(6)` 为准，不能把面板旧的 reached 当作该不可达点到达。

### 验收录屏

每个场景单独连续录制，含所用配置、启动命令、RViz实际运动与最终终端结果，无剪辑。连续录屏作为 [GitHub Release 附件](https://github.com/QH7777777/training/releases/tag/nav2-assignment-2026-12-05) 提供，可直接下载访问，视频文件不纳入 Git：

- [正常巡逻](https://github.com/QH7777777/training/releases/download/nav2-assignment-2026-12-05/patrol_abc.webm)
- [修改点位](https://github.com/QH7777777/training/releases/download/nav2-assignment-2026-12-05/patrol_modified.webm)
- [失败处理](https://github.com/QH7777777/training/releases/download/nav2-assignment-2026-12-05/patrol_unreachable.webm)

![正常巡逻最终结果](images/patrol_abc_result.png)

![修改点位最终结果](images/patrol_modified_result.png)

![不可达目标失败结果](images/patrol_unreachable_result.png)
