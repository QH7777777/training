# 自动巡逻节点运行说明（6.2）

作者：祁靖博（25307141）。Python / ROS 2 Humble，直接调用 `/navigate_to_pose` Action，按最终结果依次导航。

## 依赖

Ubuntu 22.04、ROS 2 Humble、Gazebo Classic、Nav2、TurtleBot3、RViz2；Python 系统依赖 `rclpy`、`nav2_msgs`、`geometry_msgs`、`action_msgs`、`lifecycle_msgs`、`tf2_ros`、`python3-yaml`。构建方式另需 `colcon` 和 `ament_python`。

若未安装，在终端执行：

```bash
sudo apt install ros-humble-navigation2 ros-humble-nav2-bringup \
  ros-humble-turtlebot3-gazebo ros-humble-gazebo-ros-pkgs \
  python3-yaml python3-colcon-common-extensions
```

以下所有命令均从仓库的 `04-nav2/` 目录执行。推荐使用未激活 Conda 的终端；提供的三个 shell 脚本会在子进程中选择系统 Python/ROS 环境，不改当前终端设置。

## 启动仿真与定位

终端1，启动一套仿真（已有仿真时不要重复启动）：

```bash
bash patrol_node/start_sim.sh params_file:="$PWD/config/nav2_base.yaml"
```

首次启动后，在 RViz 使用 **2D Pose Estimate**，在 Gazebo 机器人实际位置按住拖出朝向，确认 LaserScan 与地图墙体基本重合、Localization/Navigation 均 active。默认出生点约 `(-2.0, -0.5, 0)`。

仅针对本作业默认 `turtlebot3_world` 仿真，也可以在终端2执行：

```bash
bash patrol_node/initialize_sim.sh
```

该辅助脚本读取 Gazebo 的 `turtlebot3_waffle` 真值，并发布 `/initialpose`；只适用于地图与 Gazebo 世界坐标一致的这套演示，不能用于实车定位。

录屏时采用下列布局；`headless:=True` 仅隐藏 Gazebo 客户端，物理仿真仍在运行：

```bash
bash patrol_node/start_sim.sh headless:=True \
  params_file:="$PWD/config/nav2_base.yaml" \
  rviz_config_file:="$PWD/config/acceptance.rviz"
```

不要单独关闭由 launch 启动的 RViz：本示例会随 RViz 退出而关闭整套仿真。结束时在终端1按 Ctrl+C。

## 无需构建的启动方式

终端2依次运行，每次等上一条命令结束；保持同一仿真即可，无需重新初始化或复位机器人：

```bash
bash patrol_node/run.sh --config config/patrol_abc.yaml --log /tmp/patrol_abc.jsonl
bash patrol_node/run.sh --config config/patrol_modified.yaml --log /tmp/patrol_modified.jsonl
bash patrol_node/run.sh --config config/patrol_unreachable.yaml --log /tmp/patrol_unreachable.jsonl
```

第三条命令预期返回退出码 `1`，这是识别不可达点的验收结果。另开终端可查看 `ros2 lifecycle get /planner_server`、`ros2 action list -t`，须先 `source /opt/ros/humble/setup.bash`。

## 构建命令（标准 ROS 包，可选）

可直接运行上面的脚本，也可在未激活 Conda 的终端中构建：

```bash
source /opt/ros/humble/setup.bash
colcon --log-base /tmp/nav2_patrol_log build --base-paths patrol_node \
  --build-base /tmp/nav2_patrol_build --install-base /tmp/nav2_patrol_install
source /tmp/nav2_patrol_install/setup.bash
ros2 run patrol_node patrol --config "$PWD/config/patrol_abc.yaml" \
  --log /tmp/patrol_abc.jsonl
```

源码和点位配置分开放置；仓库不提交 `build/`、`install/`、`log/`、bag 或大型视频。

## 点位配置与使用方法

点位是 `map` 坐标系下的 `[x_m, y_m, yaw_rad]`，不是像素，也不是 Gazebo 窗口坐标。

```yaml
frame_id: map
server_timeout_sec: 60.0
# 每段的墙钟超时；暂停 Gazebo 也不会无限等待。
goal_timeout_sec: 120.0
cancel_timeout_sec: 15.0
waypoints:
  A: [-1.8, -0.5, 0.0]
  B: [-1.8, 0.5, 1.57]
  C: [-0.5, 1.8, 0.0]
  D: [0.5, 1.8, 0.0]
  OUTSIDE: [6.0, 0.0, 0.0]
route: [A, B, C]
```

`patrol_modified.yaml` 只修改 `route` 为 `[A, B, D, C]`，源码完全相同。可在 `waypoints` 中新增点并引用；启动时检查点名、坐标是否有限及超时是否为正数。取点方法：`ros2 topic echo /clicked_point`，在 RViz 使用 Publish Point。

节点始终设置 `use_sim_time=true`，先检查 AMCL、planner_server、controller_server、bt_navigator 均处于 active，并检查 `map→base_link` TF 和 Action 服务，再发送首个目标。

## 结果判定与失败处理策略

- `GOAL_SENT` 仅表示已请求导航。只有 `get_result_async()` 返回 `GoalStatus.STATUS_SUCCEEDED (4)` 才记为到达，并发送下一点。
- 最终状态 `6` 记为 `FAILED`，`5` 记为 `CANCELED`；目标拒绝为 `REJECTED`。任何失败都停止巡逻、退出码1，不发送下一点，不输出“全部成功”。选择停止而非跳过，便于暴露故障，避免遗漏巡逻点。
- 每段120秒墙钟超时后请求取消，等待取消响应和最终结果；不会无限重试。Ctrl+C / SIGTERM 同样取消当前任务，巡逻退出码2；取消无法确认时明确输出 `CANCEL_UNCONFIRMED`，停止发新目标，需查看 Nav2。
- 仅全部目标成功，才输出 `PATROL_SUCCEEDED`，退出码0。日志每行JSON含点名、最终状态、估计终点、到目标距离和耗时。
- “到达”按 Nav2 goal checker 的容差判定（本课默认 xy 0.25m、yaw 0.25rad），不是要求坐标精确相等。终点距离为 Action 返回后采样的TF，仅作辅助记录。

不可达测试使用 `(6.0,0.0)`：它位于封闭外墙之外，离这张静态地图任一可通行格的距离大于3m，超过题目要求0.6m以及默认规划终点容差0.5m。配置 `route: [A, OUTSIDE, C]` 应在 OUTSIDE 导航失败后停止；C 不应被发送。

## 补充的必做实验工具

`check_inflation.py` 用于B组核对全局膨胀半径及固定起终点规划；它会动态修改全局半径，命令见报告B节。`dynamic_obstacle_demo.py` 仅适用于本课默认仿真，在当前路径前方放箱并记录结果，实验结束后移除箱体：

```bash
source /opt/ros/humble/setup.bash
python3 patrol_node/dynamic_obstacle_demo.py --output /tmp/A_dynamic.json
```

这两个辅助脚本使用系统ROS环境，应在未激活Conda的终端运行；均不用于实车。

## 实测记录

三个正式验收场景对应 `../evidence/patrol_*.jsonl` 和终端文本，汇总见 `../report.md`。连续录屏见 [GitHub Release 附件](https://github.com/QH7777777/training/releases/tag/nav2-assignment-2026-12-05) 和 [报告录屏链接](../report.md#验收录屏)；视频不纳入 Git。

RViz 的 Navigation2 面板可能保留此前从 RViz 自身发出任务的状态；外部 Action 客户端的结果以本节点终端的 `SEGMENT_RESULT` 为准，尤其不能把面板旧的 reached 当成不可达点成功。
