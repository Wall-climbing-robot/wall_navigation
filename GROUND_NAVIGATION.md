# 地面单目标导航 · 先转向再前进

使用 ROS 2 Humble。在 RViz 中给一次 Nav2 Goal，Theta* 负责路径规划。车头对准路线第一段后直行，在明显拐角前减速，停车后再转向。路线刷新时保留当前阶段，新障碍挡路时仍使用原目标重规划。单目标任务不调用横移脱困，失败后等待并最多重试 3 次。多目标任务和仿真沿用原先的行为树。

## 取代码和构建

在车载 ROS 工作空间内的仓库根目录执行以下命令。已有本地修改时先保留它们。假设工作空间为 `~/ros_ws` 且原有导航依赖已经装好。

```bash
git fetch origin
git switch feature/ground-turn-then-drive
source /opt/ros/humble/setup.bash
cd ~/ros_ws
colcon build --symlink-install --packages-select pb_omni_pid_pursuit_controller pb2025_nav_bringup
source install/setup.bash
```

以上两个包必须一起更新。仓库未附实车地图，请沿用已经建好的同名栅格地图和 PCD。启动方式不变，将 `YOUR_MAP` 换成地图名。

```bash
ros2 launch pb2025_nav_bringup rm_navigation_reality_launch.py world:=YOUR_MAP slam:=False use_robot_state_pub:=True
```

串口脚本仍须单独启动。先确认车上没有另一个写串口的进程。选择与实际固件匹配的格式，不能同时启动两份。由你们现有系统接收文本时，在仓库根目录执行 `python3 src/serial_bridge/serial_bridge.py`。若明确直连仓库中 `robot_control.ino` 的 `Serial` 二进制解码器，改用 `python3 src/serial_bridge/serial_bridge.py --ros-args -p wire_format:=binary`。可用 `-p serial_port:=/dev/ttyACM0` 指定实际端口。默认仍是文本，脚本不会自动试发不同协议。

在固定台架、轮子离地且能独立急停的条件下先核对正反转、左右轮、零速刹车与失联行为。确认无误后才在空旷地面限速验证。RViz 里先用 2D Pose Estimate 确认初始位置和朝向，再设置一次 Nav2 Goal。地面规划插件沿用 Theta* 并检查末段，补齐路径到原始目标。到达判定采用 8 cm 位置容差，不强求终点朝向。云端测试另外核对停车位置到原始目标的距离不超过 10 cm。

## 核心设置

在 [实车配置](pb2025_nav_bringup/config/reality/nav2_params.yaml) 里修改，重新构建并重启。配置值是测试起点，电机没有编码器，速度均为指令值。

| 设置 | 初值及含义 |
|---|---|
| `FollowPath.turn_then_drive` | 开启地面分段控制，沿用控制器插件。转向采用比例限速，直行按剩余距离减速，绕开原先 PID 的积分和微分历史。 |
| `turn_sign` | -1.0 保留旧车转向符号。若正角速度在实车上对应逆时针左转，应采用 +1.0。用车头与雷达坐标交叉核对，不能从仿真推出接线方向。 |
| `use_rotate_to_heading_treshold` / `turn_exit_angle` | 偏差超过约 5.7° 触发纠偏，对齐到约 1.4° 后停止转向。近处的小横向误差留有容差，避免原地来回摆动。 |
| `drive_stop_time` / `turn_stop_time` | 从控制器要求停车开始分别留 0.35 s 和 0.45 s，包含平滑器减速时间。按真实负载下的刹停距离与剩余转角标定。固定延时无法证明车已停稳。 |
| `v_linear_max` / `v_angular_max` | 0.30 m/s 和 1.0 rad/s。平滑器限制起步加速度，调高速度前还需复核停车间隔和避障距离。 |
| `corner_tolerance` / `lookahead_dist` | 0.06 m / 0.40 m。前瞻受当前拐点限制。 |
| `velocity_timeout` / 串口 `cmd_timeout` | 各为 0.20 s。前者监视控制器，后者监视平滑后的速度。串口还可写时，停发后补一帧零速。断线时仍须由实际下位机实现保护。 |

## 如何判断是否符合预期

- 同时观察 `/plan`、`/lookahead_point`、`/cmd_vel_controller` 和 `/cmd_vel`。原地转向只有角速度，直行只有前进速度，两者切换时有一段全零。若桥收到同时含前进和旋转的指令，会输出零速。本分支的串口脚本面向这种分段运动。
- 控制器检查地图中的车身圆盘、当前直行方向和近期路径。检查范围仍受定位、原有 19 cm 半径模型和雷达盲区影响。程序没有实测轮速，不能保证无碰撞，也未做墙面验证。
- [云端测试](https://github.com/Wall-climbing-robot/wall_navigation/actions/workflows/ground-navigation.yml) 使用托管 Linux 环境、Nav2 节点、虚拟底盘和合成占据地图。串口测试使用内存回环与固件解码函数。测试不连接硬件，也不会发布到用户的 ROS 网络。
- 需要退回原版本时，停止导航与串口，切换到 `fix/serial-bridge-nonblocking` 后重新构建上述两个包。
