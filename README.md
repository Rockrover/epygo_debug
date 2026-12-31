# EPYGO 运动调试

在本机桌面运行以下命令即可打开窗口，支持 ROS Noetic。界面只管理观测、录制和回放。起身、行走、收步仍用原来的启动脚本和遥控器。

```bash
~/quadruped_dev/legged_ws/src/epygo_debug/debug.sh
```

已加载工作空间环境时，也可以用 `rosrun epygo_debug epygo_debug` 或 `roslaunch epygo_debug debug.launch`。

## 第一次使用

- **历史实验**　点「回放 → 最近一次」，或打开 `.bag`、`stand.csv`、`trot_ticks.csv`。点「三维视图 RViz」，在「关节与机身」和「控制与受力」中选一套，再点「打开曲线」。PlotJuggler 首次运行可能显示更新说明。启动数据流时选择 **Yes**，保留预选话题后按 **OK**，然后在调试窗口点「播放」。
- **实时观察**　点「实时」。窗口自动检查当前 ROS master 和本机当前用户启动的 roslaunch 回环会话。多个可用地址可在右上角切换。真机启动 `~/quadruped_dev/epygo.sh`，Gazebo 照常启动带控制器的仿真。手动启动 Gazebo 时需启动关节状态与运动控制器并解除暂停。界面显示最近约一秒按墙钟计算的接收频率。暂停或尚未输出时会显示等待数据。
- **录制**　等关节话题就绪，点「开始录制」。要录下起身过程，在手柄触发前先开始录制。点「停止录制」完成写入。关闭窗口或会话结束时也会请求结束录制。不要强杀录制进程。录制中先停止再切换会话。
- **回放**　点击或拖动进度条、前后跳一秒、暂停、续播或选 0.1–2 倍速。切换模式、打开另一组数据会关闭本窗口启动的观察工具。两套曲线可先关闭曲线窗口再切换。PlotJuggler 接收回放的消息流，拖动其自身游标只查看曲线，定位机器人请使用调试窗口的时间轴。需要查看完整历史曲线时可用 PlotJuggler 直接打开录制的 Bag。

默认保存到 `~/quadruped_dev/measurements/YYYYMMDD_Epygo_debug/HHMMSS_ffffff/`。可用「更换目录」选择其他位置。每次录制单独保存 `data.bag` 和 `metadata.yaml`，可获取时保存模型 `robot.urdf` 和起身控制器参数。模型引用的网格仍需本机 EPYGO 描述包。窗口会跳过未完成和空的 Bag。

## 有哪些数据

实时、录制、回放共用三条观测话题。无需选择运动环境。

| 话题 | 消息类型 | 用途 |
|---|---|---|
| `/joint_states` | `sensor_msgs/JointState` | 十二轴实测位置、速度和力矩。原程序仅提供起身控制器 state 时，由独立监视节点转换 |
| `/odom` | `nav_msgs/Odometry` | 状态估计器输出的机身位姿和速度 |
| `/epygo_debug/control` | `legged_controllers/EpygoControlDebug` | IMU、命令角和角速度、前馈、增益、力矩缩放、计划支撑、MPC 参考、WBC 力矩及两套求解足力 |

- 关节和足力数组按 LF、LH、RF、RH 排列，每腿分别对应 HAA/HFE/KFE 或世界系 XYZ。计划支撑位掩码沿用 OCS2 的 LF=8、RF=4、LH=2、RH=1。9 与 6 为两组对角支撑，15 为四足支撑。
- RViz 黄箭头是机身前方，黄线为机身水平轨迹，彩线为足端 FK 轨迹。绿环表示计划支撑，青色箭头表示 WBC 求解力，每厘米代表 5 N。两者均无法确认实际接触或滑移。
- 在 RViz 中勾选 **Reference** 可显示半透明的参考腿。闭环使用 `mpc_q`，起身阶段使用有位置增益的 `q_des`。两者共用实测基座。没有新鲜里程计时，使用可用 IMU 姿态与关节 FK 估计高度，水平位置保持。各脚悬空时该高度仅供示意。
- 只有 `policy_valid` 为真时，策略和求解器字段才有效。位置增益为零时应对照 `mpc_q` 分析位置跟踪。`scale` 表示控制器计算的预算缩放，执行器侧仍可能另行限幅。
- 常规控制观测发布上限为 100 Hz，各路时间戳可以略有差异。原有 500 Hz 的 `trot_ticks.csv` 保留用于检查单周期尖峰。

## 隔离回放和旧数据

回放新建本机随机端口的独立 ROS master 和回放时钟。仅重发名称、类型符合上述表格的观测消息。不会回放电机指令、遥控指令或原始时钟。RViz 使用独立的显示 TF 树。

历史 CSV 按 `stand.csv` 时间轴转换，在同一实验目录查找 `trot_ticks.csv` 并匹配时间戳。仅选 `trot_ticks.csv` 时也需要同目录的 `stand.csv`。旧记录可能没有 IMU、里程计或求解器数据。历史 CSV 未记录估计线速度时用 NaN 标记。窗口使用临时 Bag，退出后清理。要保留转换文件，可执行以下命令，输出文件必须尚不存在。

```bash
source ~/quadruped_dev/legged_ws/devel/setup.bash
rosrun epygo_debug epygo_csv_bag ~/quadruped_dev/measurements/20261230_Epygo_stand/160520 /tmp/epygo-160520.bag
```

## 构建与验证

```bash
cd ~/quadruped_dev
source ocs2_ws/devel/setup.bash
catkin build --workspace legged_ws legged_controllers epygo_debug
source legged_ws/devel/setup.bash
catkin test --workspace legged_ws epygo_debug
catkin_test_results legged_ws/build/epygo_debug/test_results
cd legged_ws/src/epygo_debug
QT_QPA_PLATFORM=offscreen python3 -B test/ui_integration.py
QT_QPA_PLATFORM=offscreen python3 -B test/mock_session.py
```

两个联调脚本分别使用合成 ROS 话题和项目已有的虚拟串口、手柄与驱动。均不需要连接设备。

PlotJuggler 优先使用系统 ROS 安装。本机已在 `legged_ws/devel/.epygo_debug_deps` 放置 Noetic 版本及 ROS 插件，未更改系统软件包。清空 devel 后可安装 `ros-noetic-plotjuggler-ros` 或重新运行 `scripts/setup_plotjuggler.sh`。独立回放器依赖 ROS Noetic 的 rosbag 连接索引，便于按时间定位。
