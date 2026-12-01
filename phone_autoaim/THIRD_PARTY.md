# 代码来源与本地改动

本项目不是全部从零编写，也不是北极熊整套哨兵工程的镜像。仅选择当前运行必需的代码与资产，保留源文件版权。具体提交与哈希见 `sources.lock.json`。

| 本仓库路径 | 来源 | 许可证及处理 |
|---|---|---|
| `src/armor_detector_opencv` | [北极熊视觉](https://github.com/SMBU-PolarBear-Robotics-Team/pb2025_rm_vision)，基础算法来自 Chen Jun/rm_auto_aim | MIT，原版权头保留；窄灯条/颜色差筛选本地补丁，未替换分类权重 |
| `src/armor_tracker` | 同上 | Apache-2.0，原 EKF 和跟踪器；本版未调其参数来拟合真值 |
| `src/auto_aim_interfaces` | [北极熊接口](https://github.com/SMBU-PolarBear-Robotics-Team/auto_aim_interfaces) | 上游声明 MIT；保留本阶段实际需要的消息包 |
| `src/rmoss_interfaces` | [北极熊 RMOSS 接口镜像](https://github.com/SMBU-PolarBear-Robotics-Team/rmoss_interfaces) | Apache-2.0；原Gimbal/GimbalCmd消息保留；v0.6.0从正式导航快照增加ChassisCmd/ShootCmd/RobotStatus，构建文件仅生成这些实际需要的消息 |
| `src/sentry_gazebo/plugins/projectile_shooter` | RoboMaster-OSS `rmoss_gazebo`，通过原本地 ICD 工程取得 | Apache-2.0；保留原 ProjectileShooter 物理弹丸、速度与接触回报，不改碰撞逻辑 |
| `src/sentry_gazebo/models/rm_projectile_17mm`、装甲 mesh/贴图、靶碰撞体 | 原 ICD Gazebo resources / RMOSS 资源 | Apache-2.0；仅选17mm弹丸、小装甲与3号贴图 |
| `src/sentry_gazebo/models/gimbal_bench`、URDF | 原 ICD/PB 云台模型的必要 link/joint 和相机参数 | 原模型包声明 MIT；保留云台质量、惯性、碰撞和几何偏置，换为固定台架根部，去掉移动底盘、升降与定位传感器 |
| `src/sentry_gazebo/tools/sim_io.cpp` | 本项目按 RMOSS 原云台 PID/IMU 约定实现的独立仿真接口 | Apache-2.0；无 chassis_controller、导航保护器或裁判决策实现，20m/s使用原SDF默认值 |
| `src/sentry_autoaim`、`scripts/` | 本地已验证的 Gazebo 自瞄集成拆分 | Apache-2.0；弹道、稳定门控、事件观察、准星、录包与验收；适配固定台架但保留导航控制权接口契约 |

许可证副本在 `third_party/licenses/`，RMOSS 消息包也保留 `LICENSE`。原 PB 视觉的 `NOTICE` 亦已保留。MIT 组件不被根 Apache-2.0 许可证重新授权；分别按其上游条款使用。

`third_party/patches/vision.patch` 记录选取的视觉源码相对固定上游提交的差异。固定台架没有升降机构，启动入口显式 `require_lift_feedback=false`；适配器默认仍为 true，原导航交接检查没有放宽。`odom→chassis` 是固定台架已知安装关系，不是机器人定位算法。

初版拆分没有包含原导航定位或比赛决策实现；v0.6.0按用户要求开始收录定位导航，比赛决策仍未加入。`evidence/original_integration/` 只保留拆分前集成验收的少量历史图表与摘要，不把它当作本仓库独立构建的验收。

## v0.2.0 新增的旋转机器人

核实 [北极熊步兵模板](https://github.com/SMBU-PolarBear-Robotics-Team/pb2025_robot_description/blob/9afbce352e01c567f2454ee4f92bee38d5f015d1/resource/xmacro/pb2025_infantry_robot.sdf.xmacro) 使用 `rm25_example_robot` 后，从 [北极熊RMOSS资源](https://github.com/SMBU-PolarBear-Robotics-Team/rmoss_gz_resources/tree/b5c759f08844dfda19c79aa870866ace8d4c7b3a) 引入所需的生成模型及14个mesh/贴图资产。原始模型保存在 `third_party/polarbear_robot_source/rm25_example_robot.sdf`，下载URL和SHA-256在该目录 `assets.lock.json`。这些模型/资产遵循上游Apache-2.0；许可证副本为 `third_party/licenses/polarbear-resources-LICENSE`。

`scripts/generate_spin_scene.py` 可复现导出两个完整模型：用 `pb_` 资源前缀隔离旧台架资源，3号贴图、红/蓝灯条初始化、修正根关节隐式坐标为显式父坐标、增加受约束的竖直旋转轴，固定本场景不控制的轮和虚拟关节，己方追加已验证相机与弹丸插件。原装甲倾角、安装半径、碰撞体、实体质量和惯性保留。

`sim_io.cpp` 新增的自身旋转补偿使用己方IMU实测角速度，不读取敌方真值。`SpinEvidence` 是本项目新增的只读 Gazebo 插件，仅记录原生物理世界姿态供验收；`report_spinning.py` 的图表和示意动画都是对已保存数据的解释，不是控制输入。无需克隆或 source 任何其他工作区。

## v0.3.0 大恒相机与标定

`src/sentry_daheng_camera` 与新增会话、准备脚本为本项目 Apache-2.0 实现，调用 [大恒官方 Galaxy Linux SDK](https://en.daheng-imaging.com/list-58-1.html)。Galaxy SDK、gxipy、原生动态库属于厂商分发内容，不纳入本仓库；使用者按官方 SDK 随包许可安装使用。下载包 URL、SHA-256 和本次采用的版本在 `sources.lock.json`。本地准备脚本只在忽略目录内改写 gxipy 两处动态库加载路径，以允许用户目录安装，不执行厂商 root 安装器；原文件和修改后哈希记录在 `.deps/galaxy/prepared.json`。

标定窗口使用 ROS 官方 [image_pipeline/camera_calibration](https://github.com/ros-perception/image_pipeline/tree/d1453cc59063f1cbcf5c9591438834f7f08818d8/camera_calibration)，不复制其源码；本机通过配置的 apt 软件源下载官方 Humble 二进制包并在忽略目录解包。BSD 许可声明保留在依赖包中；`semver` 同样仅作为外部运行依赖。相机、标定数据和厂商二进制不随项目许可证重新授权。

大恒圆点标定入口通过本项目包装器调用官方 `camera_calibration.nodes.cameracalibrator.main`，在进程内替换圆点检测函数，使 blob 面积上限适配高分辨率图像；未修改或分发官方工具源码，采样/解算/保存仍使用原工具。

## v0.4.0 真机检测与PnP显示

`src/sentry_real_vision`、`scripts/run_daheng_vision.py` 和启动脚本为本项目Apache-2.0实现。检测、数字分类及PnP继续使用固定提交的北极熊 `armor_detector_opencv` 和原 `mlp.onnx`，没有换权重。MIT源码本地补丁增加同色红蓝双模式、有效内参/几何检查、小装甲类型过滤与独立debug图像；显示尺度不改变PnP输入。

离线回归使用已收录的上游 `armor_detector_opencv/docs/raw.png` 照片（数字4），遵循该组件MIT许可；测试在隔离ROS域发布照片及明确的人工CameraInfo，不注入Armors/Target，也不作为真实相机/真实距离验收。源代码相对上游的差异记录在 `third_party/patches/vision.patch`。设备内参、室内图像和运行bag只留本机忽略目录。

## v0.4.1 手机图片配置

手机入口及配置为本地独立测试功能；MIT检测器PnPSolver新增可选小装甲几何尺寸接口，原双参数构造函数继续使用135×55mm。模型权重、相机内参与PnP算法未替换。手机尺寸110×60mm来自用户屏幕测量，不是北极熊实物标准，也不作为真实装甲精度验收。显示使用相同尺寸投影，修改记录在原vision.patch中。

## v0.5.0 同济完整自瞄软件模块

`src/sentry_tongji_autoaim/vendor/tongji`来自[同济SuperPower官方sp_vision_25](https://github.com/TongjiSuperPower/sp_vision_25/tree/bd9f5e798fa3c6dd3b483ae6627796afb41c608d)，固定提交bd9f5e798fa3c6dd3b483ae6627796afb41c608d。MIT许可证和原readme保留；35个原文件的Git blob SHA与SHA-256见vendor/upstream.lock.json。选择YOLO11、tiny_resnet、传统检测、Solver、Tracker/Target、Aimer、Trajectory、Shooter及必要数学/日志/纯Command结构。未引入相机/CAN/串口/导航/决策源码，也未执行上游整仓CMake。上游readme对RobotPilots、北科大Reborn识别训练等工作的引用完整保留，未修改权重。

本地补丁在third_party/patches/tongji.patch：移除未使用的全向检测和硬件依赖重载；初始化优先级与调试状态；实际K主点/10Hz丢帧阈值/颜色过滤；可配装甲尺寸及倾角、单板模式；PnP有效性与原始光学位姿输出；分类设备配置与关闭debug窗口；修复Aimer角速度索引及正负转速判断、要求飞行时间收敛；单/双板候选数组边界；Shooter增加pitch反馈判断。不是未经修改的原版，也未引入同济MPC Planner或大小符功能。

2026-11-29 按用户要求单独试改 `Solver::solve()` 的 PnP 枚举：IPPE → SQPNP；其余求解逻辑及 `oupost_reprojection_error()` 保持原样。此函数为各同济 profile 共用，手机识别效果尚待复测。

2026-11-30 根据用户提供的 `detector.cpp` 适配可选HSV灯条预处理，原文件SHA及适配说明见 `sources.lock.json` 的同济组件。没有把注释中的版本名当成官方版本来源。相对所给文件，本地每帧/ROI复用一次HSV，无票/平票标为未知，并修正ROI颜色采样坐标；默认仍为灰度，仅手机traditional入口显式选择HSV。新旧灰度全图在固定36图样本上输出一致，HSV的保留检测数量更少，未升默认。相关差异纳入原同济MIT补丁，验证与遗留项见 `docs/PHONE_HSV_20261130.md`。

本项目ROS桥接、GUI和核心测试按MIT提供；脚本等已有本地集成仍按根Apache-2.0。Intel OpenVINO是外部原生C++运行依赖，使用官方Ubuntu22 x86_64 2024.6.0归档，固定URL/SHA记录在sources.lock.json；依赖留在.deps忽略目录，官方许可及第三方说明保留在解包内容，不纳入Git或执行系统安装。官方视频只下载到.deps供图像回放检查，不随仓库分发；其固定提交、校验值及复现下载步骤在tests/check_tongji_pipeline.py。

同济补丁为零上下文unified diff；可用 `git apply --unidiff-zero --reverse --check third_party/patches/tongji.patch` 核对当前快照与补丁对应。原文件哈希与本地导出哈希分别记录，模型权重保持原SHA。

## v0.5.1 手机检测入口修复

仅将本地手机启动脚本的默认选项切为已引入的同济traditional检测器，仍用原tiny_resnet；模型、算法源码、内参和分类门限不变。实际屏幕图像及离线旋转诊断只保留本机runs；提交少量无室内图像、无设备内参的实机统计。

## v0.6.0 正式导航与同济仿真联动

导航选取[正式sentry-navigation v0.5.0](https://github.com/lishen3/sentry-navigation/tree/2a4a59f3320ea7ced6401b008e415d78f0e0711f)，不使用本机原导航工程的后续未提交修改。20个必要包、common头文件、small_gicp与Ruckig、地图和参数的原始哈希、三条补充RMOSS消息来源见`third_party/navigation_v0.5.0/source.lock.json`。构建和启动均只用系统ROS/Gazebo和本仓库，不依赖原工作区路径。

| 选取部分 | 原许可证 |
|---|---|
| Point-LIO、terrain_analysis/ext、pointcloud_to_laserscan | 原包BSD，许可证/版权保留 |
| 自定义导航插件、全向控制器、重定位、sensor_scan_generation及其他本地导航节点 | 原包Apache-2.0 |
| small_gicp、Ruckig | MIT，vendor内保留原许可证 |
| ICD robot_description | MIT |
| ICD/RMOSS Gazebo插件、资源、sdformat_tools及消息 | Apache-2.0，保留原版权及许可证 |
| Livox CustomMsg/CustomPoint | MIT；仅消息及本地最小CMake，不收录物理SDK/驱动 |

`third_party/patches/navigation.patch`仅记录7个启动/构建元数据文件的改动：不启动mission/monitor/joy/referee，去除未使用包依赖，Livox裁为消息生成。规划、控制、定位算法、地图、正式控制参数、碰撞体、质量、惯性及摩擦参数保持固定版本。资源选取只保留本阶段RMUL2027需要的模型/资产，未用的世界与巨大备用视觉网格不导出；不通过扩大碰撞体改变成绩。原root LICENSE按原ICD项目子目录来源保留。

`src/rmoss_interfaces`新增消息分别从正式快照`external/rmoss_interfaces/msg/ChassisCmd.msg`、`ShootCmd.msg`和`msg/referee/RobotStatus.msg`逐字复制，最后一条仅平移文件位置，原消息内容不变。不把它们错算为此前424f50c提交中已核实的两条消息。

本项目新增`start_sentry_sim.sh`、`scripts/run_sentry_sim.py`及`gazebo_tongji_adapter.py`（Apache-2.0），提供独立会话、仿真时钟/TF桥接、原导航姿态优先、当前反馈控制、有限发射、只读真值评测和录包。沿用原StableFireGate，不改精度、稳定时间或碰撞判定。完整ShootCmd显式指定20m/s，避免旧UInt8快捷入口硬编码18m/s。

同济MIT补丁增加动态平移、仿真时间处理、当前枪口参考、同一滤波状态的模型前馈，以及独立板的零半径模型（显式配置，实机默认保持原值）。仿真专用小目标ROI与双灯条像素颜色验证默认关闭，仿真配置才开启；不替换模型权重、不降低0.7网络置信门限。ROS适配与核心测试继续按该包MIT提供。全部同济改动纳入更新的`third_party/patches/tongji.patch`，可逆向校验到固定上游。

完整源数据保存在忽略的runs目录，成功/失败均保留；提交证据只含本轮仿真与无私人信息的统计。旧台架、旧旋转机器人和实机手机成果各自标明版本，未用于替代本轮同济/导航验收。

## v0.7.0 RMUL2027自主决策

`src/sentry_decision`、`src/sentry_decision_interfaces`、自主启动/验收脚本和相关测试为本项目Apache-2.0实现。没有引入新的第三方比赛决策代码。规则事实来自[官方RMUL2027规则入口](https://bbs.robomaster.com/wiki/20204847/1969150)所列V1.0.0（20261015），原PDF的官方URL/SHA-256及采用章节见`third_party/rules_rmul2027/source.lock.json`。PDF版权属于大疆，仅缓存于忽略目录.deps，不按本项目许可重新分发；战术阈值为本项目选择，不冒充官方强制值。

基于既有导航快照的启动元数据补丁扩大到9个文件（原7个加bringup/navigation两级），仅增加可选guard输出话题传递；默认仍cmd_vel。规划、定位、底盘控制算法及正式参数逐字不变。自主模式在其后增加有时限的运动许可转发和合法补给区覆盖地图，不绕过原guard。全部本地差异继续纳入navigation.patch。

同济算法和模型权重本版未改；MIT预览器仅增加本地决策状态显示。Gazebo桥接器新增默认关闭的决策许可、搜索和主值角度范围内的可达设定；原稳定发射门控、物理模型和碰撞判定不变。实机和手机入口保持独立，不发送实体电控命令。

规范化MatchStatus并非官方串口报文。local_test_referee为显式工程测试夹具，仅生成己方状态/RFID替代反馈并按原生shot扣弹/热量，不模拟完整赛事引擎、敌方真值或胜负。官方裁判通信、功率模型、sentry_arena适配和完整比赛表现留待后续验收。所有失败与判定修正均保留，未把已回血但导航中止/车身仍低的结果记为完成。

## v0.8.0 本地sentry_arena接入

用户自有本地sentry_arena的web/index.html、arena.js、arena.css、replay.html、replay.py及其cart_navigation/cart.xml按文件SHA固定于third_party/sentry_arena/original，来源锁见同目录source.lock.json。原项目没有独立的外部开源许可证声明，记录为用户授权的本地项目复用，不凭空标记为第三方MIT授权。原目录未修改。

适配版位于src/sentry_arena_bridge：保留控制台和双视角回放结构，连接现有全向哨兵的实际Gazebo传感器、同济输出及弹丸；蓝方使用原物理差速训练底盘附加现有标准小装甲，装甲碰撞几何保持原值。红方导航仍是正式v0.5.0，705个原文件中的9处构建/启动元数据差异与v0.7.0相同。平台自身状态裁判、训练时钟/计数及进程管理为本项目实现；完整官方3V3计分和蓝方发射属于后续阶段。

## 录制依赖诊断（v0.8.2）

沿用系统ROS Humble rosbag2与zstd CLI，无新引入的第三方源码。已安装rosbag2_compression_zstd 0.15.17存在整131072字节文件漏结束帧的本机复现；参照[官方Humble实现](https://github.com/ros2/rosbag2/blob/humble/rosbag2_compression_zstd/src/rosbag2_compression_zstd/zstd_compressor.cpp)。本仓库通过保留SQLite并在停止后用CLI归档绕开，未修改系统库；证据见evidence/v0.8.2。
