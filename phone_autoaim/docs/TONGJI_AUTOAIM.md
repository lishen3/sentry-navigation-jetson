# 同济自瞄软件链路 v0.6.0

> 来源仓库的历史说明，部分命令与依赖只适用于原电脑。Jetson 部署请以 [本目录新版说明](../README.md)为准；本页中的电脑性能/采集结果不是 Jetson 实测。

采用 [同济SuperPower官方sp_vision_25](https://github.com/TongjiSuperPower/sp_vision_25/tree/bd9f5e798fa3c6dd3b483ae6627796afb41c608d)，固定提交 `bd9f5e798fa3c6dd3b483ae6627796afb41c608d`，MIT。引入当前需要的算法、模型与纯Command结构，不复制上游相机、串口、CAN、导航或比赛决策。上游不原生依赖ROS，本项目新增ROS适配包 `sentry_tongji_autoaim`。

## Gazebo综合入口

`./start_sentry_sim.sh`现已使用同济完整软件链路，标准小装甲135×55mm；通过捕获时刻的动态TF消除自身运动，并使用当前枪口位置解弹道。独立Gazebo适配器使用当前云台反馈控制和有限发射，不发送实体硬件命令。此模式必须使用仿真时钟，不能与以下实机固定相机基准混用。旧`start_sim.sh`仍是历史北极熊场景。详见[综合仿真](SIM_NAVIGATION.md)。

## 启动与停止

当前电脑依赖和构建已准备。手机图片使用用户最终尺寸110×60mm：

```bash
cd /home/piaosen/文档/ChatGPT/shaobing/sentry-autonomy
./start_phone_armor.sh --color both
```

标准小装甲135×55mm：

```bash
./start_tongji_autoaim.sh --color both --armor-size small
```

`start_daheng_vision.sh`也默认同济。两种profile共用会话锁，切换前结束上一轮。Q、ESC、关闭窗口、Ctrl+C保存退出；后台停止：

```bash
./start_tongji_autoaim.sh --stop
```

手机模式固定屏幕缩放，两灯条和数字完整入镜、方向朝正。手机只有一块平面图案，使用单板跟踪模式；手机入口显式选择零半径点模型，避免把板的朝向变化转换为虚拟旋转中心的平移。标准模式按同济多装甲模型工作。零半径已完成离线对照和一轮15秒采集，剩余检测丢失、滤波残差与精度仍待后续验收。

## 计算流程与画面

实际RGB图像及匹配内参 → 同济YOLO11关键点/编号（或同济传统灯条+tiny_resnet分类）→ Solver IPPE PnP与朝向优化 → Tracker/Target EKF → Aimer预测目标到达时位置 → Trajectory重力弹道及飞行时间迭代 → Shooter反馈对准条件判断。

YOLO内部缩放到640输入，关键点还原到原图后使用3088×2064内参进行PnP；预览缩到最大1280宽。未修改模型权重。支持红/蓝或both；both模式选择一个颜色跟踪，丢失后重新选择，避免跨颜色关联。

绿色框和编号/置信度/R来自当前检测，R是光心到装甲中心的米制直线距离；青色圈为预测相遇点，顶部显示tracking/detecting/temp_lost/lost与建议yaw/pitch。固定基准中朝前/左/上为XYZ；pitch向上为负，角度输出单位rad，画面换算为度。建议角度包含重力补偿，不要求预测点与光轴重合。原始光学位姿仍为右/下/前坐标。

输入超过1秒未更新会撤销瞄准候选；目标短暂丢失时仅在观测仍小于250ms且已确认跟踪的条件下允许短暂预测。5帧连续检测才进入tracking，当前10Hz输入约需0.5秒，不代表高速目标性能已验收。`max_frame_dt=0.5s`适配当前输入；未用原高帧率0.1s阈值反复重置跟踪。

标准入口默认 `--detector yolo11`；v0.5.1手机专用入口默认 `--detector traditional`。两者均可通过该参数显式选择，传统模式也使用同济算法。新同济窗口没有B二值图快捷键，B仅属于旧北极熊显示器。

## 当前参考系与实体电控边界

默认 `--orientation-mode fixed_camera` 是固定、正放相机的测试基准：相机与虚拟枪口重合、无真实安装偏置，20m/s是配置的名义弹速。移动相机/云台时该基准不能消除自身运动。因此当前输出只用于观察软件计算，不应直接作为实体机器人角度控制量。

已经接入同济Shooter的对准条件判断，但只有测得的外参、时间匹配的姿态反馈、当前检测与有效弹道齐备时才可能输出 `shoot_candidate`。默认无反馈时始终false。此节点不发布实体云台、串口、CAN或发射命令，`hardware_command_sent`始终false；旧`start_sim.sh`物理云台和有限发射继续沿用历史链路；新`start_sentry_sim.sh`接入同济，独立记录本版证据，没有把旧5/5命中算作同济成绩。

接机时先完成以下输入和约定，再实现电控发送适配器：

1. 实测相机到云台的旋转与平移（米）、枪口偏置、IMU安装方向；用静止靶检查坐标正方向。
2. 云台姿态必须与图像时间同一时钟；当前大恒时间为主机取图时刻，尚未硬件同步。`tongji/gimbal_imu`接收sensor_msgs/Imu，四元数描述IMU机体系到惯性参考系，按同济安装矩阵转换；最多允许与图像相差50ms。此适配器未消费角速度做插值。
3. 实测弹速并确定反馈更新接口；当前 `--bullet-speed 20` 是启动参数，不是实时测速回传。当前Trajectory只考虑重力，没有空气阻力与实弹偏差标定。
4. 与电控确认角度rad/方向/绝对参考系、接管权限、命令有效期和使能；实体发射还需要电控自身的允许条件及明确控制接口。

外参文件需实测后填写并标记 `calibrated: true`；不得直接把测试零偏置当作标定结果：

```yaml
calibrated: true
R_camera2gimbal: [0, 0, 1, -1, 0, 0, 0, -1, 0] # 示例轴关系，需实测
t_camera2gimbal: [0, 0, 0] # 米，需实测
R_gimbal2imubody: [1, 0, 0, 0, 1, 0, 0, 0, 1] # 需实测
```

以上示例值不能用于实体验收。完成测量后运行 `./start_tongji_autoaim.sh --orientation-mode imu --extrinsics /绝对路径/实测外参.yaml --bullet-speed 实测值`。Solver沿用同济公式 `R_gimbal2world = R_gimbal2imubody.T * R_imubody2imuabs * R_gimbal2imubody`，参考系不等于地图odom。无新鲜姿态时状态为waiting_orientation，不产生瞄准候选；有姿态也仍然只发布诊断，不自动发送动作。

## ROS输出与数据

默认ROS域218，命名空间red_standard_robot1：

| 相对话题 | 内容 |
|---|---|
| `detector/armors` | 当前帧光学位姿，auto_aim_interfaces/Armors |
| `tongji/target` | Target EKF中心、速度、yaw/角速度/半径，明确测试或IMU参考系 |
| `tongji/status`、`tongji/aim` | JSON诊断：状态、预测点、yaw/pitch rad、飞行时间、反馈/候选条件、图像与计算时间戳 |
| `vision/image/compressed` | 当前帧带框/状态JPEG，默认录制 |
| `vision/window_status` | 独立显示进程收帧数与新鲜度 |
| `tongji/gimbal_imu` | 可选姿态输入；必须与实测外参及同一时钟配合 |

每轮数据存入 `runs/tongji_aim_<时间>/` 或 `runs/tongji_phone_<时间>/`，包含运行参数、实际内参、原日志、bag和result.json。`--record-images`额外记录原图，设备内参/室内图像不提交Git。退出会关闭自己启动的相机，复用的相机继续运行。

## 复现软件检查

新电脑按 [SETUP](SETUP.md) 准备依赖，再执行 `python3 scripts/setup_tongji_dependencies.py` 和 `./scripts/build.sh`。原生OpenVINO只放在用户目录；没有运行厂商root安装器。

```bash
source scripts/env.sh
source .deps/openvino_native/env.sh
colcon build --packages-select sentry_tongji_autoaim --cmake-args -DBUILD_TESTING=ON
mkdir -p runs/core_check
(cd runs/core_check && ../../build/sentry_tongji_autoaim/test_tongji_core)
python3 tests/check_tongji_pipeline.py --prepare
ROS_DOMAIN_ID=214 ROS_LOCALHOST_ONLY=1 python3 tests/check_tongji_pipeline.py
```

回放只发布官方视频Image与CameraInfo，没有注入Armors/Target。视频无逐帧标签，输出编号不能当识别准确率；视频中的相机运动也不能在固定基准下作为惯性运动精度验收。5项核心检查包括手机PnP、10Hz跟踪/预测提前量、重力弹道、单/双板候选边界和反馈对准判断。实机识别率、距离误差、动态预测精度、实体云台和命中仍待实物验证。证据见 `evidence/v0.5.0/`。

旧北极熊实机检测/PnP回退：`./start_daheng_vision.sh --engine polarbear`；手机为 `./start_phone_armor.sh --engine polarbear`，保留旧MLP与B二值预览。原Gazebo入口 `./start_sim.sh`未切换算法。
