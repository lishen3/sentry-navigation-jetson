# 大恒 MER2-630-60U3C 取图与圆点标定

> 来源仓库的历史说明，部分命令与依赖只适用于原电脑。Jetson 部署请以 [本目录新版说明](../README.md)为准；本页中的电脑性能/采集结果不是 Jetson 实测。

用户已核对机身为 **MER2-630-60U3C 彩色版**。驱动读取实际型号、序列号和像素格式；默认严格匹配该型号并输出 RGB8。底层兼容黑白相机，但必须显式改型号和像素模式，不能从黑白数据恢复装甲板红蓝颜色。

本次接入只运行相机采集和标定服务。保留 Gazebo 自瞄入口；实体相机尚未连接实体云台、串口或发射机构。2026-11-27接机后已通过真实彩色连续取图检查：3088×2064、约9–10 Hz。真实内参及实机自瞄尚未验收。

## 准备依赖

Ubuntu 22.04 x86_64、ROS 2 Humble，先完成 [基础依赖](SETUP.md)。当前开发电脑已准备以下项目本地依赖；在新电脑执行：

```bash
./scripts/setup_daheng_dependencies.sh
./scripts/build.sh
```

脚本下载并校验 [大恒官方 SDK](https://en.daheng-imaging.com/list-58-1.html)，在忽略目录 `.deps/galaxy` 解包 Linux SDK 2.6.2611.9061 / Python API 2.6.2606.9081；官方原生库与 gxipy 不随 Git 分发。为支持用户目录，只在本地 gxipy 副本修改两处动态库加载路径，记录原文件及修改后哈希。脚本不执行厂商 root 安装器、不改启动参数或系统 ROS。ROS 官方 `camera_calibration` 及 `semver` 通过已配置 apt 软件源下载并解包到 `.deps/ros_camera_calibration`，需要 `curl`、`dpkg-deb` 和可用的软件包索引。

该用户目录安装尚未安装系统 udev 规则和 `/etc/Galaxy` 日志配置。可能出现缺少 `log4cplus.properties` 的厂商日志警告；本机已验证这不妨碍 SDK 初始化、枚举。若相机接入后权限不足，可在核对规则内容后自行安装厂商规则（需要本机 sudo 密码）：

```bash
cat .deps/galaxy/runtime/Galaxy_camera/config/99-galaxy-dev.rules
sudo install -m 0644 .deps/galaxy/runtime/Galaxy_camera/config/99-galaxy-dev.rules /etc/udev/rules.d/99-galaxy-dev.rules
sudo udevadm control --reload-rules
```

然后拔插相机。厂商规则向本机用户开放对应设备访问；多用户机器应由管理员按权限要求调整。USB3 相机应直连合适的 USB3 接口，先不用 I/O 线。

## 两个终端开始标定

先连接相机和镜头，在正常照明下固定焦距、对焦、光圈。探测命令会读取实际设备信息；多个相机时必须指定序列号：

```bash
cd /home/piaosen/文档/ChatGPT/shaobing/sentry-autonomy
./start_daheng_camera.sh --probe
```

终端一持续采集，Ctrl+C 保存会话并退出：

```bash
cd /home/piaosen/文档/ChatGPT/shaobing/sentry-autonomy
./start_daheng_camera.sh
```

终端二启动官方标定窗口：

```bash
cd /home/piaosen/文档/ChatGPT/shaobing/sentry-autonomy
./calibrate_daheng_camera.sh
```

默认采用用户提供的 **7列×7行对称圆点阵列**，49个圆心，**圆心间距0.040 m**。20 mm 是圆点直径，400 mm 是外框边长，都不能填成间距。本质命令为 `--pattern circles --size 7x7 --square 0.04`；不使用棋盘内角点模式。纸面尺寸要实测，板面要平整。

1. 用完整清晰的圆点阵列覆盖画面中心、四角和边缘，改变距离与倾斜角；每次停稳后取清晰图像。约20组不同姿态可作起点，最终看覆盖和误差，不只看张数。
2. 让窗口里的位置、大小、倾斜覆盖条充分增长后点 **CALIBRATE**，检查重投影误差和去畸变画面；若边缘明显弯曲或结果不稳定，补充图像、检查板面及对焦后重做。
3. 点 **SAVE** 保存选定图像与工具结果，再点 **COMMIT**。COMMIT 调用相机 `SetCameraInfo` 服务，把参数写到 `calibration/daheng_<实际序列号>.yaml`。看到相机终端 `Saved actual camera calibration` 才说明服务保存成功。
4. 退出标定窗口；Ctrl+C 停止采集，再启动相机，确认加载参数且不再提示 `UNCALIBRATED`。实际标定质量仍需用真实图像和已知尺寸目标检查。

SAVE 的 `/tmp/calibrationdata.tar.gz` 在标定窗口退出时复制到 `runs/camera_calibration_<时间>/`，避免覆盖前次会话。COMMIT 的 YAML 独立于该归档；只点 SAVE 不会让驱动自动加载参数。没有真实数据时不生成任何默认 K/D。

## 采集配置与接口

默认连续采集10 Hz、曝光5000 μs、增益0。`width:=0 height:=0` 表示不修改相机当前尺寸，最终使用实际读取的几何配置。可按画面调整曝光，但标定与之后识别必须使用一致的分辨率、ROI、binning 和镜头设置。6MP 彩色全分辨率的 CPU/USB 负载较大，当前10 Hz是接机起点，未验证60 fps性能。

可显式绑定镜头标签和保存路径（标签不是自动识别镜头）：

```bash
./start_daheng_camera.sh serial_number:=实际序列号 lens_id:=lens_A calibration_save_path:=calibration/lens_A.yaml
```

重启时使用同样参数。默认保存文件若存在会自动加载；也可用 `camera_info_path:=calibration/lens_A.yaml` 指定输入。保存的 YAML 绑定序列号、型号、像素格式、镜头标签、ROI、翻转与 binning；配置不符会拒绝加载，不静默缩放。换镜头、改变焦距/对焦或安装关系后重新标定，并使用新标签/新路径；驱动不能自动感知物理镜头变化。普通未绑定 ROS YAML 也可显式加载，但会提示人工核实来源。

默认 ROS_DOMAIN_ID=218、ROS_LOCALHOST_ONLY=1；另一终端查询需要同样设置，与仿真默认域217分开：

```bash
source scripts/daheng_env.sh
export ROS_DOMAIN_ID=218 ROS_LOCALHOST_ONLY=1
ros2 topic hz /red_standard_robot1/front_industrial_camera/image
ros2 topic echo /red_standard_robot1/front_industrial_camera/camera_info --once --qos-reliability best_effort
```

图像和 CameraInfo 使用 SensorDataQoS，并共用时间戳及 optical frame。服务 `/red_standard_robot1/front_industrial_camera/set_camera_info`；状态及每帧原始设备时间戳发布在同前缀的 `status` / `frame_metadata`。默认会话在 `runs/daheng_<时间>/` 保存这三个元数据话题的 bag 及日志；需要保存原始大图时加 `--record-images`，注意磁盘占用。

当前 ROS 时间戳为**主机取帧时刻**，不是已同步的曝光时刻；设备时间戳保留原始值，尚未映射到 ROS/电控时钟。标定不需要 I/O 触发。驱动提供显式 `trigger_mode:=external trigger_source:=Line0` 配置，并检查支持情况与读回值；实际输入线、接线电平、触发延迟和电控时钟同步尚未验证，不能据此认为实机高速自瞄的时间同步已完成。

## 本版检查范围

SDK 原生初始化与无设备诊断、7×7合成圆点检测、颜色通道、超时行为、标定文件绑定和 ROS 服务保存/重启加载已检查；ROS 测试使用明确标识的合成相机，仅用于接口验证。真实设备取图、曝光/增益效果、标定精度、I/O 触发与实机控制都待接机验收。证据见 `evidence/v0.3.0`。

## 首次接机发现的 USB 缓冲问题

本机 Linux `usbfs_memory_mb=16`，官方 SDK 默认 `StreamTransferSize=1048576`、`StreamTransferNumberUrb=200`，开始采集报 TL Error。驱动现默认设置并读回8个1MiB传输，实际连续取图通过，无需修改内核或启动参数。可用 `usb_transfer_size:=1048576 usb_transfer_count:=8` 显式指定；多相机应核算共享 USB 缓冲预算。

本机已由用户输入 sudo 密码，为 USB `2ba2:4d55` 安装受限 `plugdev`/`uaccess` 规则到 `/etc/udev/rules.d/99-sentry-daheng-usb.rules`；SDK随后正确枚举1台相机。该规则未随项目自动修改其他机器。

当前室内曝光5000μs画面过暗。标定时可先用 `./start_daheng_camera.sh exposure_us:=30000.0 gain_db:=12.0`，根据板面清晰度和照明调整，避免过曝；较长曝光需要板面停稳。采集参数不代表高速自瞄的最终曝光设置。

## 圆点板识别失败、CALIBRATE 一直灰色

官方 Humble 标定器对圆点使用原始分辨率检测，但 OpenCV 默认 blob 最大面积5000像素²。3088×2064图像中的近距离圆点可能超过这个上限。本项目启动包装器 `scripts/cameracalibrator_daheng.py` 保留官方界面、采样、计算与保存服务，仅将圆点 blob 最大面积改为随图像面积增长。检测和标定仍使用原始像素坐标，未缩放 CameraInfo 或降低原始分辨率。终端每5秒报告 `Circle grid: 49/49` 或 `0/49`。

该适配不能补全画面外的圆点：必须让全部49点和四周白边完整入镜。如果已显示49/49而 CALIBRATE 仍灰，才是位置/大小/倾角采样不足；先检查 X、Y、Size、Skew 覆盖。
