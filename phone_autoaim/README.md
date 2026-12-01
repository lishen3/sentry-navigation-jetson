# 手机装甲图案检测 · Jetson Orin NX 16GB

独立手机版源码，目标环境为 **Orin NX 16GB / aarch64 / Ubuntu 22.04 / ROS 2 Humble**。来源为 `sentry-autonomy` 提交 `16a862c41ee40e7dbe52395e78f1a5645b069743`，不需要安装本仓库导航 Release、Gazebo 或其他工作区。

保留当前手机配置：Tongji 传统灯条检测、原 tiny_resnet ONNX 数字分类、`SOLVEPNP_SQPNP`、手机零半径点模型、终端 pitch/yaw、预览与录包。默认灰度灯条处理；HSV 是可选对比模式。本移植使用 **OpenCV DNN CPU**，没有新增 TensorRT/CUDA 加速，也没有调整状态有效性或帧率参数。

**验证范围：**开发机关闭 OpenVINO 后的编译和离线测试见 [HOST_VALIDATION.json](verification/HOST_VALIDATION.json)。尚未在 Jetson 本机编译、连接相机或测量帧率。Galaxy ARM SDK 和实际相机标定必须在目标机另行配置。

## 1. 下载源码

在 Jetson 终端执行：

```bash
cd ~
git clone --branch codex/jetson-orin-nx https://github.com/lishen3/sentry-navigation-jetson.git
cd ~/sentry-navigation-jetson/phone_autoaim
python3 jetson/check_environment.py
bash jetson/install_dependencies.sh
bash jetson/build.sh
```

这里假设这台导航 Jetson 已安装 `/opt/ros/humble`；检查脚本会拒绝错误系统或缺少 ROS 的环境。缺少 ROS 时先按 [ROS 2 Humble 官方 Ubuntu 安装文档](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html)安装 `ros-humble-ros-base`。安装脚本只安装依赖，不升级 JetPack 或替换 NVIDIA 驱动。

编译默认按包顺序、每包 2 个任务，产物在 `runtime/jetson/`。内存不足时：

```bash
SENTRY_BUILD_JOBS=1 bash jetson/build.sh
```

已经克隆过本仓库的机器，在仓库根目录执行 `git pull --ff-only`，进入 `phone_autoaim` 后安装依赖、重新编译。请保留本地 SDK、标定和录包目录。

## 2. 安装大恒 ARM64 SDK

打开[大恒官方软件下载页](https://en.daheng-imaging.com/index.php?m=content&c=index&a=lists&catid=59)，下载 **Galaxy Linux Arm SDK**，选择 **armv8 / AArch64 / 64位**版本，并取得该 SDK 配套的 `gxipy` Python API。不要复制电脑的 `.deps/galaxy`，不要下载 Linux-x86 SDK。

截至本移植核对，官方 ARM 包标为 V2.4.2507，页面推荐系统最高列至 Ubuntu 20.04；因此这里不将 Ubuntu 22.04 + Orin NX 写成厂商已验证组合。如果下载需填写资料，请按官网流程取得；仓库不附厂商 SDK 或绕过其下载流程。

将 SDK 解压在 Jetson 的固定目录（例如 `~/Downloads/Galaxy-Linux-ARM64`），按**该包自带 README/安装手册**安装原生库、USB 权限和驱动规则。安装器文件名因版本不同，这里不猜测。重新插拔相机，必要时重新登录，使 USB 权限生效。SDK 根目录应保留，不能配置后删除。

然后在 `phone_autoaim` 目录执行（将路径换成实际解压目录）：

```bash
python3 jetson/configure_galaxy.py --sdk-root "$HOME/Downloads/Galaxy-Linux-ARM64"
```

脚本会查找 ARM64 `libgxiapi.so` 和 `gxipy/`，检查 ELF 架构，并在忽略目录 `.deps/galaxy/` 生成用户级 API 副本和加载环境；不修改厂商原文件。若检测到多个候选或 Python API 在另一个包，显式指定，例如：

```bash
python3 jetson/configure_galaxy.py \
  --sdk-root "$HOME/Downloads/Galaxy-Linux-ARM64" \
  --python-api /实际目录/包含gxipy的目录 \
  --library /实际目录/armv8/libgxiapi.so
```

`--python-api` 也接受 `gxipy` 本身。存在独立图像处理库时可加 `--dx-library /实际目录/libdximageproc.so`；默认优先同目录该库，否则使用新 SDK 的 `libgxiapi.so`。遇到未知 gxipy 加载写法会停止，请核对配套 API 版本，不要混用不同 SDK 的 Python API 和原生库。

检查 SDK，再枚举相机（不开始采集）：

```bash
source scripts/daheng_env.sh
python3 jetson/check_environment.py --sdk
./start_daheng_camera.sh --probe
```

只有 `--sdk` 无错误、`--probe` 能看到实际相机后再继续。`wrong ELF class` / `Exec format error` 表示架构错误；`cannot open shared object` 用 `ldd /实际路径/libgxiapi.so` 检查缺少的厂商/系统依赖；能导入却看不到相机时检查 USB3 接线及厂商 udev 规则。不要用 `sudo` 启动整个视觉程序。

## 3. 准备实际标定

仓库不上传相机序列号、实际内参、室内图像或录包。原电脑与 Jetson 使用**同一相机、镜头、焦距、分辨率及 ROI**时，可以将电脑上的整个 `sentry-autonomy/calibration/` 复制到本目录的 `calibration/`，保留文件名及几何绑定信息。在原电脑执行（替换 Jetson 用户名/IP）：

```bash
scp -r /home/piaosen/文档/ChatGPT/shaobing/sentry-autonomy/calibration \
  JETSON用户名@JETSON地址:~/sentry-navigation-jetson/phone_autoaim/
```

换镜头、调焦、改变采集几何后需重新标定。没有标定时，在 Jetson 桌面分别用两个终端、同一 `phone_autoaim` 目录执行：

```bash
# 终端 1：相机采集
./start_daheng_camera.sh
```

```bash
# 终端 2：按实际标定板选择参数，此例为 7×7 对称圆点、中心间距 40 mm
./calibrate_daheng_camera.sh --pattern circles --size 7x7 --square 0.040
```

完成充分角度/位置采样后在标定窗口 `CALIBRATE → COMMIT`，确认终端显示保存了 `calibration/daheng_<序列号>.yaml`。结束相机采集，再启动检测。检测入口会等待与真实图像匹配的有效标定，不会用虚构内参凑出角度。

## 4. 实时运行（不计时）

在 Jetson 本地桌面终端、`phone_autoaim` 目录执行：

```bash
./start_phone_armor.sh --color both --record-images
```

持续运行直到 `Ctrl+C`，打印 `[PHONE] pitch=... deg yaw=... deg | tracking/...`，显示预览并录制图像。不要添加 `--duration 15`；默认 `--duration 0` 就是持续运行。仅运行但不记录原始图像时：

```bash
./start_phone_armor.sh --color both
```

该命令仍记录状态、检测和压缩预览，`--record-images` 额外录制相机原图与检测 debug 图。日志与 ROS bag 保存在 `runs/tongji_phone_*/`；连续原图录包占用较大，请准备足够 SSD 空间。

SSH 无桌面时使用：

```bash
./start_phone_armor.sh --color both --record-images --headless
```

可选 HSV 对比：

```bash
./start_phone_armor.sh --color both --record-images --lightbar-preprocessing hsv
```

默认保留 `gray`，不把 HSV 视为检测效果已改善。首次迁移不要同时改曝光、阈值、帧率或跟踪参数，便于和原手机版比较。

结束按 `Ctrl+C` 并等待保存。如果提示 `Vision is already running`，在另一个终端进入本目录执行：

```bash
./start_phone_armor.sh --stop
```

确认保存完成后再启动。默认本机 ROS 域为 218，避免另一个工作区使用同域/同命名空间发布相机和检测；运行脚本只加载系统 Humble 和本目录编译结果。这里提供相机观测和角度显示，没有接入真机云台/发射通信。

`pitch=-- yaw=--` 代表当前没有有效角度候选，不能当作 0 度；`temp_lost` 为短时丢失状态。手机屏幕的实际显示尺寸不等同标准实体装甲，距离/弹道精度不能由手机显示验证。此次只迁移现有算法，不宣称状态有效性及 Jetson 帧率问题已经解决。

## 5. 目标机验收与来源

在 Jetson 编译后可执行软件测试（不启动相机）：

```bash
source scripts/env.sh
colcon --log-base runtime/jetson/log test --build-base runtime/jetson/build \
  --install-base runtime/jetson/install --packages-select sentry_tongji_autoaim
colcon test-result --test-result-base runtime/jetson/build/sentry_tongji_autoaim --verbose
python3 -m unittest discover -s tests -p 'test_*.py' -v
```

随后按 `--sdk → --probe → 实时采集` 顺序验收，保留每步输出以及首次 `runs/` 结果，再分析状态和帧率。软件测试不代替原生 ARM 构建与真实相机验收。

- [SOURCE_ORIGIN.json](SOURCE_ORIGIN.json)：固定来源、原始文件哈希及 Jetson 修改后哈希。
- [Jetson 移植差异](third_party/patches/jetson-port.patch)：相对固定手机版快照的修改。
- [开发机验证记录](verification/HOST_VALIDATION.json)：明确区分 x86 开发机检查与 Jetson 验收。
- [许可](LICENSE)、[NOTICE](NOTICE)、[上游来源记录](THIRD_PARTY.md)：按组件保留 MIT / Apache-2.0 等原许可。`THIRD_PARTY.md` 和 `sources.lock.json` 来自完整源仓库，其中也含未收录的导航/仿真历史；实际只打包 `SOURCE_ORIGIN.json` 的 5 个视觉包。Galaxy SDK、gxipy 和本机数据不随源码分发。
