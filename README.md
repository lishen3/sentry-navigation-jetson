# 哨兵导航定位 0.6.0 · Jetson Orin NX 16GB 仿真包

## 独立优化版 opt.1（2026-12-06）

**[下载优化版完整包](https://github.com/lishen3/sentry-navigation-jetson/releases/tag/v0.6.0-jetson-opt.1)** · [优化版说明](optimized/opt1/README.md)

自动路线无窗口、相机成像关闭、OpenMP被动等待、监测避免地图解码、核心录包；雷达参数、物理、控制与0.22秒门限不变。尚未在Jetson实跑，标记为预发布。原版下载与手机视觉源码继续保留，下面原版说明不变。

面向 **Jetson Orin NX 16GB** 的完整 Gazebo 仿真源码迁移包，包含地图、模型、Point-LIO 定位、重定位、Nav2 和源码依赖。先在 Jetson 上跑仿真，无需连接真实雷达、IMU 或底盘。

**[下载完整安装包](https://github.com/lishen3/sentry-navigation-jetson/releases/tag/v0.6.0-jetson.1)** · [详细部署说明](docs/README_JETSON.md) · [许可与来源](LICENSE.md)

> 导航完整工作区仍从 Release 下载 **`sentry-navigation-0.6.0-jetson-orin-nx16g.tar.gz`**；`Code → Download ZIP` 包含部署文档和新增的 `phone_autoaim/` 手机视觉源码，不包含完整导航工作区。
>
> 本包基于导航正式版 0.6.0，**尚未在 Jetson 上编译或实跑**。开发机连续 5 圈验收不能替代 Jetson 验收，因此本次 Jetson 发行标记为预发布。

## 手机自瞄视觉（独立源码）

新增 [phone_autoaim/](phone_autoaim/README.md)，面向同一台 **Orin NX 16GB / Ubuntu 22.04 / ROS 2 Humble**，含持续显示 pitch/yaw、可选原图录包、ARM64 相机 SDK 配置和完整下载部署步骤。它不依赖导航 Release 或 Gazebo；保留 SQPNP 和手机零半径点模型，采用 OpenCV DNN CPU，尚待 Jetson 本机编译与相机验收。

## 1. 核对 Jetson 环境

在 Jetson 的本地桌面终端执行：

```bash
uname -m
cat /etc/os-release
cat /etc/nv_tegra_release
```

| 项目 | 要求 |
| --- | --- |
| 设备 | Jetson Orin NX 16GB，`aarch64` |
| 系统 | Ubuntu 22.04 |
| ROS | ROS 2 Humble |
| 仿真器 | Gazebo Fortress 6 |
| 图形 | 本地桌面和 NVIDIA / Tegra 硬件 OpenGL |
| 存储 | 建议 SSD 至少留 20 GB；运行至少需要 8 GiB 可用空间 |

脚本会检查架构和系统版本。若当前是 Ubuntu 20.04，请先准备匹配环境。安装脚本不会刷机、升级 JetPack 或替换 NVIDIA 驱动。

## 2. 下载、校验和解压

以下命令在 **Jetson** 上执行。若已从电脑复制压缩包及 `.sha256` 文件，可以跳过两个 `curl` 命令。

```bash
mkdir -p ~/sentry-jetson
cd ~/sentry-jetson

curl -fL --retry 3 -O https://github.com/lishen3/sentry-navigation-jetson/releases/download/v0.6.0-jetson.1/sentry-navigation-0.6.0-jetson-orin-nx16g.tar.gz
curl -fL --retry 3 -O https://github.com/lishen3/sentry-navigation-jetson/releases/download/v0.6.0-jetson.1/sentry-navigation-0.6.0-jetson-orin-nx16g.tar.gz.sha256

sha256sum -c sentry-navigation-0.6.0-jetson-orin-nx16g.tar.gz.sha256
tar -xzf sentry-navigation-0.6.0-jetson-orin-nx16g.tar.gz
cd sentry-navigation-0.6.0-jetson-orin-nx16g
python3 jetson/verify_bundle.py
```

压缩包约 **406 MiB / 0.426 GB**，包含 39 个运行包。SHA-256：

```text
b2f05e78f113779ab2272fb8d4966c37f4d13278ea8f6f7715e730712c0d37f7
```

两次校验均通过后再安装。压缩包校验确保下载正确，`verify_bundle.py` 检查解压后的文件清单和 ARM64 SDK 架构。

## 3. 安装依赖、编译

仍在解压后的目录执行：

```bash
bash jetson/install_dependencies.sh
bash jetson/build.sh
```

安装需要网络和 `sudo`，会安装 ROS 2、Gazebo、编译工具及依赖。依赖源码已随包提供，必须在 ARM64 本机编译；包内没有开发机的 x86 构建产物。

构建默认按包顺序执行，每包 2 个编译任务。若内存不足，关闭当前仿真，再执行：

```bash
SENTRY_BUILD_JOBS=1 bash jetson/build.sh
```

依赖安装成功后，重新构建无需重复安装依赖。构建和仿真不要同时运行。

## 4. 启动导航定位仿真

在 Jetson 本地桌面终端、解压目录中执行：

```bash
bash jetson/run_sim.sh manual 91
```

这会打开 Gazebo 和 RViz，使用仿真激光与 IMU 定位；可在 RViz 下发 `Nav2 Goal`。`91` 为 `ROS_DOMAIN_ID`，同一仿真的终端应使用相同值。结束按 `Ctrl+C`，等待退出以保存录包和诊断。

自动运行原七目标路线一圈：

```bash
bash jetson/run_sim.sh route 91
```

路线完成后自动退出并保留录包。只检查环境：

```bash
bash jetson/run_sim.sh check
```

录包和诊断默认保存在 `~/.local/state/icd27_sentry/navigation_route_runs/` 下；若设置 `XDG_STATE_HOME` 则使用该目录。运行输出会显示本轮记录位置，目录内含 `bag/` 和 `diagnostics/index.html`。也可用 `SENTRY_ROUTE_LOG_ROOT` 指定空间充足的 SSD 目录。首次 Jetson 运行先检查 GUI 和日志，再判断路线、速度与关停是否正常。

## 模型和迁移范围

- 运行模型：`icd_sentry_original_with_sensors`，使用修复后的 `sentry_description_native` 外观与 `sentry_sensor_description` 1.0.1，保留相机、板载 IMU 和底盘 55 mm 升降。
- 完整 CAD/物理资源、地图和源码在压缩包内；历史模型包用于来源追踪，不代表当前运行入口使用历史模型。
- 仅做 ARM64 启动兼容：libusb 预加载按系统架构选择；Jetson 原生 NVIDIA/Tegra 图形检测；保留 ARM64 Livox SDK 并排除 amd64 SDK。
- 导航算法、控制参数、地图、模型物理、相机分辨率及安全门限与 0.6.0 基线一致。
- 本包只面向仿真，未配置真机传感器 IP、实测外参、底盘通信和实测地图。

部署变更和文件哈希见 [BUILD_INFO.json](verification/BUILD_INFO.json)，开发机检查见 [HOST_VALIDATION.json](verification/HOST_VALIDATION.json)。`target_compiled` 和 `target_run` 均为 `false`，未将开发机检查写成 Jetson 实测。

## 常见情况

| 现象 | 处理 |
| --- | --- |
| 提示需要 ARM64 或 Ubuntu 22.04 | 检查实际设备与系统；此包需要匹配环境。 |
| ARM 源找不到 `libignition-gazebo6-dev` | 安装脚本会停止。按详细说明中的 Fortress 官方源码安装资料准备依赖；不要换成 Gazebo Classic 或 Harmonic。 |
| `DISPLAY` 为空或 OpenGL 检查失败 | 在 Jetson 本地桌面终端运行，检查显示会话及 NVIDIA/Tegra 硬件渲染；不需要桌面 PRIME 或 `nvidia-smi`。 |
| 编译进程被系统杀掉 | 关闭仿真和其他高内存程序，使用 `SENTRY_BUILD_JOBS=1 bash jetson/build.sh` 重试。 |
| 提示磁盘不足 | 为完整录包准备足够空间，再运行；保留失败日志便于排查。 |
| 下载 ZIP 后没有 `src/` | 导航源码在 Release 内具名的完整 `.tar.gz` 包；手机视觉源码位于 `phone_autoaim/src/`。 |

## 版本和许可

本次发行 **`v0.6.0-jetson.1`**，基于导航正式版 **`v0.6.0`**；基线提交为 `9f78a31fb26d039251378bc09f4fa8865df0bcda`。

各组件保留上游代码许可、模型元数据和导入追踪记录。CAD 含 `Proprietary` / `LicenseRef-UserProvided-CAD` 等标记；公开下载不代表将 CAD 重新授权为 MIT、Apache 或其他开源许可。详见 [许可与来源说明](LICENSE.md)。
