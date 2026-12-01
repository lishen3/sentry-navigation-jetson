# 哨兵导航定位0.6.0：Jetson Orin NX16GB仿真迁移包

这是完整Gazebo仿真源码包，暂不连接实机雷达、IMU或底盘。基线为已发布v0.6.0；模型为`icd_sentry_original_with_sensors`，保留相机、板载IMU、原底盘和55mm升降。地图、物理/CAD资源、Point-LIO、重定位、Nav2与依赖源码均随包提供。

## 适用环境

- Jetson Orin NX16GB，ARM64；Ubuntu22.04、ROS2 Humble、Gazebo Fortress6。JetPack版本请在目标机用`cat /etc/os-release`及`cat /etc/nv_tegra_release`核对。此脚本不刷机、不升级JetPack、不替换NVIDIA驱动。
- 本地桌面终端及可用的NVIDIA/Tegra OpenGL。Jetson使用原生GPU，不依赖桌面PRIME或nvidia-smi。
- 建议SSD保留至少20GB用于依赖、编译与录包；运行入口要求至少8GiB可用空间。

## 解压后执行（在Jetson上）

```bash
cd sentry-navigation-0.6.0-jetson-orin-nx16g
python3 jetson/verify_bundle.py
bash jetson/install_dependencies.sh
bash jetson/build.sh
bash jetson/run_sim.sh manual 91
```

手动模式打开Gazebo和RViz，定位使用仿真激光/IMU，可在RViz下发Nav2 Goal。结束按Ctrl+C，保存录包并生成诊断。

自动跑原七目标一圈：

```bash
bash jetson/run_sim.sh route 91
```

自动模式跑完关闭窗口并保留录包。查看依赖/显示/安装环境：`bash jetson/run_sim.sh check`。只需重新构建时无需重新安装依赖。构建默认单包顺序、每包2编译任务，使用`SENTRY_BUILD_JOBS=1 bash jetson/build.sh`可进一步降低内存占用。构建与运行不要同时进行。

## 迁移内容与验证边界

- ARM64本机编译，不携带开发机build/install/log或历史运行数据。Livox厂商ARM64 SDK保留，amd64 SDK不随此目标包提供；此SDK只是编译依赖，仿真无需真实雷达。
- 修正4处x86专用libusb预加载路径，按运行Python的MULTIARCH选系统库；Jetson图形探针改为直接检查NVIDIA/Tegra，不设置PRIME卸载。
- 不修改0.6.0导航/定位算法、地图、物理、相机分辨率、速度或安全门限。部署差异及原始/适配文件SHA见`jetson/BUILD_INFO.json`。
- 开发机v0.6.0连续5圈验证不等于Jetson验收。本包在开发机检查文件完整性、ARM库架构和启动适配；未在你的Jetson上编译或实跑，不能保证同样墙钟速度。
- 默认是仿真。实机传感器IP、外参、底盘通信与实测地图本次不配置。

Fortress对ARM属于best-effort平台。如果目标机软件源缺少Fortress6依赖，安装脚本会明确停止；不要把本包换成不兼容的Gazebo Classic或Harmonic。官方资料：

- ROS2 Humble Ubuntu安装：https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html
- JetPack6.2环境：https://docs.nvidia.com/jetson/jetpack/6.2/introduction/index.html
- Fortress平台与源码安装：https://gazebosim.org/docs/fortress/install/ 、https://gazebosim.org/docs/fortress/install_ubuntu_src/
- 厂商SDK来源/许可及原始CAD说明保留在各包、vendor和third_party目录。
