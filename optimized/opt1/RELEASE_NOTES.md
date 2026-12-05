# 0.6.0 Jetson 独立优化副本 opt.1

面向 Orin NX 16GB / Ubuntu 22.04 / ROS 2 Humble / Gazebo Fortress 6。与原 `v0.6.0-jetson.1` 并存，原包和原代码保留。

- 自动路线默认无窗口；手动模式只打开 RViz。
- 默认关闭相机成像；保留全部几何、雷达参数、IMU、碰撞、质量、惯量、摩擦与升降。
- OpenMP空闲工作线程改为被动等待，配准精度、线程数量、周期和 `sensor_pose_timeout: 0.22` 不变。
- 监测完整代价地图时只统计原始消息到达，保留关节有效性与原健康门限。
- 默认核心录包保留原始雷达/IMU、TF、里程计、关节、控制、安全诊断与地图，仅省去三路派生点云的重复存储；`--recording=full` 可恢复完整话题。

## 下载与使用

下载附件 `sentry-navigation-0.6.0-jetson-optimized.tar.gz` 和同名 `.sha256`。GitHub 自动生成的 Source code 包只含分发文档、验证信息与源码补丁，不是完整导航工作区。

```bash
curl -fL --retry 3 -O https://github.com/lishen3/sentry-navigation-jetson/releases/download/v0.6.0-jetson-opt.1/sentry-navigation-0.6.0-jetson-optimized.tar.gz
curl -fL --retry 3 -O https://github.com/lishen3/sentry-navigation-jetson/releases/download/v0.6.0-jetson-opt.1/sentry-navigation-0.6.0-jetson-optimized.tar.gz.sha256
sha256sum -c sentry-navigation-0.6.0-jetson-optimized.tar.gz.sha256
tar -xzf sentry-navigation-0.6.0-jetson-optimized.tar.gz
cd sentry-navigation-0.6.0-jetson-optimized
python3 jetson/verify_bundle.py
# 已装好原版依赖时可跳过依赖安装
# bash jetson/install_dependencies.sh
bash jetson/build.sh
bash jetson/run_sim.sh manual 91
# 自动原七目标路线，无窗口：
# bash jetson/run_sim.sh route 91
# 恢复窗口、相机和完整录包：
# bash jetson/run_sim.sh manual 91 --ui=full --camera=on --recording=full
```

## 验证范围

开发机通过18项检查、两个受影响包的独立overlay构建、安装后launch参数枚举、全部2383个归档文件哈希核验；原部署包2370个文件哈希保持不变。

**尚未在 Jetson ARM64 编译或实跑，也没有新的正式路线验收，故标为预发布。未承诺达到20Hz。** 核心录包/无界面/关相机条件不能冒充原GUI/59话题正式验收。

本地局部微基准和历史bag载荷清单随包保留，只说明对应子系统；三路派生点云占历史第一圈序列化载荷约3.96%，不等于整体提速比例。SQLite参数试验无稳定收益，已撤回，不会加载。

完整部署说明：[优化版README](https://github.com/lishen3/sentry-navigation-jetson/blob/v0.6.0-jetson-opt.1/optimized/opt1/README.md)。各组件许可和CAD来源标记沿用原包，不变更授权。

SHA-256：`bd4ed91432c3f50ac66b5bbd49c769f29597df7c32259a1a5024545d96cd2eb2`
