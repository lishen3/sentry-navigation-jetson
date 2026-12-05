# 0.6.0 Jetson 独立优化副本 · opt.1

本目录从原 Jetson 0.6.0 部署源码包独立复制，版本标识 `0.6.0-jetson-opt.1`。原工程与原部署包保持原位。此版本是性能优化候选，尚未完成 Jetson 编译、仿真实跑或正式路线验收。

## 已实现

- 自动路线默认关闭 Gazebo GUI 和 RViz，使用 Fortress EGL 无界面传感器渲染；手动模式只打开 RViz，仍能用 Nav2 Goal。
- 默认关闭工业相机成像与对应图像/相机信息桥接；保留相机支架、镜头和全部视觉网格。Livox、二维雷达、IMU、碰撞、质量、惯量、关节、摩擦、升降与地图不变。
- 保留现有复杂 CAD 模型的无损合批缓存；自动模式免除窗口绘制。没有把模型改成盒子，也没有降低用于 GPU 雷达的场景几何精度。
- OpenMP 工作线程空闲时被动等待：`OMP_WAIT_POLICY=PASSIVE`、`GOMP_SPINCOUNT=0`。配准线程数量、点数、采样精度、迭代上限、更新周期、控制参数与 `sensor_pose_timeout: 0.22` 不变。
- 监测节点对完整代价地图使用原始序列化消息确认到达，不再为计数解码整张地图；关节消息继续完整解码并检查升降关节有效性。健康门限不变。
- 默认核心录包保留原始雷达、IMU、TF、里程计、关节、控制、保护诊断、地图等；只省去 `cloud_registered`、`registered_scan`、`sensor_scan` 三路派生点云的存储。它们仍正常发布给定位和导航。完整录包可恢复，既有 SQLite 缓存与存储策略不变。
- 每轮 `recording_manifest.json` 明确记录录包模式、排除话题和相机状态。核心/无界面/关相机记录不能冒充原 GUI/59话题条件的正式验收。

## Jetson 使用

将整个目录或同名压缩包复制到 Jetson，解压到独立目录，不覆盖原安装。需要 Ubuntu 22.04、ROS 2 Humble、Gazebo Fortress 6 与 NVIDIA/Tegra 图形驱动。

```bash
cd sentry-navigation-0.6.0-jetson-optimized
python3 jetson/verify_bundle.py
# 仅首次准备依赖时执行：
bash jetson/install_dependencies.sh
bash jetson/build.sh

# 手动：只开 RViz，关闭相机成像，核心录包
bash jetson/run_sim.sh manual 91

# 自动原七目标：无窗口，关闭相机成像，核心录包
bash jetson/run_sim.sh route 91
```

同一机器同时运行原版与副本时应使用不同的 ROS_DOMAIN_ID；不要同时运行两套来做性能比较。仍会保存每轮 bag 和退出诊断。默认日志目录沿用原包，可用 `SENTRY_ROUTE_LOG_ROOT` 区分两版记录。

## 恢复显示或完整录包

```bash
# 仅恢复完整录包，雷达与算法不变
bash jetson/run_sim.sh route 91 --recording=full

# 打开 Gazebo、RViz、原1280×720/15Hz相机和完整录包
bash jetson/run_sim.sh manual 91 --ui=full --camera=on --recording=full

# 手动模式也完全无窗口；目标由外部 ROS 工具下发
bash jetson/run_sim.sh manual 91 --ui=none
```

本版新模式通过 `jetson/run_sim.sh` 启用；直接使用根目录原启动脚本时默认沿用全量录包和原相机设置。若目标驱动不支持 EGL，可显式设置 `SENTRY_HEADLESS_RENDERING=0`，通过本地 X11 显示提供传感器渲染；不要用软件渲染代替 NVIDIA 驱动。

## 已验证与边界

开发机完成：15项新增回归、3项既有健康判断检查、全部 Python 语法检查、修改过的 shell 语法检查；仿真启动包与监测包独立 overlay 构建成功，安装后的 launch 参数枚举成功。模型回归使用正式0.6.0生成的真实 SDF，证明关相机只删除相机 sensor 节点，其他所有元素保持等价。

局部微基准：4秒 OpenMP 等待夹具的CPU时间从约0.959秒降至0.006秒，输出一致；这是线程等待夹具，不是整套导航提速。地图到达监测省去单张约749KB CDR解码。正式第一圈原bag中，三路派生点云共约138MB，占全部序列化载荷3.96%；省存储比例不等于提速比例。

SQLite32KB页面/32MB缓存方案在三次本地测试中没有稳定CPU收益，已撤回，配置仅保留在 `jetson/optimization/rejected_sqlite.yaml` 作为实验记录，启动器不会加载它。

未验证：Jetson ARM64构建、GPU/EGL启动、功耗/温度、实际点云频率、全路线运动指标。本机工具环境没有GPU设备，不能宣称恢复20Hz，也不能把原0.6.0五圈验收结果算作本副本的新验收。

## 复现检查

```bash
source /opt/ros/humble/setup.bash
PYTHONDONTWRITEBYTECODE=1 python3 -m pytest -q -p no:cacheprovider jetson/optimization/test_optimization.py
python3 jetson/optimization/benchmark_local.py
```

微基准需要 g++、OpenMP 与 ROS Python 库，只在临时目录写合成bag并校验全部消息和时间戳；不启动机器人。运行微基准会覆盖本地结果文件，随后整包SHA校验会正确报告结果文件发生变化。

详细记录：`jetson/optimization/LOCAL_BENCHMARK.json`、`RECORDING_PAYLOAD_INVENTORY.json`、`VALIDATION.json`。原文件快照与改动清单见 `BASELINE_SHA256.json` 和 `CHANGES.json`。许可和CAD来源沿用原包 `third_party/` 与原模型元数据，未改变授权。
