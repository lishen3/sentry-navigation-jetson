# 许可与来源说明

本仓库用于分发 Jetson 仿真源码包及部署说明，不对压缩包内所有代码、模型和第三方库授予统一的开源许可。

- 各 ROS 包和依赖保留其 `LICENSE`、`LICENSE.txt`、`COPYING`、`package.xml` 中的原有许可及版权说明。请同时查看具体包内文件。
- `src/icd27_sentry-20261029/LICENSE` 为 Apache License 2.0；这不覆盖其他组件各自的许可，也不改变模型权利声明。
- `sentry_description_100086` 保留 `Proprietary` 元数据。`sentry_description_native`、`sentry_sensor_description` 和 `sentry_native_saved_assembly` 保留用户提供 CAD 的 `LicenseRef` 标记，没有为 CAD 新增开源授权。
- CAD 来源和原始文件哈希保留在压缩包 `third_party/`、各模型包的说明、报告及锁定文件中。100086 历史导入来源为 `lishen3/sentry-real-robot`，提交 `6778779eb990f3c94da45d54f1f8b2ca0b3ddc97`。
- Livox 驱动及 SDK、Ruckig、small_gicp、RapidJSON、IKFoM 和其他依赖按其原有许可及声明使用。本包只保留 Livox ARM64 SDK，不含 amd64 SDK。

本部署包按仓库所有者要求公开分发；公开分发不表示为未明确授权的部分补充复制、修改、再分发或商业使用许可。未明确授予的权利仍归各权利人。

基线和部署修改记录见 `verification/BUILD_INFO.json`；具体组件说明以压缩包内文件为准。
