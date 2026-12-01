# 手机图片装甲板测试版：110×60mm

> 来源仓库的历史说明，部分命令与依赖只适用于原电脑。Jetson 部署请以 [本目录新版说明](../README.md)为准；本页中的电脑性能/采集结果不是 Jetson 实测。

专用入口 `start_phone_armor.sh`，尺寸来源为 `src/sentry_real_vision/config/phone_detector.yaml`。按用户最终测量采用两根灯条中心距110mm、单根灯条上下端点长度60mm；标准入口继续为135×55mm。相机原始分辨率、内参不随装甲尺寸修改。

```bash
cd /home/piaosen/文档/ChatGPT/shaobing/sentry-autonomy
./start_phone_armor.sh --color both
```

默认同济手机版启动后，终端每0.5秒显示已有计算结果的 `pitch` 和 `yaw`，单位为度（deg），pitch 向上为负，与预览窗口一致。例如 `[PHONE] pitch=-2.350 deg yaw=+1.200 deg | tracking`。等待识别、没有有效角度候选或输入超时时显示 `pitch=-- yaw=--` 及对应状态，不把旧角度当作当前结果。直接重启上述入口即可生效，无需重新构建。

终端还显示 `accepted`（本帧经过筛选及PnP后保留的装甲数）。`confirming target` 表示尚未连续匹配足够帧数；`no accepted armor` 表示本帧没有保留的装甲；`prediction-only` 表示当前角度来自短时预测，本帧没有匹配观测；`observation expired` 表示观测已超过250ms。这里的pitch/yaw是原链路的预测弹道候选，不是实测云台反馈，也不是装甲板自身的朝向。详见 [2026-11-29 手机测试诊断](PHONE_DIAGNOSTICS_20261129.md)。

v0.5.1起手机专用入口默认同济传统灯条+tiny_resnet分类→PnP→单板EKF跟踪→预测→重力弹道，画面标明tongji、phone、110×60mm、跟踪状态和候选角度。Q/ESC、关闭窗口或Ctrl+C退出保存。后台停止 `./start_phone_armor.sh --stop`。共用相机和域218会话锁，切换标准/手机/后端前先结束上一轮。

1. 固定手机缩放，实际量得中心距110mm、灯条长度60mm；缩放变化会直接改变测距尺度。
2. 以相机预览为准：两条灯条分居左右、近似竖直，中央图案朝正。当前测试是哨兵图案，输出sentry/guard属于哨兵类别；不要把图案倒置或把灯条摆在上下。避免屏幕反光与过曝。
3. 显示R为相机光心到图案中心的米制距离，XYZ为右/下/前。用实际光心到屏幕距离核对。原图片透视和灯条端点测量误差也会影响结果。
4. 可调曝光，例如 `--exposure-us 5000 --gain-db 6`，需结合屏幕亮度；复用现有相机时保留原曝光设置。

手机是单块平面图案，不能代表完整旋转机器人的多装甲模型。2026-11-29零半径验证后，同济手机入口显式设置 `single_plate_radius_m=0.0`，使用不包含虚拟旋转中心的单板点模型；启动终端显示 `PHONE TRACKING: single-plate point model | radius=0.000 m`。标准装甲入口保持原配置。默认固定相机测试参考系只用于软件观察，移动相机或云台需要实测外参和时间匹配的姿态反馈；没有发往电控的动作命令。

这项修改位于启动脚本，无需重新编译。已完成同一批历史观测的离线对照及一轮15秒相机采集；采集共157条状态，半径始终为零，未出现原来的十几米级估计发散。仍有检测丢失和最大约20.8cm的匹配观测残差，不代表测距/角度精度已通过验收。证据见 `evidence/phone_20261129/zero_radius_validation.json`，详细边界见诊断文档的零半径验证一节。

2026-11-30新增手机传统检测器的显式HSV对照模式：

```bash
./start_phone_armor.sh --color both --lightbar-preprocessing hsv --record-images --duration 15
```

HSV模式每帧只转换一次HSV，使用V通道二值化及色相投票；饱和度低于60的像素不投票，无票或红蓝票相等的轮廓不当作红色。局部ROI修正复用对应ROI的HSV。这个功能包含C++修改，更新后需要重编译 `sentry_tongji_autoaim`。

默认仍为 `--lightbar-preprocessing gray`，原启动指令继续使用灰度+BGR颜色求和。原因是同一组36张原图离线对照中，灰度有13张保留检测，HSV仅4张，尚不支持升为默认；这不是带标注识别准确率。HSV模式只允许同济、phone、traditional组合，YOLO及北极熊入口不启用。详见 [HSV适配与验证记录](PHONE_HSV_20261130.md)。

手机数据存入 `runs/tongji_phone_<时间>/`，默认保存带框JPEG、状态、内参、日志和bag；`--record-images`额外录原始图。本机已用实际手机画面识别出guard/sentry，并产生跟踪和预测弹道候选；15秒诊断窗口收到92条有目标状态、63条tracking、74条弹道候选。手持晃动仍会短暂丢失；未验收实际手机距离误差或实物装甲准确率，见evidence/v0.5.1。

旧北极熊手机版：`./start_phone_armor.sh --engine polarbear`，继续使用110×60mm PnP、原MLP及B二值图快捷键，数据目录仍为phone_armor。新同济窗口不支持B快捷键。详细计算/反馈约定见 [同济链路](TONGJI_AUTOAIM.md)，通用参数见 [真机视觉](REAL_VISION.md)。

原YOLO11对当前手机图案没有达到0.7置信度，传统模式在图案朝正时识别成功；切换没有降低门限、改变权重或修改相机内参。需要对照YOLO时执行 `./start_phone_armor.sh --detector yolo11`，切换前结束旧会话。
