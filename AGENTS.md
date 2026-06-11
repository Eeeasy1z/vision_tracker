# Vision Tracker — 项目指南

## 项目概述

MaixCAM 上的 A4 UV 纸圆心视觉追踪器（2025 电赛 E 题）。  
YOLOv5 检测 A4 纸外框 → 透视校正 → 圆心定位 → 第三圆路径生成。

## 硬件与部署

| 信息 | 值 |
|------|-----|
| 目标设备 | MaixCAM / MaixCAM2 / MaixCAM-Pro |
| 设备 IP | `10.243.30.1` |
| 部署方式 | `scp config.py tracker.py root@10.243.30.1:/maixapp/vision_tracker/` → MaixVision 运行 |
| 模型来源 | [MaixHub Model Zoo 1159](https://maixhub.com/model/zoo/1159) |
| 录屏导出 | 见 `tools/录屏导出步骤.md` |

## 技术栈

- **运行时**: MaixPy v4 (`maix.camera`, `maix.display`, `maix.image`, `maix.nn`, `maix.time`)
- **视觉**: OpenCV (`cv2`) — 自适应二值化、轮廓查找、透视变换、霍夫圆检测
- **数值**: NumPy
- **AI**: YOLOv5 (`model_3356.mud`, 仅检测 `rect` 一类)

## 运行命令

```bash
# 本地调试（需要模拟环境）
python vision_tracker/main.py

# 部署到设备
scp vision_tracker/config.py vision_tracker/tracker.py root@10.243.30.1:/maixapp/vision_tracker/
# 然后用 MaixVision IDE 打开 vision_tracker/main.py → 运行
```

## 架构

```
config.py            ← 所有可调参数（TrackerConfig 类）
tracker.py           ← VisionTracker 核心类（视觉流水线）
gimbal_tracker.py    ← GimbalTracker（PID + 云台控制）
drivers/
  serial_bus.py      ← 串口总线单例（TX-only）
  stepper.py         ← ZDT_X42S 步进电机驱动
gimbal/
  types.py           ← 硬件参数与枚举
  axis.py            ← GimbalAxis 单轴角度控制
  gimbal.py          ← Gimbal 双轴协调器
main.py              ← 入口（detect 模式 / track 模式）
__init__.py          ← 导出所有核心类
```

## 运行模式

```bash
# 纯视觉检测（无需云台）
python vision_tracker/main.py detect

# 视觉追踪 + 云台锁定
python vision_tracker/main.py track
```

## 核心流水线（tracker.py）

1. 摄像头采集 → 2. YOLO 检测 A4 框 → 3. ROI 裁切（外扩 padding）
4. 灰度 + `adaptiveThreshold` 二值化 → 5. `floodFill` 提取白色内轮廓
6. `findContours` + `approxPolyDP` 找四边形 → 7. 透视变换到标准正视图
8. (可选) `HoughCircles` 精确定位圆心 → 9. 反算回原图坐标 → 10. 生成第三圆路径点

## 关键约定

- **共享内存绘图**: `image.image2cv(img, False, False)` 返回共享内存 cv2 对象，cv2 操作自动同步到 Maix Image
- **坐标映射链**: 裁切坐标 → AI图坐标 (`+ crop_ai_rect 偏移`) → 原图坐标 (`× img_ai_scale`)
- **可调配置**: 所有参数在 `config.py` 的 `TrackerConfig` 类中，改参数不碰核心逻辑
- **四点排序**: `sum(axis=1)` 最小=左上、最大=右下；`diff(axis=1)`(y-x) 最大=左下、最小=右上
- **标准图比例**: A4 29.7×21cm, 白色内框 17.4cm, 圆圈间距 2cm → 2/17.4 ≈ 0.11494

## 模型

- 类型: YOLOv5, 输入 `rgb`, scale=1/255, anchors 见 `model_3356.mud`
- 模型文件 (`*.cvimodel`) 不纳入 git（已在 `.gitignore` 中排除）
- 摄像头默认 448×448, 支持 `HIRES_MODE` 高分辨率模式

## 视频数据集工具

`tools/extract_frames.py` — 从比赛录制视频中抽帧，中心裁切为正方形，制作标注数据集：

```bash
python tools/extract_frames.py -i "*.mp4" -o ./dataset/images -r 5 -s 320
```
