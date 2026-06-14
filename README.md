# Vision Tracker

MaixCAM 上的 A4 UV 纸圆心视觉追踪器（2025 电赛 E 题）。  
YOLOv5 检测 A4 纸外框 → 透视校正 → 圆心定位 → PID 视觉伺服闭环 → 步进电机云台追圆。

## 项目结构

```
vision_tracker/
  config.py              ← 全部可调参数（TrackerConfig + ServoConfig）
  main.py                ← 入口（MaixVision IDE 运行此文件）
  __init__.py            ← 包导出
  tracking/              ← 视觉追踪核心（VisionTracker）
    tracker.py
  servoing/              ← PID 视觉伺服控制器（VisualServo）
    visual_servo.py
  gimbal/                ← 二维云台控制（Gimbal，双轴多机同步）
    gimbal.py
    config.py
  zdt_stepper/           ← ZDT_X42S 步进电机驱动（62 API 方法）
    stepper.py
    protocol.py
    types.py
    exceptions.py
tools/
  extract_frames.py      ← 从比赛录屏中抽帧制作数据集
  录屏导出步骤.md
stepper_control/         ← 步进电机驱动独立示例（移植模板，非部署用）
```

## 视觉流水线

```
摄像头采集 → YOLO 检测 A4 框 → ROI 裁切（外扩 padding）
  → 灰度 + adaptiveThreshold 二值化
  → floodFill 提取白色内轮廓
  → findContours + approxPolyDP 找四边形
  → 四点排序 → 透视变换到标准正视图
  → (可选) HoughCircles 精确定位圆心
  → 反算回原图 → 计算像素误差 → 返回 result
```

## 伺服闭环

```
VisionTracker.process() ──→ [err_x, err_y] 像素误差
                               ↓
                         VisualServo PID 控制器
                          （P + I + D 抗饱和限幅）
                               ↓
                         Gimbal.set_speed()
                          （Yaw/Pitch 多机同步）
                               ↓
                         云台追圆 ←── 相机画面更新
```

**PID 公式**（每轴独立）：

$$\begin{align*}
\text{integral} &+{}= \text{error} \times dt \quad (\text{限幅}) \\
\text{derivative} &= \frac{\text{error} - \text{prev\_error}}{dt} \\
\text{output} &= K_p \times \text{error} + K_i \times \text{integral} + K_d \times \text{derivative} \\
\text{output} &= \text{clamp}(output, -\text{max\_speed}, \text{max\_speed})
\end{align*}$$

## 配置说明

所有参数集中在 `config.py` 的两个类中，运行时修改即时生效：

### TrackerConfig — 视觉参数

| 参数 | 默认值 | 说明 |
|------|--------|------|
| `CAM_W / CAM_H` | 448 | 采集分辨率 |
| `CONF_TH` | 0.5 | YOLO 置信度阈值 |
| `IOU_TH` | 0.45 | NMS 交并比阈值 |
| `HIRES_MODE` | False | 高分辨率模式开关 |
| `CROP_PADDING` | 12 | ROI 外扩像素 |
| `FIND_CIRCLE` | False | 霍夫圆检测精定位 |
| `show_fps` | True | 终端 FPS 打印 |

### ServoConfig — PID 参数

| 参数 | 默认值 | 说明 |
|------|--------|------|
| `kp_yaw / kp_pitch` | 1.0 / 0.5 | 比例系数 (RPM/px) |
| `ki_yaw / ki_pitch` | 0.0 | 积分系数（消静差） |
| `kd_yaw / kd_pitch` | 0.6 / 0.3 | 微分系数（抑超调） |
| `max_speed` | 100 | 最大输出转速 (RPM) |
| `integral_limit` | 500 | 积分抗饱和限幅 |
| `dead_zone_px` | 2 | 死区阈值 (px) |
| `invert_yaw` | False | Yaw 方向取反 |
| `invert_pitch` | True | Pitch 方向取反 |
| `debug_log` | False | PID 各分量调试输出 |

## 快速开始

### 1. 下载模型

从 [MaixHub Model Zoo 1159](https://maixhub.com/model/zoo/1159) 下载 YOLOv5 模型（检测 `rect` 一类），放到设备 `/root/models/model_3356.mud`。

### 2. 部署到设备

```bash
# 上传项目
scp -r vision_tracker/ root@10.243.30.1:/maixapp/

# 上传模型（如果还没上传）
scp model_3356.cvimodel root@10.243.30.1:/root/models/
```

### 3. 运行

用 **MaixVision IDE** 打开设备上的 `/maixapp/vision_tracker/main.py` → 点击运行。

### 硬件接线

| MaixCAM Pro | 步进电机总线 |
|-------------|-------------|
| A16 (UART0_TX) | RX |
| A17 (UART0_RX) | TX |
| GND | GND |

> 云台结构：Yaw 电机地址=1（10:1 减速比），Pitch 电机地址=2（5:1 减速比）

## 硬件要求

| 设备 | 说明 |
|------|------|
| MaixCAM / MaixCAM2 / MaixCAM-Pro | 主控板，运行 MaixPy v4 |
| ZDT_X42S 步进电机 ×2 | 闭环步进，TTL 串口，Emm 固件 V2.0.0+ |
| A4 UV 纸 | 自制标定板：黑框 21cm，白色内区域 17.4cm，圆圈间距 2cm |

## 坐标约定

- **坐标映射链**: 裁切坐标 → AI 图坐标（加 `crop_ai_rect` 偏移）→ 原图坐标（乘 `img_ai_scale`）
- **四点排序**: `sum(axis=1)` 最小=左上、最大=右下；`diff(axis=1)`（y-x）最大=左下、最小=右上
- **共享内存绘图**: `image.image2cv(img, False, False)` 返回共享内存 cv2 对象，cv2 操作自动同步到 Maix Image

## 开发参考

- `stepper_control/` 目录包含完整的步进电机驱动独立工程，含 63 个单元测试，可作为 PC 调试的移植模板
- 云台控制采用**多机同步**机制：先分别缓存命令（`sync_flag=1`），再通过广播地址 `0x00` 发送 `FF 66` 触发同步启动
