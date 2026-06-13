"""
A4 UV 纸圆心追踪 — 配置文件
=================================

所有可调参数集中在此文件，方便针对不同比赛场景快速调参。
修改后直接生效，无需改动核心逻辑代码。
"""


class TrackerConfig:
    """视觉追踪器参数配置"""

    # ==================== 摄像头 ====================
    CAM_W: int = 448              # 采集宽度（像素）
    CAM_H: int = 448              # 采集高度（像素）
    CAM_BUFF_NUM: int = 1         # 缓冲区数量：1=低延迟，2=略高帧率

    # ==================== AI 检测模型 ====================
    MODEL_PATH: str = "/root/models/model_3356.mud"     # YOLOv5 模型路径
    MODEL_ALT_PATH: str = "model/model_3356.mud"        # 备用路径（当前目录下）
    MODEL_DUAL_BUFF: bool = True   # 双缓冲模式：开启后帧率+1，延迟+1
    CONF_TH: float = 0.5           # 检测置信度阈值
    IOU_TH: float = 0.45           # NMS 交并比阈值

    # ==================== 高分辨率模式 ====================
    # 开启后摄像头用高分辨率采集 → resize 到模型输入做 AI 检测。
    # 透视变换用高分辨率原图，检测更精准，但帧率会降低。
    HIRES_MODE: bool = False
    HIGH_RES: int = 448            # 高分辨率采集尺寸（宽高相等）

    # ==================== 图像处理参数 ====================
    CROP_PADDING: int = 12         # ROI 裁切时的外扩像素，确保整个 A4 框在检测区内
    RECT_MIN_LIMIT: int = 12       # 有效四边形的最小边长，过滤误检
    STD_FROM_WHITE_RECT: bool = True  # True=裁切 A4 白色内区域（更精准）
                                      # False=裁切整个 A4 黑框区域（稍快）
    STD_RES: list = None           # 标准正视图分辨率 [w, h]，见 __init__
    FIND_CIRCLE: bool = False      # 是否用霍夫圆检测精确定位圆心
                                   # A4 纸制作标准、圆心在正中央时无需开启
    CIRCLE_NUM_POINTS: int = 50    # 第三圆路径采样点数，越大越平滑（用于循迹）

    # ==================== 显示控制 ====================
    DRAW_ERR_LINE: bool = True     # 绘制圆心→画面中心的误差连线（~1ms）
    DRAW_ERR_MSG: bool = False     # 绘制误差数值+FPS（~7ms，较耗时）
    DRAW_CIRCLE: bool = False       # 绘制第三圆路径点（较耗时，慎用）
    DRAW_RECT: bool = False        # 绘制 AI 检测框

    def __init__(self):
        if self.STD_RES is None:
            # A4 纸尺寸 29.7×21cm，按比例换算标准图分辨率
            self.STD_RES = [int(29.7 / 21 * 80), 80]
