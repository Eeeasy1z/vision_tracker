"""
A4 UV 纸圆心视觉追踪器 — 核心模块
====================================

移植自 sipeed/MaixPy 官方 2025 电赛 E 题视觉例程 find_circle.py。
仅保留视觉处理流水线，移除激光检测、PID 控制等无关逻辑。

流程概述:
  采集 → YOLO 检测 A4 框 → ROI 裁切 → 灰度+二值化
  → 洪泛找白色内轮廓 → 四点定位 → 透视校正 → (可选)霍夫圆检测
  → 圆心反算回原图 → 生成第三圆路径点 → 返回结果

依赖:
  - MaixPy v4 (camera, display, image, nn, time)
  - OpenCV (cv2) — 自适应二值化、轮廓查找、透视变换、霍夫圆检测
  - NumPy

硬件: MaixCAM / MaixCAM2 / MaixCAM-Pro
"""

from maix import camera, image, nn, time
import cv2
import numpy as np
import os
import sys

from config import TrackerConfig


class VisionTracker:
    """A4 UV 纸圆心视觉追踪器

    用法:
        tracker = VisionTracker()
        while True:
            result = tracker.process(debug=True)
            disp.show(result["img"])
            print(result["err"])          # 用于 PID 控制的误差值
            print(result["updated"])      # 是否成功检测

    返回的 result 字典:
        "center"        : [x, y]           圆心在原图坐标
        "center_pos"    : [cx, cy]         画面中心坐标
        "err"           : [dx, dy]         圆心相对画面中心的误差
        "circle3_points": [[x,y], ...]     第三圆路径点（原图坐标，N×2）
        "updated"       : bool             本轮是否成功检测并更新
        "img"           : image.Image      带绘制结果的图像
    """

    def __init__(self, config: TrackerConfig = None):
        """
        参数:
            config: TrackerConfig 实例，为 None 时使用默认配置
        """
        self.cfg = config or TrackerConfig()

        # ---------- 加载 YOLOv5 模型 ----------
        model_path = self.cfg.MODEL_PATH
        if not os.path.exists(model_path):
            alt = os.path.join(os.getcwd(), self.cfg.MODEL_ALT_PATH)
            if os.path.exists(alt):
                model_path = alt
            else:
                raise RuntimeError(
                    "找不到模型文件，请从 https://maixhub.com/model/zoo/1159 下载\n"
                    f"  方式一：放到 {self.cfg.MODEL_PATH}\n"
                    f"  方式二：放到当前目录 {alt}\n"
                )
        self.detector = nn.YOLOv5(
            model=model_path,
            dual_buff=self.cfg.MODEL_DUAL_BUFF,
        )

        # ---------- 初始化摄像头 ----------
        if self.cfg.HIRES_MODE:
            self.cam = camera.Camera(
                self.cfg.HIGH_RES, self.cfg.HIGH_RES,
                self.detector.input_format(),
                buff_num=self.cfg.CAM_BUFF_NUM,
            )
        else:
            self.cam = camera.Camera(
                self.detector.input_width(),
                self.detector.input_height(),
                self.detector.input_format(),
                buff_num=self.cfg.CAM_BUFF_NUM,
            )

        # AI 图 → 原图的坐标缩放系数（仅拉伸缩放 image.Fit.FILL 有效）
        self.img_ai_scale = [
            self.cam.width() / self.detector.input_width(),
            self.cam.height() / self.detector.input_height(),
        ]

        # ---------- 状态变量 ----------
        self.center_pos = [self.cam.width() // 2,
                           self.cam.height() // 2]   # 画面中心
        self.last_center = self.center_pos[:]         # 上一次圆心
        self.err_center = [0, 0]                      # 误差
        self.last_circle3_points = []                 # 第三圆路径点
        self.updated = False                          # 本轮更新标记

        # 内部计时
        self._t = time.ticks_ms()

    # ------------------------------------------------------------------
    #  公开接口
    # ------------------------------------------------------------------

    def get_resolution(self) -> list:
        """返回摄像头分辨率 [width, height]"""
        return [self.cam.width(), self.cam.height()]

    def process(self, debug: bool = False) -> dict:
        """执行一次完整的视觉处理流水线

        参数:
            debug: 是否在返回的图像上绘制调试信息

        返回:
            见类文档说明的 result 字典
        """
        self.updated = False

        # ================================================================
        # 步骤1 : 采集图像
        # ================================================================
        img = self.cam.read()

        # ================================================================
        # 步骤2 : 缩放至模型输入尺寸
        # ================================================================
        if self.cfg.HIRES_MODE:
            img_ai = img.resize(self.detector.input_width(),
                                self.detector.input_height())
        else:
            img_ai = img   # 同一对象，画在一个上等于画在两个上

        # ================================================================
        # 步骤3 : YOLOv5 检测 A4 纸外框
        # ================================================================
        objs = self.detector.detect(
            img_ai,
            conf_th=self.cfg.CONF_TH,
            iou_th=self.cfg.IOU_TH,
        )

        # 选取面积最大的目标
        max_idx, max_s = -1, 0
        for i, obj in enumerate(objs):
            s = obj.w * obj.h
            if s > max_s:
                max_s, max_idx = s, i

        # 初始化绘制需要用到（但不一定赋值）的变量
        approx = None
        corners_show = []   # 四个角点（原图坐标），用于调试绘制

        if max_idx >= 0:
            obj = objs[max_idx]

            # ============================================================
            # 步骤4 : 裁切 ROI（外扩 padding，确保黑框完整）
            # ============================================================
            w = obj.w + self.cfg.CROP_PADDING * 2
            h = obj.h + self.cfg.CROP_PADDING * 2
            w = w + 1 if w % 2 != 0 else w
            h = h + 1 if h % 2 != 0 else h
            x = obj.x - self.cfg.CROP_PADDING
            y = obj.y - self.cfg.CROP_PADDING

            # 边界约束
            if x < 0:
                w += x
                x = 0
            if y < 0:
                h += y
                y = 0
            if x + w > img_ai.width():
                w = img_ai.width() - x
            if y + h > img_ai.height():
                h = img_ai.height() - y

            crop_ai = img_ai.crop(x, y, w, h)          # Maix Image
            crop_ai_rect = [x, y, w, h]                # AI 图上的裁切区域

            # ============================================================
            # 步骤5 : 灰度 + 自适应二值化
            # ============================================================
            gray = crop_ai.to_format(image.Format.FMT_GRAYSCALE)
            gray_cv = image.image2cv(gray, False, False)

            binary = cv2.adaptiveThreshold(
                gray_cv, 255,
                cv2.ADAPTIVE_THRESH_MEAN_C,
                cv2.THRESH_BINARY_INV,
                27, 31,
            )

            # ============================================================
            # 步骤6 : 洪泛填充 — 提取白色内轮廓
            # ============================================================
            if self.cfg.STD_FROM_WHITE_RECT:
                bh, bw = binary.shape[:2]
                mask = np.zeros((bh + 2, bw + 2), np.uint8)
                # 从左上、右下两个种子点向内填充，再取反即得白色内区域
                cv2.floodFill(binary, mask, (2, 2), 255,
                              loDiff=5, upDiff=5, flags=4)
                cv2.floodFill(binary, mask, (bw - 2, bh - 2), 255,
                              loDiff=5, upDiff=5, flags=4)
                binary = cv2.bitwise_not(binary)

            # ============================================================
            # 步骤7 : 查找四边形四个角点
            # ============================================================
            rect_pts = self._find_four_corners(binary)
            if rect_pts is not None:
                rect, approx = rect_pts

                # 最小边长筛选，排除过小或畸形的四边形
                minW = min(rect[1][0] - rect[0][0],
                           rect[2][0] - rect[3][0])
                minH = min(rect[3][1] - rect[0][1],
                           rect[2][1] - rect[1][1])

                if (minH > self.cfg.RECT_MIN_LIMIT and
                        minW > self.cfg.RECT_MIN_LIMIT):
                    # ====================================================
                    # 步骤8 : 坐标映射 → 原图 → 透视变换
                    # ====================================================
                    max_w = self.cfg.STD_RES[0]
                    max_h = self.cfg.STD_RES[1]

                    # 将角点从裁切图坐标 → AI 图坐标 → 原图坐标
                    rect_map = rect.copy().astype(np.float32)
                    rect_map[:, 0] += crop_ai_rect[0]
                    rect_map[:, 1] += crop_ai_rect[1]
                    rect_map[:, 0] *= self.img_ai_scale[0]
                    rect_map[:, 1] *= self.img_ai_scale[1]

                    # 原图转 cv2（共享内存，cv2 绘图会同步到 Maix Image）
                    img_cv = image.image2cv(img, False, False)

                    # 透视变换：原图 → 标准正视图
                    dst = np.array([
                        [0, 0],
                        [max_w - 1, 0],
                        [max_w - 1, max_h - 1],
                        [0, max_h - 1],
                    ], dtype=np.float32)

                    M = cv2.getPerspectiveTransform(rect_map, dst)
                    M_inv = np.linalg.inv(M)
                    img_std_cv = cv2.warpPerspective(
                        img_cv, M, (max_w, max_h))
                    img_std = image.cv2image(img_std_cv, False, False)

                    # ====================================================
                    # 步骤9 : 计算圆圈间距
                    #
                    # A4 纸 21cm，黑框 1.8×2=3.6cm，白色区域 17.4cm，
                    # 圆圈间距 2cm。
                    #   白色内框比例: 2 / 17.4 ≈ 0.11494
                    #   含黑框比例 : 2 / 21   ≈ 0.09524
                    # ====================================================
                    if self.cfg.STD_FROM_WHITE_RECT:
                        circle_dist = int(img_std.height() * 0.1149425287356322)
                    else:
                        circle_dist = img_std.height() * 0.09523809523809523

                    if circle_dist > 0:
                        # 标准图的中心（圆圈理想位置）
                        center_std = [img_std.width() // 2,
                                      img_std.height() // 2]

                        # ================================================
                        # 步骤10 : (可选)霍夫圆检测精确定位圆心
                        # ================================================
                        if self.cfg.FIND_CIRCLE:
                            hr = self._find_circle_hough(
                                img_std_cv, center_std, circle_dist)
                            if hr is not None:
                                center_std, circle_dist = hr

                        # ================================================
                        # 步骤11 : 圆心反算回原图
                        # ================================================
                        pts = np.array([[center_std]], dtype=np.float32)
                        orig_center = cv2.perspectiveTransform(pts, M_inv)
                        orig_center = orig_center[0][0].astype(np.int32).tolist()

                        self.err_center = [
                            orig_center[0] - self.center_pos[0],
                            orig_center[1] - self.center_pos[1],
                        ]
                        self.last_center = orig_center
                        self.updated = True

                        # ================================================
                        # 步骤12 : 生成第三圆路径点
                        #
                        # 第三圈的半径 = circle_dist × 3
                        # 在标准图上生成 N 个点 → 反算回原图
                        # ================================================
                        radius = circle_dist * 3
                        angles = np.linspace(
                            0, 2 * np.pi,
                            self.cfg.CIRCLE_NUM_POINTS,
                            endpoint=False,
                        )
                        circle_pts = np.stack((
                            center_std[0] + radius * np.cos(angles),
                            center_std[1] + radius * np.sin(angles),
                        ), axis=1).astype(np.float32)  # (N, 2)
                        circle_pts = circle_pts[np.newaxis, :, :]  # (1, N, 2)

                        self.last_circle3_points = \
                            cv2.perspectiveTransform(circle_pts, M_inv)

                        # 保存角点用于调试绘制（原图坐标）
                        corners_show = rect_map.astype(np.int32).tolist()

        # ================================================================
        # 步骤13 : 调试绘制
        # ================================================================
        if debug:
            self._draw_debug(img, approx, corners_show)

        return {
            "center": self.last_center,
            "center_pos": self.center_pos,
            "err": self.err_center,
            "circle3_points": self.last_circle3_points,
            "updated": self.updated,
            "img": img,
        }

    # ------------------------------------------------------------------
    #  内部方法
    # ------------------------------------------------------------------

    @staticmethod
    def _find_four_corners(binary: np.ndarray):
        """从二值图中查找最大的四边形，返回排序后的四个角点

        参数:
            binary: 二值化图像 (H×W, uint8)

        返回:
            (rect, approx) 或 None
            - rect:   (4, 2) float32, 顺序为 [左上, 右上, 右下, 左下]
            - approx: OpenCV 多边形逼近结果
        """
        contours, _ = cv2.findContours(
            binary, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        if not contours:
            return None

        # 取面积最大的轮廓
        largest = max(contours, key=cv2.contourArea)
        epsilon = 0.02 * cv2.arcLength(largest, True)
        approx = cv2.approxPolyDP(largest, epsilon, True)

        if len(approx) != 4:
            return None

        # 四个角点排序: 左上、右上、右下、左下
        corners = approx.reshape((4, 2)).astype(np.float32)
        rect = np.zeros((4, 2), dtype=np.float32)
        s = corners.sum(axis=1)            # x+y
        rect[0] = corners[np.argmin(s)]    # 最小和 → 左上
        rect[2] = corners[np.argmax(s)]    # 最大和 → 右下
        diff = np.diff(corners, axis=1)    # y-x
        rect[3] = corners[np.argmax(diff)] # 差最大 → 左下
        rect[1] = corners[np.argmin(diff)] # 差最小 → 右上

        return rect, approx

    @staticmethod
    def _find_circle_hough(img_std_cv: np.ndarray,
                           center_std: list,
                           circle_dist: int):
        """在标准图中用霍夫变换检测圆心

        参数:
            img_std_cv: 标准正视图 (cv2, BGR)
            center_std: 预估圆心 [x, y]
            circle_dist: 圆圈间距（像素）

        返回:
            (new_center, new_circle_dist) 或 None（未检测到圆）
        """
        gray = cv2.cvtColor(img_std_cv, cv2.COLOR_RGB2GRAY)
        size = int(circle_dist * 3)
        roi = [
            center_std[0] - size // 2,
            center_std[1] - size // 2,
            size, size,
        ]
        # 裁剪 ROI
        roi_cv = gray[roi[1]:roi[1] + roi[3],
                      roi[0]:roi[0] + roi[2]]

        circles = cv2.HoughCircles(
            roi_cv, cv2.HOUGH_GRADIENT,
            dp=1.2,
            minDist=roi[2] // 2,
            param1=100, param2=20,
            minRadius=roi[2] // 4,
            maxRadius=roi[2] // 2,
        )

        if circles is None:
            return None

        # 取第一个检测到的圆
        c = np.uint16(np.around(circles))[0, 0]
        new_center = [int(c[0]) + roi[0], int(c[1]) + roi[1]]
        new_dist = int(c[2])
        return new_center, new_dist

    def _draw_debug(self, img: image.Image,
                    approx, corners_show: list):
        """在图像上绘制调试信息

        参数:
            img:     Maix Image（直接在图上绘制）
            approx:  OpenCV 多边形（用于绘制轮廓线）
            corners_show: 四个角点原图坐标列表，格式 [[x,y], ...]
        """
        # ---- 绘制四边形轮廓 ----
        if approx is not None and len(corners_show) == 4:
            pts = corners_show
            # 四条边: 0→1, 1→2, 2→3, 3→0
            for i in range(4):
                img.draw_line(
                    pts[i][0], pts[i][1],
                    pts[(i + 1) % 4][0], pts[(i + 1) % 4][1],
                    image.COLOR_RED, thickness=2,
                )
            # 四个角点用圆标记
            for pt in pts:
                img.draw_circle(pt[0], pt[1], 4,
                                image.COLOR_GREEN, thickness=-1)

        # ---- 绘制圆心 ----
        if self.updated:
            # 圆心
            img.draw_circle(
                self.last_center[0], self.last_center[1], 4,
                image.COLOR_RED, thickness=-1,
            )

            # 误差连线
            if self.cfg.DRAW_ERR_LINE:
                img.draw_line(
                    self.center_pos[0], self.center_pos[1],
                    self.last_center[0], self.last_center[1],
                    image.COLOR_RED, thickness=3,
                )

            # ---- 绘制第三圆路径点 ----
            if self.cfg.DRAW_CIRCLE and len(self.last_circle3_points) > 0:
                pts = np.round(self.last_circle3_points[0]).astype(np.int32)
                # 展开为一维列表供 draw_keypoints 使用
                points = pts.reshape(-1).tolist()
                img.draw_keypoints(points, image.COLOR_RED,
                                   1, line_thickness=1)

        # ---- 绘制误差和 FPS 文本 ----
        if self.cfg.DRAW_ERR_MSG:
            msg = (f"err: {self.err_center[0]:5.1f}, "
                   f"{self.err_center[1]:5.1f}, "
                   f"fps: {time.fps():2.0f}")
            img.draw_string(2, img.height() - 32, msg,
                            image.COLOR_RED, scale=1.5, thickness=2)

        # ---- 绘制 AI 检测矩形框 ----
        # 此绘制需要额外传参，由外部调用时自行绘制
