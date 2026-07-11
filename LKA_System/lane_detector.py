#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
车道检测模块 (Lane Detector)
==============================
基于霍夫变换的车道线检测算法。

处理流程:
    彩色图像 → 灰度化 → 高斯滤波 → Canny边缘检测
    → ROI区域截取 → 霍夫变换直线检测 → 角度滤波
    → 左右车道线分离与拟合 → 偏差计算

输出:
    - 处理后的图像（含车道线标注）
    - 转向误差值（像素）
"""

import cv2 as cv
import numpy as np
import math
from collections import deque

import config


class LaneDetector:
    """
    车道线检测器

    使用霍夫变换检测车道线，并通过斜率分离左右车道线，
    计算车辆相对于车道中心的偏差。

    Attributes:
        error: 当前帧的转向误差值（像素）
        right_x_err: 右侧车道线在参考行上的 x 坐标
        left_x_err: 左侧车道线在参考行上的 x 坐标
    """

    def __init__(self, width: int, height: int):
        """
        初始化车道检测器

        Args:
            width: 图像宽度（像素）
            height: 图像高度（像素）
        """
        self.width = width
        self.height = height
        self.error = 0.0
        self.right_x_err = 0.0
        self.left_x_err = 0.0

        # 图像中线
        self.middle_x = width // 2
        # 参考行（画面底部向上偏移50像素处作为判断基准）
        self.reference_y = height - 50

        # 误差持久化 — 防止车道线丢失时舵机突然回中
        self._last_valid_error = 0.0      # 最后有效误差
        self._lost_frames = 0              # 连续完全丢线帧数
        self._max_lost_frames = config.NO_LINE_TIMEOUT_FRAMES  # 超时帧数（配置文件）
        self._decay_per_frame = 0.90       # 每丢失一帧，误差衰减系数

        # 车道宽度记忆 — 用于单侧检测时推算另一侧车道线
        self._last_lane_width = 0.0        # 最近一次双侧检测到的车道宽度（像素）

        # 曲率记忆 — 记录历史误差用于丢失时趋势外推
        self._error_history = deque(maxlen=config.ERROR_HISTORY_SIZE)

        # 当前检测状态（供外部读取，如数据记录）
        self.detection_status = 'none'  # 'both' | 'left_only' | 'right_only' | 'none'

        # 初始化 ROI 顶点
        self._init_roi_vertices()

        # 创建参数调节窗口
        if config.SHOW_WINDOWS and config.ENABLE_TRACKBAR:
            self._create_trackbars()

    def _init_roi_vertices(self, x_offset: int = 0):
        """
        根据配置计算 ROI 梯形区域的实际像素坐标

        Args:
            x_offset: ROI 水平平移量（像素），正=右移，负=左移
                      用于动态 ROI：根据上一帧转向预判车道线位置
        """
        w, h = self.width, self.height

        top_left_x = int(w * config.ROI_TOP_LEFT[0]) + x_offset
        top_left_y = int(h * config.ROI_TOP_LEFT[1])
        top_right_x = int(w * config.ROI_TOP_RIGHT[0]) + x_offset
        top_right_y = int(h * config.ROI_TOP_RIGHT[1])
        bottom_right_x = int(w * config.ROI_BOTTOM_RIGHT[0] - config.ROI_BOTTOM_MARGIN) + x_offset
        bottom_right_y = int(h * config.ROI_BOTTOM_RIGHT[1])
        bottom_left_x = int(w * config.ROI_BOTTOM_LEFT[0] + config.ROI_TOP_MARGIN) + x_offset
        bottom_left_y = int(h * config.ROI_BOTTOM_LEFT[1])

        self.vertices = np.array([[
            (bottom_left_x, bottom_left_y),
            (top_left_x, top_left_y),
            (top_right_x, top_right_y),
            (bottom_right_x, bottom_right_y),
        ]], dtype=np.int32)

    def _create_trackbars(self):
        """创建 OpenCV 滑块用于实时调节参数"""
        cv.namedWindow('adjust')
        cv.createTrackbar('binary_value', 'adjust',
                          config.BINARY_THRESHOLD, 255, lambda x: None)
        cv.createTrackbar('canny_low', 'adjust',
                          config.CANNY_LOW_THRESHOLD, 255, lambda x: None)
        cv.createTrackbar('hof_threshold', 'adjust',
                          config.HOUGH_THRESHOLD, 255, lambda x: None)
        cv.createTrackbar('hof_min_len', 'adjust',
                          config.HOUGH_MIN_LINE_LEN, 255, lambda x: None)
        cv.createTrackbar('hof_max_gap', 'adjust',
                          config.HOUGH_MAX_LINE_GAP, 255, lambda x: None)
        cv.moveWindow('adjust', 0, 0)

    # ------------------------------------------------------------------
    # 图像预处理
    # ------------------------------------------------------------------

    @staticmethod
    def grayscale(image: np.ndarray) -> np.ndarray:
        """
        将彩色图像转换为灰度图

        Args:
            image: BGR 彩色图像

        Returns:
            灰度图像
        """
        gray = cv.cvtColor(image, cv.COLOR_BGR2GRAY)
        if config.SHOW_WINDOWS:
            cv.imshow('Gray image', gray)
            cv.moveWindow('Gray image', 390, 0)
        return gray

    @staticmethod
    def gaussian_blur(image: np.ndarray) -> np.ndarray:
        """
        高斯滤波，降低图像噪声

        Args:
            image: 灰度图像

        Returns:
            滤波后的图像
        """
        ksize = config.GAUSSIAN_KERNEL_SIZE
        blur = cv.GaussianBlur(image, (ksize, ksize), 0)
        if config.SHOW_WINDOWS:
            cv.imshow('Blur image', blur)
            cv.moveWindow('Blur image', 720, 0)
        return blur

    @staticmethod
    def binary_threshold(image: np.ndarray) -> np.ndarray:
        """
        二值化处理

        Args:
            image: 灰度图像

        Returns:
            二值化图像
        """
        if config.ENABLE_TRACKBAR:
            thresh = cv.getTrackbarPos('binary_value', 'adjust')
        else:
            thresh = config.BINARY_THRESHOLD
        _, binary = cv.threshold(image, thresh, 255, cv.THRESH_BINARY_INV)
        return binary

    @staticmethod
    def canny_edge(image: np.ndarray) -> np.ndarray:
        """
        Canny 边缘检测

        Args:
            image: 灰度图像

        Returns:
            边缘图像
        """
        if config.ENABLE_TRACKBAR:
            low = cv.getTrackbarPos('canny_low', 'adjust')
        else:
            low = config.CANNY_LOW_THRESHOLD
        high = low * 3
        edges = cv.Canny(image, low, high)
        if config.SHOW_WINDOWS:
            cv.imshow('Canny image', edges)
            cv.moveWindow('Canny image', 1050, 0)
        return edges

    # ------------------------------------------------------------------
    # ROI 处理
    # ------------------------------------------------------------------

    def region_of_interest(self, image: np.ndarray) -> np.ndarray:
        """
        应用梯形 ROI 掩膜，仅保留感兴趣区域

        Args:
            image: 输入图像（边缘图或灰度图）

        Returns:
            掩膜后的图像
        """
        mask = np.zeros_like(image)

        if len(image.shape) > 2:
            channel_count = image.shape[2]
            ignore_mask_color = (255,) * channel_count
        else:
            ignore_mask_color = 255

        cv.fillPoly(mask, self.vertices, ignore_mask_color)
        masked = cv.bitwise_and(image, mask)

        if config.SHOW_WINDOWS:
            cv.imshow('ROI image', masked)
            cv.moveWindow('ROI image', 390, 300)

        return masked

    # ------------------------------------------------------------------
    # 霍夫变换与角度滤波
    # ------------------------------------------------------------------

    @staticmethod
    def hough_lines(image: np.ndarray):
        """
        霍夫变换直线检测

        Args:
            image: 二值边缘图像

        Returns:
            lines: 检测到的线段列表，每条线段为 [[x1, y1, x2, y2]]
                   未检测到则返回空列表
        """
        if config.ENABLE_TRACKBAR:
            threshold = cv.getTrackbarPos('hof_threshold', 'adjust')
            min_len = cv.getTrackbarPos('hof_min_len', 'adjust')
            max_gap = cv.getTrackbarPos('hof_max_gap', 'adjust')
        else:
            threshold = config.HOUGH_THRESHOLD
            min_len = config.HOUGH_MIN_LINE_LEN
            max_gap = config.HOUGH_MAX_LINE_GAP

        lines = cv.HoughLinesP(
            image,
            rho=config.HOUGH_RHO,
            theta=config.HOUGH_THETA,
            threshold=threshold,
            minLineLength=min_len,
            maxLineGap=max_gap,
        )
        return lines if lines is not None else []

    @staticmethod
    def bypass_angle_filter(lines: list) -> list:
        """
        角度滤波：过滤掉角度不在 [low_thres, high_thres] 之间的线段

        这可以排除水平线和垂直线，保留有意义的斜线段（车道线）。

        Args:
            lines: 霍夫变换检测到的原始线段列表

        Returns:
            过滤后的线段列表
        """
        low = config.ANGLE_LOW_THRESHOLD
        high = config.ANGLE_HIGH_THRESHOLD
        filtered = []

        for line in lines:
            for x1, y1, x2, y2 in line:
                if x1 == x2 or y1 == y2:
                    continue  # 跳过水平和垂直线
                angle = abs(math.atan((y2 - y1) / (x2 - x1)) * 180.0 / math.pi)
                if low < angle < high:
                    filtered.append([[x1, y1, x2, y2]])

        return filtered

    # ------------------------------------------------------------------
    # 底部锚点过滤 — 排除墙壁等非路面特征
    # ------------------------------------------------------------------

    def bottom_anchor_filter(self, lines: list) -> list:
        """
        底部锚点过滤：仅保留端点靠近图像底部的线段。

        原理：
            真实车道线从路面（图像底部）向上延伸。
            墙壁、障碍物等非路面边缘通常不接触图像底部。
            通过此过滤可有效排除墙壁被误判为车道线。

        规则：
            线段的至少一个端点必须在图像底部 35% 区域内。

        Args:
            lines: 角度滤波后的线段列表

        Returns:
            过滤后的线段列表
        """
        bottom_threshold = self.height * 0.65  # 底部 35% 区域
        filtered = []

        for line in lines:
            for x1, y1, x2, y2 in line:
                # 至少一个端点在底部区域
                if y1 >= bottom_threshold or y2 >= bottom_threshold:
                    filtered.append([[x1, y1, x2, y2]])

        return filtered

    # ------------------------------------------------------------------
    # 墙面侧边过滤 — 排除白墙在图像两侧产生的垂直边缘
    # ------------------------------------------------------------------

    def _wall_filter(self, lines: list) -> list:
        """
        过滤图像左右边缘的墙面干扰。

        黑底白墙环境中，墙面-地面交界在图像两侧产生强烈的近垂直边缘，
        这些边缘会被霍夫变换误检为车道线。此过滤器用像素位置排除它们。

        规则：
            如果线段两端都在图像边缘的 margin 像素内 → 丢弃（墙面干扰）。
        """
        margin = config.WALL_FILTER_SIDE_MARGIN
        if margin <= 0:
            return lines  # margin=0 表示不启用此过滤

        w = self.width
        filtered = []

        for line in lines:
            for x1, y1, x2, y2 in line:
                # 线段两端都在左边缘或右边缘 → 不是车道线
                in_left_margin = (x1 < margin and x2 < margin)
                in_right_margin = (x1 > w - margin and x2 > w - margin)
                if in_left_margin or in_right_margin:
                    continue
                filtered.append([[x1, y1, x2, y2]])

        return filtered

    # ------------------------------------------------------------------
    # 车道线拟合与偏差计算
    # ------------------------------------------------------------------

    def draw_lines(self, image: np.ndarray, lines: list) -> float:
        """
        根据检测到的线段分离左右车道线，拟合并计算偏差

        算法：
        1. 按斜率正负分离左右车道线
        2. 使用中位数法对左右车道线分别进行拟合
        3. 计算左右车道线与参考行（画面下方）的交点
        4. 根据交点计算车辆中心与车道中心的偏差

        Args:
            image: 用于绘制结果的图像（会被修改）
            lines: 角度滤波后的线段列表

        Returns:
            error: 转向误差值（像素），正=偏右需左转，负=偏左需右转
        """
        # 左右车道线的数据点集合
        right_y, right_x, right_slope, right_intercept = [], [], [], []
        left_y, left_x, left_slope, left_intercept = [], [], [], []

        max_y = self.height

        # ---- 步骤1: 按斜率分离 ----
        for line in lines:
            for x1, y1, x2, y2 in line:
                fit = np.polyfit((x1, x2), (y1, y2), 1)
                slope = fit[0]
                intercept = fit[1]

                if slope > 0:
                    # 右车道线（斜率为正）
                    right_y.extend([y1, y2])
                    right_x.extend([x1, x2])
                    right_slope.append(slope)
                    right_intercept.append(intercept)
                elif slope < 0:
                    # 左车道线（斜率为负）
                    left_y.extend([y1, y2])
                    left_x.extend([x1, x2])
                    left_slope.append(slope)
                    left_intercept.append(intercept)

        error = 0.0
        detection_status = 'none'  # 'both' | 'left_only' | 'right_only' | 'none'

        # ---- 步骤2: 拟合左车道线 ----
        if left_y:
            left_y_arr = np.array(left_y)
            left_x_arr = np.array(left_x)

            if len(left_y) >= config.POLYFIT_MIN_POINTS:
                # == 二次多项式拟合: x = a*y² + b*y + c ==
                left_fit = np.polyfit(left_y_arr, left_x_arr, 2)
                l_a, l_b, l_c = left_fit
                self.left_x_err = (l_a * self.reference_y**2 +
                                   l_b * self.reference_y + l_c)

                # 绘制曲线车道线
                y_min = left_y_arr.min()
                y_plot = np.linspace(y_min, max_y, 30)
                x_plot = (l_a * y_plot**2 + l_b * y_plot + l_c)
                x_plot = np.clip(x_plot, -500, self.width + 500).astype(np.int32)
                y_plot = y_plot.astype(np.int32)
                pts = np.column_stack((x_plot, y_plot))
                cv.polylines(image, [pts], False, (0, 255, 0), 10)
            else:
                # == 线性回退（原始中位数算法）==
                lindex = left_y_arr.argmin()
                left_x_top = left_x_arr[lindex]
                left_y_top = left_y_arr[lindex]

                if left_slope:
                    l_slope = np.median(left_slope)
                    l_intercept = np.median(left_intercept)
                else:
                    l_slope = -1.0
                    l_intercept = 0.0

                left_x_bottom = int(left_x_top + (max_y - left_y_top) / l_slope)
                left_x_bottom = max(-500, min(self.width + 500, left_x_bottom))
                self.left_x_err = (self.reference_y - l_intercept) / l_slope

                cv.line(image, (left_x_bottom, max_y),
                        (left_x_top, left_y_top), (0, 255, 0), 10)

            cv.circle(image, (int(self.left_x_err), self.reference_y),
                      10, (0, 255, 255), -1)
        else:
            self.left_x_err = 0.0

        # ---- 步骤3: 拟合右车道线 ----
        if right_y:
            rindex = right_y.index(min(right_y))
            right_x_top = right_x[rindex]
            right_y_top = right_y[rindex]
            r_slope = np.median(right_slope)
            r_intercept = np.median(right_intercept)

            # 计算与图像底边的交点（带边界保护）
            right_x_bottom = int(right_x_top + (max_y - right_y_top) / r_slope)
            right_x_bottom = max(-500, min(self.width + 500, right_x_bottom))
            # 计算参考行上的 x 坐标
            self.right_x_err = (self.reference_y - r_intercept) / r_slope

            # 绘制右车道线
            cv.line(image, (right_x_top, right_y_top),
                    (right_x_bottom, max_y), (0, 255, 0), 10)
            cv.circle(image, (int(self.right_x_err), self.reference_y),
                      10, (0, 255, 255), -1)
        else:
            self.right_x_err = 0.0

        # ---- 步骤4: 计算偏差 ----
        if left_y and right_y:
            # 双侧车道线均检测到：计算车道中心
            detection_status = 'both'
            lane_center = (self.right_x_err + self.left_x_err) / 2.0
            cv.circle(image, (int(lane_center), self.reference_y),
                      10, (0, 255, 255), -1)

            error = self.middle_x - 10 - lane_center

            # 偏差限幅
            if error > config.MAX_ERROR:
                error = config.MAX_ERROR
            elif error < -config.MAX_ERROR:
                error = -config.MAX_ERROR

            # 保存有效误差 + 车道宽度
            self._last_valid_error = error
            self._last_lane_width = self.right_x_err - self.left_x_err
            self._lost_frames = 0

        elif left_y and not right_y:
            # ⚠️ 仅检测到左车道线：宽度推算优先，无记忆时fallback原始标定公式
            detection_status = 'left_only'

            if self._last_lane_width > 0:
                # 用车道宽度推算（自适应）
                estimated_right_x = self.left_x_err + self._last_lane_width
                lane_center = (self.left_x_err + estimated_right_x) / 2.0
                cv.circle(image, (int(estimated_right_x), self.reference_y),
                          10, (255, 255, 0), -1)
                error = self.middle_x - 10 - lane_center
            else:
                # 无历史宽度 → fallback 原始标定公式
                left_err_px = self.middle_x + 10 - self.left_x_err
                error = -0.7 * left_err_px + 65

            error = max(-config.MAX_ERROR, min(config.MAX_ERROR, error))
            self._last_valid_error = error
            self._lost_frames = 0

        elif not left_y and right_y:
            # ⚠️ 仅检测到右车道线：宽度推算优先，无记忆时fallback原始标定公式
            detection_status = 'right_only'

            if self._last_lane_width > 0:
                # 用车道宽度推算（自适应）
                estimated_left_x = self.right_x_err - self._last_lane_width
                lane_center = (estimated_left_x + self.right_x_err) / 2.0
                cv.circle(image, (int(estimated_left_x), self.reference_y),
                          10, (255, 255, 0), -1)
                error = self.middle_x - 10 - lane_center
            else:
                # 无历史宽度 → fallback 原始标定公式
                right_err_px = self.middle_x - self.right_x_err
                error = 0.7 * right_err_px + 30

            error = max(-config.MAX_ERROR, min(config.MAX_ERROR, error))
            self._last_valid_error = error
            self._lost_frames = 0

        else:
            # 两侧车道线均丢失 — 使用持久化误差（带衰减）
            detection_status = 'none'
            self._lost_frames += 1
            if self._lost_frames <= self._max_lost_frames:
                # 保持上一帧的转向角，逐步衰减
                decay = self._decay_per_frame ** self._lost_frames
                error = self._last_valid_error * decay
            else:
                # 超时后回中
                error = 0.0
                self._last_valid_error = 0.0

        # 绘制图像中线参考点
        cv.circle(image, (self.middle_x, self.reference_y),
                  10, (0, 0, 255), -1)

        # 在图像上显示检测状态（调试用）
        status_colors = {
            'both': (0, 255, 0),        # 绿色：双侧检测正常
            'left_only': (0, 255, 255),  # 黄色：仅左侧
            'right_only': (0, 255, 255), # 黄色：仅右侧
            'none': (0, 0, 255),         # 红色：车道线丢失！
        }
        status_text = {
            'both': 'LANES: OK',
            'left_only': 'LANES: LEFT ONLY',
            'right_only': 'LANES: RIGHT ONLY',
            'none': f'LANES: LOST! ({self._lost_frames})',
        }
        color = status_colors.get(detection_status, (255, 255, 255))
        text = status_text.get(detection_status, '???')
        cv.putText(image, text, (10, 100),
                   cv.FONT_HERSHEY_SIMPLEX, 0.6, color, 2)

        return error

    # ------------------------------------------------------------------
    # 图像融合
    # ------------------------------------------------------------------

    @staticmethod
    def weighted_blend(original: np.ndarray, overlay: np.ndarray) -> np.ndarray:
        """
        将原始图像与车道线叠加图按权重融合

        Args:
            original: 原始彩色图像
            overlay: 车道线绘制图像

        Returns:
            融合后的图像
        """
        return cv.addWeighted(original, config.ALPHA_BLEND, overlay, 1.0, 0.0)

    # ------------------------------------------------------------------
    # 主处理入口
    # ------------------------------------------------------------------

    def process(self, frame: np.ndarray):
        """
        对一帧图像执行完整的车道线检测流程

        Args:
            frame: 摄像头采集的原始 BGR 图像

        Returns:
            (processed_image, error): 处理后的图像和转向误差值
        """
        # ---- 0. 动态 ROI：根据上一帧误差平移检测区域 ----
        roi_offset = int(-self.error * config.ROI_SHIFT_GAIN)
        roi_offset = max(-config.ROI_MAX_SHIFT, min(config.ROI_MAX_SHIFT, roi_offset))
        self._init_roi_vertices(roi_offset)

        # ---- 1. 灰度化 ----
        gray = self.grayscale(frame)

        # ---- 2. 高斯滤波 ----
        blur = self.gaussian_blur(gray)

        # ---- 2.5. CLAHE 自适应直方图均衡化 ----
        clahe = cv.createCLAHE(clipLimit=2.0, tileGridSize=(8, 8))
        enhanced = clahe.apply(blur)
        if config.SHOW_WINDOWS:
            cv.imshow('CLAHE enhanced', enhanced)
            cv.moveWindow('CLAHE enhanced', 1050, 300)

        # ---- 3. Canny 边缘检测 ----
        edges = self.canny_edge(enhanced)

        # ---- 4. ROI 区域截取 ----
        roi = self.region_of_interest(edges)

        # ---- 5. 霍夫变换直线检测 ----
        raw_lines = self.hough_lines(roi)

        # ---- 6. 角度滤波 ----
        filtered_lines = self.bypass_angle_filter(raw_lines)

        # ---- 6.5. 底部锚点过滤 ----
        anchored_lines = self.bottom_anchor_filter(filtered_lines)

        # ---- 6.6. 墙面侧边过滤 ----
        wall_filtered_lines = self._wall_filter(anchored_lines)

        # ---- 7. 车道线拟合与偏差计算 ----
        line_overlay = np.zeros_like(frame)
        self.error = self.draw_lines(line_overlay, wall_filtered_lines)

        # ---- 8. 图像融合 ----
        result = self.weighted_blend(frame, line_overlay)

        return result, self.error


# ============================================================================
# 舵机值换算
# ============================================================================

def error_to_servo_position(error: float) -> int:
    """
    将画面中心偏差（像素）转换为舵机 PWM 位置值

    换算公式: servo_position = K * (-error) + B
    （取负号: error>0 偏右时需减小舵机值以左转）

    Args:
        error: 转向误差（像素），正=偏右需左转

    Returns:
        servo_position: 舵机位置值，范围 [SERVO_MIN, SERVO_MAX]
    """
    # 注意: 传入的 error 需要取负——与原始代码 err_generator(-err) 保持一致
    servo = int(config.SERVO_K * (-error) + config.SERVO_B)

    # 安全限幅
    if servo > config.SERVO_MAX:
        servo = config.SERVO_MAX
    elif servo < config.SERVO_MIN:
        servo = config.SERVO_MIN

    return servo
