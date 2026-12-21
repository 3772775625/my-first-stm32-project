# This work is licensed under the MIT license.
# Copyright (c) 2013-2023 OpenMV LLC. All rights reserved.
# https://github.com/openmv/openmv/blob/master/LICENSE
#
# Single Color RGB565 Blob Tracking Example
#
# This example shows off single color RGB565 tracking using the OpenMV Cam.

import csi
import image
import time
import math
from pyb import UART

threshold_index = 0  # 0 for red, 1 for green, 2 for blue

# Color Tracking Thresholds (L Min, L Max, A Min, A Max, B Min, B Max)
# The below thresholds track in general red/green/blue things. You may wish to tune them...
thresholds = [
    (30, 100, 15, 127, 15, 127),  # generic_red_thresholds
    (30, 100, -64, -8, -32, 32),  # generic_green_thresholds
    (0, 30, 0, 64, -128, 0),  # generic_blue_thresholds
]

csi0 = csi.CSI()
csi0.reset()
csi0.pixformat(csi.RGB565)
csi0.framesize(csi.QVGA)
csi0.snapshot(time=2000)
csi0.auto_gain(False)  # must be turned off for color tracking
csi0.auto_whitebal(False)  # must be turned off for color tracking
clock = time.clock()

# -------- 与 STM32 的串口通信（UART3：TX=P4，RX=P5，115200-8-N-1）--------
uart = UART(3, 115200)

FRAME_W = 320
FRAME_H = 240

# 数据包结构（共 7 字节）：
#   [0] 0xAA  帧头1
#   [1] 0x55  帧头2
#   [2] 画面中心X     0~254
#   [3] 画面中心Y     0~254
#   [4] 目标色块中心X  0~254（0xFF 表示本帧未检测到目标）
#   [5] 目标色块中心Y  0~254（0xFF 表示本帧未检测到目标）
#   [6] 0x5A  帧尾
#
# 坐标压缩说明：QVGA 横向 0~319 超出一个字节，因此四个坐标统一压缩到 0~254，
# 公式：byte = pixel * 254 // max_pixel，反算：pixel = byte * max_pixel // 254
# X 的 max_pixel = 319，Y 的 max_pixel = 239；画面中心 (160,120) 压缩后为 (127,127)。
HEAD1 = 0xAA
HEAD2 = 0x55
TAIL = 0x5A

IMG_CX_BYTE = (FRAME_W // 2) * 254 // (FRAME_W - 1)
IMG_CY_BYTE = (FRAME_H // 2) * 254 // (FRAME_H - 1)

packet = bytearray(7)

# Only blobs that with more pixels than "pixel_threshold" and more area than "area_threshold" are
# returned by "find_blobs" below. Change "pixels_threshold" and "area_threshold" if you change the
# camera resolution. "merge=True" merges all overlapping blobs in the image.

while True:
    clock.tick()
    img = csi0.snapshot()

    # 记录本帧面积最大的色块，作为发给 STM32 的追踪目标
    target_area = 0
    target_cx = -1
    target_cy = -1

    for blob in img.find_blobs(
        [thresholds[threshold_index]],
        pixels_threshold=200,
        area_threshold=200,
        merge=True,
    ):
        # These values depend on the blob not being circular - otherwise they will be shaky.
        if blob.elongation > 0.5:
            img.draw_edges(blob.min_corners, color=(255, 0, 0))
            img.draw_line(image.get_major_axis_line(blob), color=(0, 255, 0))
            img.draw_line(image.get_minor_axis_line(blob), color=(0, 0, 255))
        # These values are stable all the time.
        img.draw_detection(blob)
        # Note - the blob rotation is unique to 0-180 only.
        img.draw_keypoints(
            [(blob.cx, blob.cy, int(math.degrees(blob.rotation)))], size=20
        )
        # 面积最大的色块作为追踪目标
        if blob.area > target_area:
            target_area = blob.area
            target_cx = blob.cx
            target_cy = blob.cy

    # -------- 组包并通过 UART 发送给 STM32 --------
    packet[0] = HEAD1
    packet[1] = HEAD2
    packet[2] = IMG_CX_BYTE
    packet[3] = IMG_CY_BYTE
    if target_cx >= 0:
        packet[4] = target_cx * 254 // (FRAME_W - 1)
        packet[5] = target_cy * 254 // (FRAME_H - 1)
    else:
        packet[4] = 0xFF
        packet[5] = 0xFF
    packet[6] = TAIL
    uart.write(packet)

    print(clock.fps())
