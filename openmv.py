# This work is licensed under the MIT license.
# Copyright (c) 2013-2023 OpenMV LLC. All rights reserved.
# https://github.com/openmv/openmv/blob/master/LICENSE
#
# Single Color RGB565 Blob Tracking Example
#
# This example shows off single color RGB565 tracking using the OpenMV Cam.
#
# =============================================================================
# 通信协议速查（UART3，115200-8-N-1，TX=P4，RX=P5，必须与 STM32 共地）
#
# OpenMV -> STM32（7 字节/帧，每帧发送）:
#   0xAA 0x55 | 画面中心X | 画面中心Y | 目标中心X | 目标中心Y | 0x5A
#   坐标范围 0~254；目标两字节为 0xFF,0xFF 表示本帧未检测到目标
#
# STM32 -> OpenMV（4 字节/命令）:
#   0xAA 0x55 | CMD | 0x5A
#   CMD = 0x01 进入休眠（传感器 sleep，约省 40mA）；CMD = 0x02 退出休眠
#
# 坐标换算: byte = pixel * 254 // max_pixel；pixel = byte * max_pixel // 254
#   X 的 max_pixel = 319，Y 的 max_pixel = 239
#   画面中心 (160,120) 压缩后固定为 (127,127)
# =============================================================================

import csi
import image
import time
import math
from pyb import UART

threshold_index = 0  # 0 for red, 1 for green, 2 for blue

# Color Tracking Thresholds (L Min, L Max, A Min, A Max, B Min, B Max)
# 注意：当前红色阈值 L 上限只有 28，是在很暗的画面下取出来的。
# 曝光调亮后必须用 工具 -> 机器视觉 -> 阈值编辑器 重新取一遍，否则会匹配不到目标。
thresholds = [
    (13, 54, 19, 127, -128, 127),  # generic_red_thresholds
    (15, 23, -15, 12, 0, 43),  # generic_green_thresholds
    (0, 30, 0, 64, -128, 0),  # generic_blue_thresholds
]

# -------- 曝光设置：画面太暗就加大 EXPOSURE_US，画面发白/过曝就减小 --------
# QVGA@30fps 下单帧最长约 33000us，一般 10000~25000 之间够用
EXPOSURE_US = 20000

csi0 = csi.CSI()
csi0.reset()
csi0.pixformat(csi.RGB565)
csi0.framesize(csi.QVGA)

# 固定曝光，避免自动曝光被画面里的亮部带偏（"开机亮、一会变暗"）
csi0.auto_exposure(False, exposure_us=EXPOSURE_US)

# 在固定曝光下让自动增益/白平衡收敛，再锁死（颜色追踪必须关自动增益和白平衡）
csi0.snapshot(time=2000)
csi0.auto_gain(False)  # must be turned off for color tracking
csi0.auto_whitebal(False)  # must be turned off for color tracking
clock = time.clock()

# -------- 与 STM32 的串口通信（UART3：TX=P4，RX=P5，115200-8-N-1）--------
uart = UART(3, 115200)

FRAME_W = 320
FRAME_H = 240

HEAD1 = 0xAA
HEAD2 = 0x55
TAIL = 0x5A

IMG_CX_BYTE = (FRAME_W // 2) * 254 // (FRAME_W - 1)
IMG_CY_BYTE = (FRAME_H // 2) * 254 // (FRAME_H - 1)

packet = bytearray(7)

# -------- STM32 -> OpenMV 命令帧（4 字节）：0xAA 0x55 CMD 0x5A --------
CMD_SLEEP = 0x01
CMD_WAKE = 0x02

cmd_state = 0
cmd_value = 0


def poll_command():
    # 非阻塞解析命令帧，返回 CMD 字节；没有完整命令时返回 None
    global cmd_state, cmd_value
    while uart.any():
        data = uart.read(1)
        if not data:
            break
        b = data[0]
        if cmd_state == 0:
            cmd_state = 1 if b == HEAD1 else 0
        elif cmd_state == 1:
            if b == HEAD2:
                cmd_state = 2
            else:
                cmd_state = 1 if b == HEAD1 else 0
        elif cmd_state == 2:
            cmd_value = b
            cmd_state = 3
        else:
            cmd_state = 0
            if b == TAIL:
                return cmd_value
    return None


def enter_sleep():
    # 传感器进入休眠，MCU 与 UART 继续工作，等待 STM32 发唤醒命令
    print("SLEEP")
    csi0.sleep(True)
    while True:
        if poll_command() == CMD_WAKE:
            csi0.sleep(False)
            csi0.snapshot(time=1000)  # 唤醒后等自动曝光重新稳定
            print("WAKE")
            return
        time.sleep_ms(10)


def handle_command(cmd):
    if cmd == CMD_SLEEP:
        enter_sleep()


# Only blobs that with more pixels than "pixel_threshold" and more area than "area_threshold" are
# returned by "find_blobs" below. Change "pixels_threshold" and "area_threshold" if you change the
# camera resolution. "merge=True" merges all overlapping blobs in the image.

while True:
    handle_command(poll_command())
    clock.tick()
    img = csi0.snapshot()

    # 只保留面积最大的色块作为追踪目标，画面上也只画这一个框
    target = None
    for blob in img.find_blobs(
        [thresholds[threshold_index]],
        pixels_threshold=200,
        area_threshold=200,
        merge=True,
    ):
        if target is None or blob.area > target.area:
            target = blob

    target_cx = -1
    target_cy = -1
    if target is not None:
        # These values depend on the blob not being circular - otherwise they will be shaky.
        if target.elongation > 0.5:
            img.draw_edges(target.min_corners, color=(255, 0, 0))
            img.draw_line(image.get_major_axis_line(target), color=(0, 255, 0))
            img.draw_line(image.get_minor_axis_line(target), color=(0, 0, 255))
        # These values are stable all the time.
        img.draw_detection(target)
        # Note - the blob rotation is unique to 0-180 only.
        img.draw_keypoints(
            [(target.cx, target.cy, int(math.degrees(target.rotation)))], size=20
        )
        target_cx = target.cx
        target_cy = target.cy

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
