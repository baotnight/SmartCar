# -*- coding: utf-8 -*-
"""
TCP 客户端：
每次按回车，从同级目录下的 64x64 图片数据集中随机挑选若干张图片，
发送到服务端。每张图片前加 4 字节大端长度前缀。
"""

import os
import random
import socket
import struct
import sys

# 兼容 Windows 控制台中文输出
try:
    sys.stdout.reconfigure(encoding="utf-8")
except Exception:
    pass

BASE_DIR = os.path.dirname(os.path.abspath(__file__))

# 数据集目录（与本脚本同级的 64x64 图片数据集）
DATASET_DIR = os.path.join(
    BASE_DIR,
    "第二十届北京科技大学雁过观碑组图片数据集_64x64",
)

SERVER_IP = "192.168.3.52"
SERVER_PORT = 8206
IMAGE_COUNT = 2

IMAGE_EXTENSIONS = {".jpg", ".jpeg", ".png", ".bmp", ".webp", ".tif", ".tiff"}


def collect_images(dataset_dir):
    paths = []
    for root, dirs, files in os.walk(dataset_dir):
        for name in files:
            if os.path.splitext(name)[1].lower() in IMAGE_EXTENSIONS:
                paths.append(os.path.join(root, name))
    return paths


def get_image_category(path):
    relative_path = os.path.relpath(path, DATASET_DIR)
    return relative_path.split(os.sep, 1)[0]


def send_image(sock, path):
    with open(path, "rb") as f:
        data = f.read()
    # 先发 4 字节大端长度前缀，再发图片数据
    sock.sendall(struct.pack(">I", len(data)))
    sock.sendall(data)
    return len(data)


def main():
    if not os.path.isdir(DATASET_DIR):
        print(f"错误：找不到数据集目录 {DATASET_DIR}")
        return

    images = collect_images(DATASET_DIR)
    if len(images) < IMAGE_COUNT:
        print(f"错误：数据集图片数量不足，仅有 {len(images)} 张")
        return

    try:
        while True:
            input("按回车发送一组图片，按 Ctrl+C 退出...")
            chosen = random.sample(images, IMAGE_COUNT)

            print(f"将发送以下 {IMAGE_COUNT} 张图片到 {SERVER_IP}:{SERVER_PORT}：")
            for p in chosen:
                print(f"  - 类别：{get_image_category(p)}，图片：{p}")

            try:
                sock = socket.create_connection((SERVER_IP, SERVER_PORT), timeout=10)
            except Exception as exc:
                print(f"错误：无法连接服务端 {SERVER_IP}:{SERVER_PORT}，原因：{exc}")
                continue

            try:
                for p in chosen:
                    size = send_image(sock, p)
                    print(
                        f"已发送：类别={get_image_category(p)}，"
                        f"{os.path.basename(p)}（{size} 字节）"
                    )
            except Exception as exc:
                print(f"发送失败：{exc}")
            finally:
                sock.close()

            print("发送完成")
    except KeyboardInterrupt:
        print("\n已退出")


if __name__ == "__main__":
    main()
