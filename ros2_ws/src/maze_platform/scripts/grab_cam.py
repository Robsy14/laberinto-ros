#!/usr/bin/env python3
"""Captura N frames de un topic de imagen ROS y los guarda como PNG.

Uso:
    python3 grab_cam.py <topic> <salida.png> [--n 1] [--timeout 30]

Pensado para la evidencia de la Etapa 2: guardar lo que ve la camara de
Gazebo (/camera/image_raw puenteada) o la imagen anotada de la percepcion
(/perception/debug_image).
"""
import argparse
import sys
import time

import numpy as np
import cv2
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image


def to_bgr(msg: Image) -> np.ndarray:
    buf = np.frombuffer(bytes(msg.data), dtype=np.uint8)
    ch = max(1, msg.step // msg.width) if msg.width else 3
    img = buf.reshape(msg.height, msg.width, ch)
    enc = msg.encoding.lower()
    if enc in ("rgb8",):
        img = cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
    elif enc in ("bgra8",):
        img = cv2.cvtColor(img, cv2.COLOR_BGRA2BGR)
    elif enc in ("rgba8",):
        img = cv2.cvtColor(img, cv2.COLOR_RGBA2BGR)
    return img


class Grabber(Node):
    def __init__(self, topic, out, n):
        super().__init__("grab_cam")
        self.out = out
        self.n = n
        self.count = 0
        self.sub = self.create_subscription(Image, topic, self.cb, 10)

    def cb(self, msg):
        img = to_bgr(msg)
        name = self.out if self.n == 1 else self.out.replace(".png", f"_{self.count:02d}.png")
        cv2.imwrite(name, img)
        self.get_logger().info(
            f"guardado {name} ({msg.width}x{msg.height}, enc={msg.encoding})"
        )
        self.count += 1


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("topic")
    ap.add_argument("out")
    ap.add_argument("--n", type=int, default=1)
    ap.add_argument("--timeout", type=float, default=30.0)
    args = ap.parse_args()

    rclpy.init()
    node = Grabber(args.topic, args.out, args.n)
    t0 = time.time()
    while rclpy.ok() and node.count < args.n and time.time() - t0 < args.timeout:
        rclpy.spin_once(node, timeout_sec=0.2)
    ok = node.count >= args.n
    node.get_logger().info("OK" if ok else "TIMEOUT sin suficientes frames")
    node.destroy_node()
    rclpy.shutdown()
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
