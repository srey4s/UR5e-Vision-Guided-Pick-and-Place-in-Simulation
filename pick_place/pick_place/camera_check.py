#!/usr/bin/env python3
"""
Camera test. Run with the simulation running:

    ros2 run pick_place camera_check

Checks the camera images, intrinsics and TF, runs the detector for every item
and compares the result with the positions in scene.py. Saves the images to
~/camera_check/.
"""

import os
import sys
from threading import Thread

import cv2
import numpy as np
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter

from pick_place import perception, scene

TOLERANCE_M = 0.015
OUT_DIR = os.path.expanduser("~/camera_check")


def main() -> int:
    rclpy.init()
    node = Node("camera_check", parameter_overrides=[Parameter("use_sim_time", Parameter.Type.BOOL, True)])
    camera = perception.Camera(node)
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    Thread(target=executor.spin, daemon=True).start()
    try:
        return run(node, camera)
    finally:
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def run(node, camera) -> int:
    print("Waiting for camera frames and TF (up to 20 s)...")
    f = camera.frame(fresh=False, timeout_sec=20.0)
    if f is None:
        print("FAIL: see the error above. Checks: `ros2 topic hz /camera/image`, "
              "`gz topic -l | grep camera`, `ros2 run tf2_ros tf2_echo base_link camera_optical_frame`")
        return 1
    rgb, depth, K, R, t = f

    # ---- images and intrinsics -----------------------------------------------
    finite = depth[np.isfinite(depth)]
    print(f"\nColour image : {rgb.shape[1]}x{rgb.shape[0]}, mean RGB {rgb.reshape(-1, 3).mean(0).round(0)}")
    print(f"Depth image  : {depth.shape[1]}x{depth.shape[0]}, {finite.size} finite px, "
          f"range {finite.min():.2f}..{finite.max():.2f} m" if finite.size else "Depth image  : NO finite pixels")
    fx_expected = scene.camera_fx()
    print(f"Intrinsics   : fx={K[0, 0]:.1f} fy={K[1, 1]:.1f} cx={K[0, 2]:.1f} cy={K[1, 2]:.1f}   "
          f"(expected fx from 60 deg FOV: {fx_expected:.1f})")
    ok_fx = abs(K[0, 0] - fx_expected) < 2.0

    # ---- camera pose from TF ---------------------------------------------------
    look = R @ np.array([0.0, 0.0, 1.0])   # viewing direction
    print(f"Camera (TF)  : at ({t[0]:.3f}, {t[1]:.3f}, {t[2]:.3f}) looking along "
          f"({look[0]:.2f}, {look[1]:.2f}, {look[2]:.2f})   "
          f"(scene.py: at {scene.CAMERA_POS})")
    ok_tf = np.allclose(t, scene.CAMERA_POS, atol=1e-3) and look[0] > 0.3 and look[2] < -0.5

    # ---- detections vs scene.py -------------------------------------------------
    print(f"\n{'item':<11} {'detected (base_link)':<26} {'scene.py':<26} {'error':>7}  result")
    results, found, all_ok = [], [], ok_fx and ok_tf
    for item in scene.ITEMS:
        centre, info = perception.find_item(item, rgb, depth, K, R, t)
        results.append((item, centre, info))
        truth = scene.item_center(item)
        tstr = "({:.3f}, {:.3f}, {:.3f})".format(*truth)
        if centre is None:
            reasons = "; ".join(r for _, r in info["rejected"]) or "no blob of that colour"
            print(f"{item:<11} {'NOT FOUND':<26} {tstr:<26} {'':>7}  FAIL ({info['blobs']} blobs: {reasons})")
            all_ok = False
            continue
        found.append((item, centre))
        err = float(np.linalg.norm(np.subtract(centre, truth)))
        good = err < TOLERANCE_M
        all_ok &= good
        cstr = "({:.3f}, {:.3f}, {:.3f})".format(*centre)
        print(f"{item:<11} {cstr:<26} {tstr:<26} {err * 100:5.1f}cm  "
              f"{'OK' if good else 'FAIL'} ({info['pixels']} px)")
    camera.publish_markers(found)

    # ---- images -------------------------------------------------------------------
    os.makedirs(OUT_DIR, exist_ok=True)
    cv2.imwrite(os.path.join(OUT_DIR, "rgb.png"), cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR))
    d = np.nan_to_num(depth, nan=0.0, posinf=0.0, neginf=0.0)
    d8 = np.clip(255.0 * (1.0 - d / scene.CAMERA_FAR), 0, 255).astype(np.uint8)
    d8[d <= 0] = 0
    cv2.imwrite(os.path.join(OUT_DIR, "depth.png"), d8)
    cv2.imwrite(os.path.join(OUT_DIR, "detections.png"), perception.draw(rgb, results))
    print(f"\nImages saved in {OUT_DIR}  (open with: explorer.exe {OUT_DIR})")
    if not ok_fx:
        print("CHECK: focal length does not match the world's field of view")
    if not ok_tf:
        print("CHECK: TF camera pose does not match scene.py (check the static TF in sim.launch.py)")
    print("\nRESULT:", "PASS" if all_ok else "FAIL")
    return 0 if all_ok else 1


if __name__ == "__main__":
    sys.exit(main())
