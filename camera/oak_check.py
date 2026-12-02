"""Quick camera check without Rerun: shows RGB, left, right and depth in OpenCV windows and prints
each stream's shape / dtype / frame type once. Press q in any window to quit.

    python oak_check.py
"""
import cv2
import depthai as dai
import numpy as np

with dai.Pipeline() as p:
    rgb = p.create(dai.node.Camera).build(dai.CameraBoardSocket.CAM_A).requestOutput((640, 480), dai.ImgFrame.Type.NV12)
    left = p.create(dai.node.Camera).build(dai.CameraBoardSocket.CAM_B).requestOutput((640, 480))
    right = p.create(dai.node.Camera).build(dai.CameraBoardSocket.CAM_C).requestOutput((640, 480))
    stereo = p.create(dai.node.StereoDepth).build(left, right)
    qs = {name: out.createOutputQueue(maxSize=4, blocking=False)
          for name, out in [("rgb", rgb), ("left", left), ("right", right), ("depth", stereo.depth)]}
    p.start()
    printed = set()
    while p.isRunning():
        for name, q in qs.items():
            f = q.tryGet()
            if f is None:
                continue
            img = f.getFrame() if name == "depth" else f.getCvFrame()
            if name not in printed:
                print(f"{name:5s} type={f.getType().name:8s} shape={img.shape} dtype={img.dtype} "
                      f"min={img.min()} max={img.max()}")
                printed.add(name)
            if name == "depth":  # mm -> colour, 0.2-5 m
                img = cv2.applyColorMap(np.clip((img.astype(np.float32) - 200) / 4800 * 255, 0, 255).astype(np.uint8), cv2.COLORMAP_TURBO)
            cv2.imshow(name, img)
        if cv2.waitKey(1) == ord("q"):
            break
