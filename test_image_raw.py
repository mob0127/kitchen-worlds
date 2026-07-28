# Xiao : 新增文件，用于本仓库对上游的扩展。
import pybullet as p
import numpy as np

client = p.connect(p.DIRECT)
print("client:", client)

box = p.createMultiBody(
    baseMass=1,
    baseCollisionShapeIndex=p.createCollisionShape(p.GEOM_BOX, halfExtents=[0.5, 0.5, 0.5]),
    baseVisualShapeIndex=p.createVisualShape(p.GEOM_BOX, halfExtents=[0.5, 0.5, 0.5], rgbaColor=[1, 0, 0, 1]),
    basePosition=[0, 0, 0.5],
)

print("bodies:", [p.getBodyUniqueId(i) for i in range(p.getNumBodies())])

w, h, rgb, d, seg = p.getCameraImage(
    width=640, height=480,
    viewMatrix=p.computeViewMatrix(cameraEyePosition=[2, 2, 2], cameraTargetPosition=[0, 0, 0], cameraUpVector=[0, 0, 1]),
    projectionMatrix=p.computeProjectionMatrixFOV(fov=60, aspect=640/480, nearVal=0.02, farVal=5.0),
    renderer=p.ER_TINY_RENDERER,
    physicsClientId=client,
)

rgb = np.array(rgb).reshape(h, w, 4)
print("rgb min/max:", rgb.min(), rgb.max(), "shape:", rgb.shape)

from PIL import Image
Image.fromarray(rgb).save('/tmp/test_raw_tiny.png')
print("saved /tmp/test_raw_tiny.png")

p.disconnect()
