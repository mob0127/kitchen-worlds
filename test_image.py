# Xiao : 新增文件，用于本仓库对上游的扩展。
from __future__ import print_function
import sys
from os.path import join, abspath, dirname
RD = abspath(dirname(__file__))
sys.path.extend([join(RD), join(RD, 'pddlstream'), join(RD, 'pybullet_planning'), join(RD, 'lisdf')])

from pybullet_tools.utils import connect, get_image, save_image, get_bodies, create_box, set_point, Point, disconnect
import pybullet as p

client = connect(use_gui=False)
print("client:", client)

box = create_box(1, 1, 1, color=(1, 0, 0, 1))
set_point(box, Point(0, 0, 0.5))

print("bodies:", get_bodies())

camera_image = get_image(camera_pos=[2, 2, 2], target_pos=[0, 0, 0], width=640, height=480, tiny=True)
rgb = camera_image.rgbPixels
print("rgb min/max:", rgb.min(), rgb.max(), "shape:", rgb.shape, "dtype:", rgb.dtype)

save_image('/tmp/test_tiny.png', rgb)
print("saved /tmp/test_tiny.png")

disconnect()
