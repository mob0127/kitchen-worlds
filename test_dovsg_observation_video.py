#!/usr/bin/env python3
# Xiao : 新增文件，用于本仓库对上游的扩展。
"""
DovSG Mock Observation Video Demo.

Creates a video showing:
- Left: Robot camera view with DovSG mock detection bounding boxes
- Right: Global top-down view with observed (green) / unobserved (red) labels
- Bottom: Scene graph relations and statistics panel

Usage:
    cd /home/jx/kitchen/kitchen-worlds
    conda activate kitchen
    python test_dovsg_observation_video.py

Output:
    outputs/dovsg_observation_test/demo_video.mp4
"""

import os
import sys
from os.path import join, dirname, abspath

ROOT = abspath(dirname(__file__))
sys.path.insert(0, join(ROOT, 'pybullet_planning'))
sys.path.insert(0, join(ROOT, 'pddlstream'))

import numpy as np
import imageio
import cv2

from pybullet_tools.utils import (
    connect, disconnect, get_pose, set_pose, Pose, Point, Euler,
    create_box, create_cylinder, TAN, RED, BLUE, GREEN, WHITE, YELLOW,
    get_bodies, get_image, get_camera_matrix,
)
from world_builder.world import World, State

# Define ORANGE color (not in pybullet_tools.utils)
ORANGE = (1.0, 0.65, 0.0, 1.0)
from world_builder.entities import Object, Movable, Supporter, Floor
from world_builder.dovsg_observation import MockDovSGPerception, DovSGObservationAdapter

OUTPUT_DIR = join(ROOT, 'outputs', 'dovsg_observation_test')
os.makedirs(OUTPUT_DIR, exist_ok=True)
VIDEO_PATH = join(OUTPUT_DIR, 'demo_video.mp4')

# Video settings
FPS = 15
WIDTH, HEIGHT = 1280, 720
CAM_W, CAM_H = 960, 720
FOV = 50.0
N_FRAMES = 60  # 4 seconds at 15fps

# Colors for drawing (BGR for OpenCV)
COLOR_DETECTED = (0, 255, 0)      # Green
COLOR_UNOBSERVED = (0, 0, 255)    # Red
COLOR_TEXT = (255, 255, 255)      # White
COLOR_BG = (30, 30, 30)           # Dark gray


def build_kitchen_scene(world):
    """Build a kitchen scene with counter, appliances, and ingredients."""
    # Floor
    floor_body = create_box(w=5.0, l=4.0, h=0.02, color=TAN)
    world.add_object(Floor(floor_body, category='floor', name='floor'))
    set_pose(floor_body, Pose(point=Point(x=0, y=0, z=-0.01)))

    # Main counter
    counter_body = create_box(w=1.5, l=0.7, h=0.05, color=WHITE)
    counter = world.add_object(Supporter(counter_body, category='supporter', name='counter'))
    set_pose(counter_body, Pose(point=Point(x=0.0, y=0.0, z=0.85)))

    # Counter legs
    for dx, dy in [(-0.7, -0.3), (0.7, -0.3), (-0.7, 0.3), (0.7, 0.3)]:
        leg = create_cylinder(radius=0.03, height=0.85, color=WHITE)
        set_pose(leg, Pose(point=Point(x=dx, y=dy, z=0.425)))
        world.add_object(Object(leg, category='furniture', name='counter_leg'))

    # Stove
    stove_body = create_box(w=0.6, l=0.6, h=0.05, color=(0.3, 0.3, 0.3, 1.0))
    stove = world.add_object(Supporter(stove_body, category='supporter', name='stove'))
    set_pose(stove_body, Pose(point=Point(x=-1.2, y=0.0, z=0.85)))
    for dx, dy in [(-0.25, -0.25), (0.25, -0.25), (-0.25, 0.25), (0.25, 0.25)]:
        leg = create_cylinder(radius=0.03, height=0.85, color=(0.3, 0.3, 0.3, 1.0))
        set_pose(leg, Pose(point=Point(x=-1.2 + dx, y=dy, z=0.425)))
        world.add_object(Object(leg, category='furniture', name='stove_leg'))

    # Fridge
    fridge_body = create_box(w=0.7, l=0.7, h=1.6, color=BLUE)
    fridge = world.add_object(Object(fridge_body, category='appliance', name='fridge'))
    set_pose(fridge_body, Pose(point=Point(x=1.5, y=-1.0, z=0.8)))

    # Robot base (simplified)
    robot_body = create_cylinder(radius=0.2, height=0.5, color=ORANGE)
    robot = world.add_object(Object(robot_body, category='robot', name='robot'))
    set_pose(robot_body, Pose(point=Point(x=-0.5, y=-1.5, z=0.25)))

    # === Ingredients ===
    # Chicken (yellow box on counter)
    chicken_body = create_box(w=0.12, l=0.08, h=0.06, mass=0.3, color=YELLOW)
    chicken = world.add_object(Movable(chicken_body, category='movable', name='chicken'))
    set_pose(chicken_body, Pose(point=Point(x=-0.3, y=-0.15, z=0.85 + 0.03)))
    world.add_to_cat(chicken_body, 'movable')
    counter.support_obj(chicken)

    # Carrot (orange cylinder on counter)
    carrot_body = create_cylinder(radius=0.03, height=0.15, mass=0.15, color=ORANGE)
    carrot = world.add_object(Movable(carrot_body, category='movable', name='carrot'))
    set_pose(carrot_body, Pose(point=Point(x=0.1, y=0.15, z=0.85 + 0.075)))
    world.add_to_cat(carrot_body, 'movable')
    counter.support_obj(carrot)

    # Onion (white sphere-like box on counter)
    onion_body = create_box(w=0.07, l=0.07, h=0.07, mass=0.1, color=(0.9, 0.9, 0.9, 1.0))
    onion = world.add_object(Movable(onion_body, category='movable', name='onion'))
    set_pose(onion_body, Pose(point=Point(x=0.3, y=-0.1, z=0.85 + 0.035)))
    world.add_to_cat(onion_body, 'movable')
    counter.support_obj(onion)

    # Pot (blue cylinder on stove)
    pot_body = create_cylinder(radius=0.12, height=0.15, mass=0.5, color=BLUE)
    pot = world.add_object(Movable(pot_body, category='movable', name='pot'))
    set_pose(pot_body, Pose(point=Point(x=-1.2, y=0.0, z=0.85 + 0.075)))
    world.add_to_cat(pot_body, 'movable')
    stove.support_obj(pot)

    # Salt (small red box hidden behind chicken)
    salt_body = create_box(w=0.05, l=0.05, h=0.08, mass=0.1, color=RED)
    salt = world.add_object(Movable(salt_body, category='movable', name='salt'))
    set_pose(salt_body, Pose(point=Point(x=-0.15, y=0.05, z=0.85 + 0.04)))
    world.add_to_cat(salt_body, 'movable')
    counter.support_obj(salt)

    # Water bottle (green cylinder on floor near fridge)
    water_body = create_cylinder(radius=0.04, height=0.25, mass=0.3, color=GREEN)
    water = world.add_object(Movable(water_body, category='movable', name='water'))
    set_pose(water_body, Pose(point=Point(x=1.5, y=0.2, z=0.125)))
    world.add_to_cat(water_body, 'movable')

    return world, robot_body


def get_camera_images(world, camera_pos, target_pos, segment=True):
    """Get RGB and segmentation from PyBullet at given camera position."""
    rgb, depth, seg, _, _ = get_image(
        camera_pos=camera_pos,
        target_pos=target_pos,
        width=CAM_W,
        height=CAM_H,
        vertical_fov=FOV,
        segment=segment,
        tiny=True,  # Use tiny renderer for headless compatibility
    )
    return rgb, seg


def draw_detection_boxes(rgb, instance_objects, body_to_name):
    """Draw DovSG mock detection boxes on RGB image."""
    img = np.ascontiguousarray(rgb.copy())
    if img.shape[2] == 4:
        img = np.ascontiguousarray(img[:, :, :3])  # Drop alpha

    for obj in instance_objects:
        masks = obj.get('masks', [])
        label = obj.get('class_name', 'unknown')
        body = obj.get('body', -1)

        if masks:
            # Aggregate all masks for this object
            all_ys, all_xs = [], []
            for _, mask in masks:
                ys, xs = np.where(mask)
                all_ys.extend(ys)
                all_xs.extend(xs)

            if len(all_xs) > 0:
                x1, y1 = int(min(all_xs)), int(min(all_ys))
                x2, y2 = int(max(all_xs)), int(max(all_ys))

                # Expand box slightly
                margin = 5
                x1, y1 = max(0, x1 - margin), max(0, y1 - margin)
                x2, y2 = min(CAM_W, x2 + margin), min(CAM_H, y2 + margin)

                color = tuple((obj.get('inst_color', np.array([0, 255, 0])) * 255).astype(np.uint8).tolist())
                color = (int(color[2]), int(color[1]), int(color[0]))  # RGB to BGR

                cv2.rectangle(img, (x1, y1), (x2, y2), color, 2)

                # Label background
                text = f"{label}"
                (tw, th), _ = cv2.getTextSize(text, cv2.FONT_HERSHEY_SIMPLEX, 0.6, 2)
                cv2.rectangle(img, (x1, y1 - th - 8), (x1 + tw, y1), color, -1)
                cv2.putText(img, text, (x1, y1 - 3),
                           cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)

    return img


def draw_global_view(world, observed_bodies, unobserved_bodies, robot_pos):
    """Render a top-down view and mark observed/unobserved objects."""
    # Top-down camera at high altitude
    top_pos = [0, 0, 5.0]
    target_pos = [0, 0, 0]
    rgb, _ = get_camera_images(world, top_pos, target_pos, segment=False)
    img = rgb[:, :, :3].copy()

    # Draw robot position marker
    rx, ry = int((robot_pos[0] + 2.5) / 5.0 * CAM_W), int((robot_pos[1] + 2.0) / 4.0 * CAM_H)
    cv2.circle(img, (rx, ry), 8, (0, 165, 255), -1)
    cv2.putText(img, 'ROBOT', (rx - 25, ry - 12),
               cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 165, 255), 2)

    # Mark observed objects (green circles)
    for body in observed_bodies:
        if body in world.BODY_TO_OBJECT:
            pose = get_pose(body)
            px, py = int((pose[0][0] + 2.5) / 5.0 * CAM_W), int((pose[0][1] + 2.0) / 4.0 * CAM_H)
            name = world.get_name(body)
            cv2.circle(img, (px, py), 5, COLOR_DETECTED, -1)
            cv2.putText(img, name[:8], (px + 8, py),
                       cv2.FONT_HERSHEY_SIMPLEX, 0.4, COLOR_DETECTED, 1)

    # Mark unobserved objects (red circles)
    for body in unobserved_bodies:
        if body in world.BODY_TO_OBJECT:
            pose = get_pose(body)
            px, py = int((pose[0][0] + 2.5) / 5.0 * CAM_W), int((pose[0][1] + 2.0) / 4.0 * CAM_H)
            name = world.get_name(body)
            cv2.circle(img, (px, py), 5, COLOR_UNOBSERVED, -1)
            cv2.putText(img, name[:8], (px + 8, py),
                       cv2.FONT_HERSHEY_SIMPLEX, 0.4, COLOR_UNOBSERVED, 1)

    return img


def create_info_panel(observed_names, unobserved_names, scene_graph, frame_idx, n_frames):
    """Create an information panel showing detection stats and scene graph."""
    panel = np.full((200, WIDTH, 3), COLOR_BG, dtype=np.uint8)

    # Title
    cv2.putText(panel, f"DovSG Mock Observation Demo  |  Frame {frame_idx+1}/{n_frames}",
               (20, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.8, COLOR_TEXT, 2)

    # Observed list (left)
    x_left = 20
    cv2.putText(panel, f"OBSERVED ({len(observed_names)}):",
               (x_left, 60), cv2.FONT_HERSHEY_SIMPLEX, 0.6, COLOR_DETECTED, 2)
    for i, name in enumerate(observed_names[:8]):
        cv2.putText(panel, f"  {name}",
                   (x_left, 85 + i * 20), cv2.FONT_HERSHEY_SIMPLEX, 0.5, COLOR_TEXT, 1)
    if len(observed_names) > 8:
        cv2.putText(panel, f"  ... and {len(observed_names)-8} more",
                   (x_left, 85 + 8 * 20), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (150, 150, 150), 1)

    # Unobserved list (middle)
    x_mid = 350
    cv2.putText(panel, f"UNOBSERVED ({len(unobserved_names)}):",
               (x_mid, 60), cv2.FONT_HERSHEY_SIMPLEX, 0.6, COLOR_UNOBSERVED, 2)
    for i, name in enumerate(unobserved_names[:8]):
        cv2.putText(panel, f"  {name}",
                   (x_mid, 85 + i * 20), cv2.FONT_HERSHEY_SIMPLEX, 0.5, COLOR_TEXT, 1)
    if len(unobserved_names) > 8:
        cv2.putText(panel, f"  ... and {len(unobserved_names)-8} more",
                   (x_mid, 85 + 8 * 20), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (150, 150, 150), 1)

    # Scene graph (right)
    x_right = 700
    cv2.putText(panel, "SCENE GRAPH:",
               (x_right, 60), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 0), 2)
    relations = scene_graph.get_object_relations()
    for i, (child, parent, rel) in enumerate(relations[:6]):
        text = f"  {child} [{rel}] {parent}"
        cv2.putText(panel, text[:50],
                   (x_right, 85 + i * 20), cv2.FONT_HERSHEY_SIMPLEX, 0.5, COLOR_TEXT, 1)

    # Stats (far right)
    x_stat = 1050
    total = len(observed_names) + len(unobserved_names)
    rate = len(observed_names) / max(total, 1) * 100
    cv2.putText(panel, "STATISTICS:",
               (x_stat, 60), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 0), 2)
    cv2.putText(panel, f"  Total: {total}",
               (x_stat, 85), cv2.FONT_HERSHEY_SIMPLEX, 0.5, COLOR_TEXT, 1)
    cv2.putText(panel, f"  Detected: {len(observed_names)}",
               (x_stat, 105), cv2.FONT_HERSHEY_SIMPLEX, 0.5, COLOR_DETECTED, 1)
    cv2.putText(panel, f"  Missing: {len(unobserved_names)}",
               (x_stat, 125), cv2.FONT_HERSHEY_SIMPLEX, 0.5, COLOR_UNOBSERVED, 1)
    cv2.putText(panel, f"  Rate: {rate:.0f}%",
               (x_stat, 145), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 0), 1)

    return panel


def composite_frame(local_view, global_view, info_panel):
    """Compose local view (left), global view (right), and info panel (bottom)."""
    # Resize views to fit
    local_resized = cv2.resize(local_view, (720, 540))
    global_resized = cv2.resize(global_view, (560, 540))

    # Top half: side by side
    top = np.hstack([local_resized, global_resized])

    # Add labels
    cv2.putText(top, "LOCAL: Robot Camera + DovSG Detections",
               (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)
    cv2.putText(top, "GLOBAL: Top-Down View (Green=Observed, Red=Unobserved)",
               (650, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)

    # Full frame
    frame = np.vstack([top, info_panel])
    return frame


def main():
    print("=" * 60)
    print(" DovSG Mock Observation - Video Demo")
    print("=" * 60)
    print(f"Output: {VIDEO_PATH}")
    print(f"Frames: {N_FRAMES} @ {FPS}fps = {N_FRAMES/FPS:.1f}s")

    # Connect headless
    connect(use_gui=False)
    print("\n[1/5] Building kitchen scene...")
    world, robot_body = build_kitchen_scene(world=World(time_step=1e-3, segment=True))
    print(f"  Created {len(world.objects)} objects")

    # Setup perception
    perception = MockDovSGPerception(world, min_visible_pixels=50)

    # Camera trajectory: robot tours around the kitchen counter
    # Design rationale:
    # - Counter top is at z=0.85, objects sit at z=0.88~0.93
    # - Human eye level ~1.5m; camera at 1.5m for a comfortable downward view
    # - Look at counter-top center (z=0.88) so the view is always ON the counter,
    #   not under it
    # - Larger radius (1.8m) to see the whole kitchen (counter + stove + fridge)
    #   at FOV=50deg: at 1.8m distance, view width ~1.7m, enough for main area
    radius = 1.8
    height = 1.50
    target = np.array([0.0, 0.0, 0.88])

    def interpolate_tour(t):
        """Interpolate along the waypoint tour. t in [0, 1]."""
        angle = 2 * np.pi * t
        # Very slight height variation, keep well above counter
        cam_z = height + 0.05 * np.sin(4 * np.pi * t)
        cam_x = radius * np.cos(angle)
        cam_y = radius * np.sin(angle)
        # Dynamic target: pan look-at point so we sweep across the kitchen
        # When on right side, look slightly left; when on left, look slightly right
        target_x = 0.20 * np.cos(angle + np.pi/2)
        target_y = 0.20 * np.sin(angle + np.pi/2)
        return [cam_x, cam_y, cam_z], np.array([target_x, target_y, 0.88])

    print("\n[2/5] Rendering frames...")
    frames = []
    camera_positions = []

    for frame_idx in range(N_FRAMES):
        t = frame_idx / N_FRAMES
        camera_pos, dynamic_target = interpolate_tour(t)
        camera_positions.append(camera_pos)

        # Move robot to follow camera (robot is the camera platform)
        robot_x = 0.85 * radius * np.cos(2 * np.pi * t + 0.3)
        robot_y = 0.85 * radius * np.sin(2 * np.pi * t + 0.3)
        set_pose(robot_body, Pose(point=Point(x=robot_x, y=robot_y, z=0.25)))

        # Override target for this frame
        target = dynamic_target

        # === Render local camera view ===
        rgb_local, seg_local = get_camera_images(world, camera_pos, target, segment=True)

        # Build mock camera image for perception
        class MockCamImg:
            def __init__(self, rgb, seg):
                self.rgbPixels = rgb
                self.depthPixels = np.zeros((CAM_H, CAM_W))
                self.segmentationMaskBuffer = seg
                self.camera_pose = (camera_pos, (0, 0, 0, 1))
                self.camera_matrix = get_camera_matrix(CAM_W, CAM_H, 400)

        cam_img = MockCamImg(rgb_local, seg_local)

        # Run DovSG mock perception
        instance_objects, scene_graph, _ = perception.perceive([cam_img])

        # Detected bodies
        observed_bodies = set()
        for obj in instance_objects:
            body = obj.get('body')
            if body is not None:
                observed_bodies.add(body)

        all_bodies = set(world.objects)
        unobserved_bodies = all_bodies - observed_bodies

        # Draw detection boxes on local view
        body_to_name = {b: world.get_name(b) for b in world.BODY_TO_OBJECT}
        local_view = draw_detection_boxes(rgb_local, instance_objects, body_to_name)

        # === Render global top-down view ===
        robot_pose = get_pose(robot_body)
        global_view = draw_global_view(world, observed_bodies, unobserved_bodies, robot_pose[0])

        # === Info panel ===
        observed_names = sorted([world.get_name(b) for b in observed_bodies if b in world.BODY_TO_OBJECT])
        unobserved_names = sorted([world.get_name(b) for b in unobserved_bodies if b in world.BODY_TO_OBJECT])
        info_panel = create_info_panel(observed_names, unobserved_names, scene_graph, frame_idx, N_FRAMES)

        # === Composite ===
        frame = composite_frame(local_view, global_view, info_panel)
        frames.append(frame)

        if (frame_idx + 1) % 15 == 0:
            print(f"  Rendered {frame_idx + 1}/{N_FRAMES} frames, "
                  f"detected={len(observed_bodies)}, unobserved={len(unobserved_bodies)}")

    disconnect()

    # === Write video ===
    print(f"\n[3/5] Writing video ({len(frames)} frames)...")
    writer = imageio.get_writer(VIDEO_PATH, fps=FPS, codec='libx264', quality=8)
    for frame in frames:
        writer.append_data(cv2.cvtColor(frame, cv2.COLOR_BGR2RGB))
    writer.close()

    print(f"\n[4/5] Video saved: {VIDEO_PATH}")
    print(f"  File size: {os.path.getsize(VIDEO_PATH) / (1024*1024):.1f} MB")

    # === Also save a few key frames as PNG ===
    print("\n[5/5] Saving key frames...")
    key_indices = [0, N_FRAMES // 4, N_FRAMES // 2, 3 * N_FRAMES // 4, N_FRAMES - 1]
    for idx in key_indices:
        path = join(OUTPUT_DIR, f'frame_{idx:03d}.png')
        cv2.imwrite(path, frames[idx])
        print(f"  {path}")

    print("\n" + "=" * 60)
    print(" Done! Play the video with:")
    print(f"   vlc {VIDEO_PATH}")
    print(f"   or: ffplay {VIDEO_PATH}")
    print("=" * 60)


if __name__ == '__main__':
    main()
