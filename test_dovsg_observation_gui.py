#!/usr/bin/env python3
# Xiao : 新增文件，用于本仓库对上游的扩展。
"""
GUI test script for DovSG observation integration in kitchen-worlds (Mock Mode).

This script:
1. Opens PyBullet with GUI
2. Creates a simple scene with a table and objects
3. Visualizes the scene from camera viewpoints
4. Runs DovSG mock perception and shows detected vs unobserved objects
5. Saves camera images + detection visualizations to disk

Usage:
    cd /home/jx/kitchen/kitchen-worlds
    conda activate kitchen
    python test_dovsg_observation_gui.py

Press Enter in the terminal to step through observations.
"""

import os
import sys
from os.path import join, dirname, abspath, exists

ROOT = abspath(dirname(__file__))
sys.path.insert(0, join(ROOT, 'pybullet_planning'))
sys.path.insert(0, join(ROOT, 'pddlstream'))

import numpy as np
import pybullet as p

from pybullet_tools.utils import (
    connect, disconnect, get_pose, set_pose, Pose, Point, Euler,
    create_box, create_cylinder, TAN, RED, BLUE, GREEN, WHITE,
    unit_pose, get_bodies, set_camera_pose, wait_for_user,
    BodySaver,
)
from world_builder.world import World, State
from world_builder.entities import Object, Movable, Supporter, Floor
from world_builder.dovsg_observation import MockDovSGPerception, DovSGObservationAdapter

OUTPUT_DIR = join(ROOT, 'outputs', 'dovsg_observation_test')
os.makedirs(OUTPUT_DIR, exist_ok=True)


def build_scene(world):
    """Build a kitchen-like scene with multiple objects."""
    # Floor
    floor_body = create_box(w=4.0, l=4.0, h=0.01, color=TAN)
    floor = world.add_object(Floor(floor_body, category='floor', name='floor'))
    set_pose(floor_body, Pose(point=Point(x=2.0, y=0.0, z=-0.005)))

    # Counter / Table
    table_body = create_box(w=1.2, l=0.7, h=0.05, color=WHITE)
    table = world.add_object(Supporter(table_body, category='supporter', name='counter'))
    set_pose(table_body, Pose(point=Point(x=0.6, y=0.0, z=0.85)))

    # Legs
    leg_h = 0.85
    for dx, dy in [(-0.55, -0.3), (0.55, -0.3), (-0.55, 0.3), (0.55, 0.3)]:
        leg = create_cylinder(radius=0.03, height=leg_h, color=WHITE)
        set_pose(leg, Pose(point=Point(x=0.6 + dx, y=dy, z=leg_h / 2)))
        world.add_object(Object(leg, category='furniture', name=f'leg_{int(dx*100)}_{int(dy*100)}'))

    # Objects on table
    # Apple (red box)
    apple_body = create_box(w=0.08, l=0.08, h=0.08, mass=0.2, color=RED)
    apple = world.add_object(Movable(apple_body, category='movable', name='apple'))
    set_pose(apple_body, Pose(point=Point(x=0.4, y=-0.15, z=0.85 + 0.04)))
    world.add_to_cat(apple_body, 'movable')
    table.support_obj(apple)

    # Bottle (blue cylinder)
    bottle_body = create_cylinder(radius=0.04, height=0.18, mass=0.3, color=BLUE)
    bottle = world.add_object(Movable(bottle_body, category='movable', name='bottle'))
    set_pose(bottle_body, Pose(point=Point(x=0.7, y=0.1, z=0.85 + 0.09)))
    world.add_to_cat(bottle_body, 'movable')
    table.support_obj(bottle)

    # Orange (green box on floor, not visible from top camera)
    orange_body = create_box(w=0.1, l=0.1, h=0.1, mass=0.2, color=GREEN)
    orange = world.add_object(Movable(orange_body, category='movable', name='orange'))
    set_pose(orange_body, Pose(point=Point(x=1.8, y=0.8, z=0.05)))
    world.add_to_cat(orange_body, 'movable')

    # Mug (small cylinder hidden behind bottle)
    mug_body = create_cylinder(radius=0.05, height=0.12, mass=0.25, color=RED)
    mug = world.add_object(Movable(mug_body, category='movable', name='mug'))
    set_pose(mug_body, Pose(point=Point(x=0.55, y=0.2, z=0.85 + 0.06)))
    world.add_to_cat(mug_body, 'movable')
    table.support_obj(mug)

    return world


def save_camera_image(cam_img, name, output_dir=OUTPUT_DIR):
    """Save RGB, depth, and segmentation images."""
    import matplotlib.pyplot as plt

    fig, axes = plt.subplots(1, 3, figsize=(15, 4))

    # RGB
    rgb = cam_img.rgbPixels[:, :, :3]  # Drop alpha
    axes[0].imshow(rgb.astype(np.uint8))
    axes[0].set_title('RGB')
    axes[0].axis('off')

    # Depth
    depth = cam_img.depthPixels
    axes[1].imshow(depth, cmap='viridis')
    axes[1].set_title('Depth')
    axes[1].axis('off')

    # Segmentation
    seg = cam_img.segmentationMaskBuffer
    if seg is not None:
        # Colorize segmentation
        unique_ids = np.unique(seg)
        seg_vis = np.zeros((*seg.shape, 3), dtype=np.uint8)
        np.random.seed(42)
        for uid in unique_ids:
            if uid == -1:
                continue
            color = np.random.randint(0, 255, size=3)
            seg_vis[seg == uid] = color
        axes[2].imshow(seg_vis)
        axes[2].set_title('Segmentation')
        axes[2].axis('off')

    plt.tight_layout()
    path = join(output_dir, f'{name}_camera.png')
    plt.savefig(path, dpi=150, bbox_inches='tight')
    plt.close()
    print(f"    Saved camera image: {path}")
    return rgb


def visualize_detections(rgb, instance_objects, name, output_dir=OUTPUT_DIR):
    """Draw bounding boxes and labels on the image."""
    try:
        import cv2
    except ImportError:
        print("    [Warning] opencv not available, skipping detection visualization")
        return

    img = rgb.copy()
    H, W = img.shape[:2]

    for obj in instance_objects:
        masks = obj.get('masks', [])
        label = obj.get('class_name', 'unknown')
        body = obj.get('body', -1)

        # Use the first mask to compute bbox
        if masks:
            _, mask = masks[0]
            ys, xs = np.where(mask)
            if len(xs) > 0:
                x1, y1 = int(xs.min()), int(ys.min())
                x2, y2 = int(xs.max()), int(ys.max())
                color = tuple((obj.get('inst_color', np.array([0, 255, 0])) * 255).astype(np.uint8).tolist())
                color = (int(color[0]), int(color[1]), int(color[2]))
                cv2.rectangle(img, (x1, y1), (x2, y2), color, 2)
                text = f"{label} (body={body})"
                cv2.putText(img, text, (x1, max(y1 - 5, 15)),
                           cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 1)

    path = join(output_dir, f'{name}_detections.png')
    cv2.imwrite(path, cv2.cvtColor(img, cv2.COLOR_RGB2BGR))
    print(f"    Saved detection visualization: {path}")


def print_observation_summary(obs, world, label):
    """Pretty-print observation results."""
    print(f"\n{'='*60}")
    print(f"  {label}")
    print(f"{'='*60}")

    print(f"  Detected objects ({len(obs.obj_poses) if obs.obj_poses else 0}):")
    if obs.obj_poses:
        for body in sorted(obs.obj_poses.keys()):
            name = world.get_name(body) if body in world.BODY_TO_OBJECT else str(body)
            print(f"    ✅ {name} (body={body})")

    print(f"  Unobserved objects ({len(obs.unobserved_objs) if obs.unobserved_objs else 0}):")
    if obs.unobserved_objs:
        for body in sorted(obs.unobserved_objs.keys()):
            name = world.get_name(body) if body in world.BODY_TO_OBJECT else str(body)
            print(f"    ❌ {name} (body={body})")

    print(f"  Image: RGB={obs.rgb_image is not None}, Depth={obs.depth_image is not None}")


def main():
    print("=" * 60)
    print(" DovSG Mock Observation Test (GUI Mode)")
    print("=" * 60)
    print(f"Output dir: {OUTPUT_DIR}")
    print("\nStep 1: Opening PyBullet with GUI...")

    # GUI mode
    connect(use_gui=True)
    p.configureDebugVisualizer(p.COV_ENABLE_GUI, 1)
    p.configureDebugVisualizer(p.COV_ENABLE_SHADOWS, 1)

    # Create world
    world = World(time_step=1e-3, segment=True)
    build_scene(world)

    # Set a nice default camera view
    set_camera_pose(camera_point=[2.5, -2.5, 2.0], target_point=[0.5, 0.0, 0.5])

    # Add observation cameras
    world.set_camera_points(
        front_camera_point=Point(x=1.5, y=-1.5, z=1.8),
        downward_camera_point=Point(x=1.5, y=-1.5, z=2.2),
    )
    world.initiate_observation_cameras()
    print(f"Cameras: {len(world.cameras)}")

    # Let user admire the scene
    print("\nStep 2: Scene loaded. Press Enter to continue...")
    input()

    # ------------------------------------------------------------------
    # Test 1: Full ground truth observation
    # ------------------------------------------------------------------
    print("\n--- Test 1: Full Ground Truth (observation_model=None) ---")
    state_full = State(world, objects=world.objects, observation_model=None, grasp_types=[])
    obs_full = state_full.sample_observation(include_poses=True, include_facts=False)
    print_observation_summary(obs_full, world, "FULL GROUND TRUTH")
    print("  -> This is what the simulator knows about ALL objects.")

    print("\nPress Enter to continue...")
    input()

    # ------------------------------------------------------------------
    # Test 2: Exposed observation (camera-based, PyBullet segmentation)
    # ------------------------------------------------------------------
    print("\n--- Test 2: Exposed Observation (camera-based) ---")
    # Get camera images first
    camera_kwargs = dict(include_rgb=True, include_depth=True, include_segment=True)
    camera_images = []
    for i, camera in enumerate(world.cameras):
        cam_img = state_full.camera_observation(camera=camera, **camera_kwargs)
        camera_images.append(cam_img)
        rgb = save_camera_image(cam_img, f'exposed_cam{i}')

    from world_builder.world_utils import get_objs_in_camera_images
    visible_bodies = get_objs_in_camera_images(camera_images, world=world, save=True)
    print(f"  PyBullet exposed mode sees {len(visible_bodies)} bodies: {visible_bodies}")
    print("  -> Saved exposed camera images.")

    print("\nPress Enter to continue...")
    input()

    # ------------------------------------------------------------------
    # Test 3: DovSG Mock Observation
    # ------------------------------------------------------------------
    print("\n--- Test 3: DovSG Mock Observation ---")
    state_dovsg = State(world, objects=world.objects, observation_model='dovsg',
                        grasp_types=[], unobserved_objs={})
    obs_dovsg = state_dovsg.sample_observation(include_poses=True, include_facts=False)

    print_observation_summary(obs_dovsg, world, "DOVSG MOCK PERCEPTION")

    # Run perception manually to get detections for visualization
    perception = MockDovSGPerception(world)
    instance_objects, scene_graph, _ = perception.perceive(camera_images)

    print(f"\n  Scene Graph Relations:")
    for child_id, parent_id, relation in scene_graph.get_object_relations():
        print(f"    {child_id} --[{relation}]--> {parent_id}")

    # Visualize detections on camera 0
    rgb0 = camera_images[0].rgbPixels[:, :, :3]
    visualize_detections(rgb0, instance_objects, 'dovsg_mock')

    print("\n  -> Saved DovSG detection visualization.")
    print("\nPress Enter to continue...")
    input()

    # ------------------------------------------------------------------
    # Comparison
    # ------------------------------------------------------------------
    print(f"\n{'='*60}")
    print(" COMPARISON")
    print(f"{'='*60}")
    full_set = set(obs_full.obj_poses.keys()) if obs_full.obj_poses else set()
    dovsg_set = set(obs_dovsg.obj_poses.keys()) if obs_dovsg.obj_poses else set()
    unobserved_set = set(obs_dovsg.unobserved_objs.keys()) if obs_dovsg.unobserved_objs else set()

    print(f"  Full ground truth:  {len(full_set)} objects")
    print(f"  DovSG detected:     {len(dovsg_set)} objects")
    print(f"  DovSG unobserved:   {len(unobserved_set)} objects")
    print(f"  Detection rate:     {len(dovsg_set)/max(len(full_set),1)*100:.1f}%")

    print(f"\n{'='*60}")
    print(" All outputs saved to:")
    print(f"   {OUTPUT_DIR}")
    print(f"{'='*60}")

    print("\nPress Enter to exit and close PyBullet...")
    input()
    disconnect()
    print("Done!")


if __name__ == '__main__':
    main()
