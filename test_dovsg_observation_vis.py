#!/usr/bin/env python3
# Xiao : 新增文件，用于本仓库对上游的扩展。
"""
DovSG Mock Observation Test with Matplotlib Visualization.

NO OpenGL / NO GUI window required. All visualizations are saved as PNG images.
Perfect for headless servers or machines with broken Mesa drivers.

Usage:
    cd /home/jx/kitchen/kitchen-worlds
    conda activate kitchen
    python test_dovsg_observation_vis.py

Outputs saved to: outputs/dovsg_observation_test/
"""

import os
import sys
from os.path import join, dirname, abspath

ROOT = abspath(dirname(__file__))
sys.path.insert(0, join(ROOT, 'pybullet_planning'))
sys.path.insert(0, join(ROOT, 'pddlstream'))

import numpy as np
import matplotlib
matplotlib.use('Agg')  # No GUI backend, just save images
import matplotlib.pyplot as plt

from pybullet_tools.utils import (
    connect, disconnect, get_pose, set_pose, Pose, Point,
    create_box, create_cylinder, TAN, RED, BLUE, GREEN, WHITE,
    get_bodies,
)
from world_builder.world import World, State
from world_builder.entities import Object, Movable, Supporter, Floor
from world_builder.dovsg_observation import MockDovSGPerception

OUTPUT_DIR = join(ROOT, 'outputs', 'dovsg_observation_test')
os.makedirs(OUTPUT_DIR, exist_ok=True)


def build_scene(world):
    """Build a scene with various objects for testing partial observation."""
    # Floor
    floor_body = create_box(w=4.0, l=4.0, h=0.01, color=TAN)
    world.add_object(Floor(floor_body, category='floor', name='floor'))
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
    apple_body = create_box(w=0.08, l=0.08, h=0.08, mass=0.2, color=RED)
    apple = world.add_object(Movable(apple_body, category='movable', name='apple'))
    set_pose(apple_body, Pose(point=Point(x=0.4, y=-0.15, z=0.85 + 0.04)))
    world.add_to_cat(apple_body, 'movable')
    table.support_obj(apple)

    bottle_body = create_cylinder(radius=0.04, height=0.18, mass=0.3, color=BLUE)
    bottle = world.add_object(Movable(bottle_body, category='movable', name='bottle'))
    set_pose(bottle_body, Pose(point=Point(x=0.7, y=0.1, z=0.85 + 0.09)))
    world.add_to_cat(bottle_body, 'movable')
    table.support_obj(bottle)

    # Orange on floor (might be occluded from some camera angles)
    orange_body = create_box(w=0.1, l=0.1, h=0.1, mass=0.2, color=GREEN)
    orange = world.add_object(Movable(orange_body, category='movable', name='orange'))
    set_pose(orange_body, Pose(point=Point(x=1.8, y=0.8, z=0.05)))
    world.add_to_cat(orange_body, 'movable')

    # Mug behind bottle
    mug_body = create_cylinder(radius=0.05, height=0.12, mass=0.25, color=RED)
    mug = world.add_object(Movable(mug_body, category='movable', name='mug'))
    set_pose(mug_body, Pose(point=Point(x=0.55, y=0.2, z=0.85 + 0.06)))
    world.add_to_cat(mug_body, 'movable')
    table.support_obj(mug)

    return world


def save_camera_image(cam_img, name):
    """Save RGB, depth, and segmentation images."""
    fig, axes = plt.subplots(1, 3, figsize=(15, 4))

    rgb = cam_img.rgbPixels[:, :, :3]
    axes[0].imshow(rgb.astype(np.uint8))
    axes[0].set_title('RGB')
    axes[0].axis('off')

    depth = cam_img.depthPixels
    axes[1].imshow(depth, cmap='viridis')
    axes[1].set_title('Depth')
    axes[1].axis('off')

    seg = cam_img.segmentationMaskBuffer
    if seg is not None:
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
    path = join(OUTPUT_DIR, f'{name}_camera.png')
    plt.savefig(path, dpi=150, bbox_inches='tight')
    plt.close()
    return rgb


def visualize_detections(rgb, instance_objects, name):
    """Draw bounding boxes and labels on the image."""
    fig, ax = plt.subplots(1, 1, figsize=(10, 7))
    ax.imshow(rgb.astype(np.uint8))

    for obj in instance_objects:
        masks = obj.get('masks', [])
        label = obj.get('class_name', 'unknown')
        body = obj.get('body', -1)

        if masks:
            _, mask = masks[0]
            ys, xs = np.where(mask)
            if len(xs) > 0:
                x1, y1 = int(xs.min()), int(ys.min())
                x2, y2 = int(xs.max()), int(ys.max())
                color = obj.get('inst_color', np.array([0, 1, 0]))
                rect = plt.Rectangle((x1, y1), x2 - x1, y2 - y1,
                                     linewidth=2, edgecolor=color, facecolor='none')
                ax.add_patch(rect)
                ax.text(x1, max(y1 - 5, 15), f'{label} (body={body})',
                       color=color, fontsize=10, weight='bold',
                       bbox=dict(boxstyle='round', facecolor='white', alpha=0.7))

    ax.set_title(f'DovSG Mock Detections: {name}')
    ax.axis('off')
    path = join(OUTPUT_DIR, f'{name}_detections.png')
    plt.savefig(path, dpi=150, bbox_inches='tight')
    plt.close()
    print(f"    Saved: {path}")


def visualize_comparison(world, obs_full, obs_dovsg, camera_images, instance_objects):
    """Create a comprehensive comparison figure."""
    fig = plt.figure(figsize=(18, 10))
    gs = fig.add_gridspec(3, 3, hspace=0.3, wspace=0.2)

    full_set = set(obs_full.obj_poses.keys()) if obs_full.obj_poses else set()
    dovsg_set = set(obs_dovsg.obj_poses.keys()) if obs_dovsg.obj_poses else set()
    unobserved_set = set(obs_dovsg.unobserved_objs.keys()) if obs_dovsg.unobserved_objs else set()

    # --- Row 0: Camera views ---
    for i, cam_img in enumerate(camera_images[:3]):
        ax = fig.add_subplot(gs[0, i])
        rgb = cam_img.rgbPixels[:, :, :3].astype(np.uint8)
        ax.imshow(rgb)
        ax.set_title(f'Camera {i} View')
        ax.axis('off')

    # --- Row 1: Ground Truth vs DovSG ---
    ax_full = fig.add_subplot(gs[1, 0])
    ax_full.text(0.5, 0.5, f'FULL GROUND TRUTH\n\n{len(full_set)} objects detected\n\n' +
                 '\n'.join([f'  {world.get_name(b)}' for b in sorted(full_set)[:15]]),
                 transform=ax_full.transAxes, fontsize=12, verticalalignment='center',
                 horizontalalignment='center', family='monospace',
                 bbox=dict(boxstyle='round', facecolor='lightgreen', alpha=0.8))
    ax_full.set_xlim(0, 1)
    ax_full.set_ylim(0, 1)
    ax_full.axis('off')

    ax_dovsg = fig.add_subplot(gs[1, 1])
    ax_dovsg.text(0.5, 0.5, f'DOVSG MOCK\n\n{len(dovsg_set)} detected\n{len(unobserved_set)} unobserved\n\n' +
                  'DETECTED:\n' + '\n'.join([f'  {world.get_name(b)}' for b in sorted(dovsg_set)]) +
                  '\n\nUNOBSERVED:\n' + '\n'.join([f'  {world.get_name(b)}' for b in sorted(unobserved_set)]),
                  transform=ax_dovsg.transAxes, fontsize=11, verticalalignment='center',
                  horizontalalignment='center', family='monospace',
                  bbox=dict(boxstyle='round', facecolor='lightyellow', alpha=0.8))
    ax_dovsg.set_xlim(0, 1)
    ax_dovsg.set_ylim(0, 1)
    ax_dovsg.axis('off')

    ax_stats = fig.add_subplot(gs[1, 2])
    detection_rate = len(dovsg_set) / max(len(full_set), 1) * 100
    ax_stats.text(0.5, 0.5, f'STATISTICS\n\n' +
                  f'Total objects: {len(full_set)}\n' +
                  f'Detected: {len(dovsg_set)}\n' +
                  f'Unobserved: {len(unobserved_set)}\n' +
                  f'Detection rate: {detection_rate:.1f}%\n\n' +
                  f'Scene graph relations: {len([r for r in instance_objects])}',
                  transform=ax_stats.transAxes, fontsize=12, verticalalignment='center',
                  horizontalalignment='center', family='monospace',
                  bbox=dict(boxstyle='round', facecolor='lightblue', alpha=0.8))
    ax_stats.set_xlim(0, 1)
    ax_stats.set_ylim(0, 1)
    ax_stats.axis('off')

    # --- Row 2: Scene Graph ---
    ax_graph = fig.add_subplot(gs[2, :])
    ax_graph.set_xlim(0, 10)
    ax_graph.set_ylim(0, 3)
    ax_graph.axis('off')
    ax_graph.set_title('Scene Graph (Mock)', fontsize=14, weight='bold')

    # Draw simple tree
    y_level = {0: 2.5, 1: 1.5, 2: 0.5}
    x_positions = {}
    node_idx = 0

    # Root
    ax_graph.add_patch(plt.Circle((5, 2.5), 0.3, color='lightgray', ec='black'))
    ax_graph.text(5, 2.5, 'floor', ha='center', va='center', fontsize=10)

    # Level 1: supporters
    supporters = [obj for obj in instance_objects
                  if any(r[2] == 'on' and r[1] == 'floor_0'
                        for r in obj.get('_relations', []))]
    # Actually, let's just draw all objects with their relations
    x_positions['floor_0'] = 5

    # Collect relations from scene graph
    # We'll draw a simplified version
    children = [obj for obj in instance_objects]
    n_children = len(children)
    if n_children > 0:
        xs = np.linspace(1, 9, n_children)
        for i, obj in enumerate(children):
            x = xs[i]
            y = 1.0
            label = obj.get('class_name', '?')
            color = obj.get('inst_color', np.array([0.5, 0.5, 0.5]))
            ax_graph.add_patch(plt.Circle((x, y), 0.25, color=color, ec='black', alpha=0.7))
            ax_graph.text(x, y, label, ha='center', va='center', fontsize=8)
            # Draw edge to floor
            ax_graph.annotate('', xy=(x, y + 0.25), xytext=(5, 2.2),
                             arrowprops=dict(arrowstyle='->', color='gray', lw=1))

    path = join(OUTPUT_DIR, 'comparison_summary.png')
    plt.savefig(path, dpi=150, bbox_inches='tight')
    plt.close()
    print(f"\n  Saved comparison: {path}")


def main():
    print("=" * 60)
    print(" DovSG Mock Observation Test (Matplotlib Visualization)")
    print("=" * 60)
    print(f"Output dir: {OUTPUT_DIR}")
    print("\n[1/4] Starting PyBullet (headless)...")

    connect(use_gui=False)
    world = World(time_step=1e-3, segment=True)
    build_scene(world)

    # Setup cameras with explicit look-at points
    # Front camera looking at table
    world.add_camera(
        camera_point=[1.2, -1.2, 1.5],
        target_point=[0.6, 0.0, 0.85],
        name='front',
    )
    # Side camera looking at table from another angle
    world.add_camera(
        camera_point=[-0.5, 1.0, 1.2],
        target_point=[0.6, 0.0, 0.85],
        name='side',
    )
    print(f"  Created {len(world.cameras)} observation cameras")

    # ------------------------------------------------------------------
    print("\n[2/4] Capturing camera images...")
    # ------------------------------------------------------------------
    state = State(world, objects=world.objects, observation_model=None, grasp_types=[])
    camera_kwargs = dict(include_rgb=True, include_depth=True, include_segment=True)
    camera_images = []
    for i, camera in enumerate(world.cameras):
        cam_img = state.camera_observation(camera=camera, **camera_kwargs)
        camera_images.append(cam_img)
        save_camera_image(cam_img, f'cam{i}')
    print(f"  Saved {len(camera_images)} camera views")

    # ------------------------------------------------------------------
    print("\n[3/4] Running DovSG Mock perception...")
    # ------------------------------------------------------------------
    perception = MockDovSGPerception(world)
    instance_objects, scene_graph, _ = perception.perceive(camera_images)

    print(f"  Detected {len(instance_objects)} objects:")
    for obj in instance_objects:
        print(f"    - {obj['class_name']} (body={obj['body']})")

    print(f"\n  Scene Graph Relations:")
    for child_id, parent_id, relation in scene_graph.get_object_relations():
        print(f"    {child_id} --[{relation}]--> {parent_id}")

    # Visualize detections on camera 0
    rgb0 = camera_images[0].rgbPixels[:, :, :3]
    visualize_detections(rgb0, instance_objects, 'dovsg_mock')

    # ------------------------------------------------------------------
    print("\n[4/4] Building observations for comparison...")
    # ------------------------------------------------------------------
    obs_full = state.sample_observation(include_poses=True, include_facts=False)

    state_dovsg = State(world, objects=world.objects, observation_model='dovsg',
                        grasp_types=[], unobserved_objs={})
    obs_dovsg = state_dovsg.sample_observation(include_poses=True, include_facts=False)

    # Create comprehensive comparison figure
    visualize_comparison(world, obs_full, obs_dovsg, camera_images, instance_objects)

    # ------------------------------------------------------------------
    print("\n" + "=" * 60)
    print(" RESULTS")
    print("=" * 60)
    full_count = len(obs_full.obj_poses) if obs_full.obj_poses else 0
    dovsg_count = len(obs_dovsg.obj_poses) if obs_dovsg.obj_poses else 0
    unobs_count = len(obs_dovsg.unobserved_objs) if obs_dovsg.unobserved_objs else 0
    print(f"  Full ground truth:  {full_count} objects")
    print(f"  DovSG detected:     {dovsg_count} objects")
    print(f"  DovSG unobserved:   {unobs_count} objects")
    print(f"  Detection rate:     {dovsg_count/max(full_count,1)*100:.1f}%")
    print(f"\n  All images saved to: {OUTPUT_DIR}")
    print("=" * 60)

    disconnect()
    print("\n✅ Done! Open the PNG files in outputs/dovsg_observation_test/ to view results.")


if __name__ == '__main__':
    main()
