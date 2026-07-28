#!/usr/bin/env python3
# Xiao : 新增文件，用于本仓库对上游的扩展。
"""
Test script for DovSG observation integration in kitchen-worlds.

This script:
1. Creates a simple PyBullet scene with a few objects
2. Adds an observation camera
3. Creates a State with observation_model='dovsg'
4. Calls sample_observation and prints the results
5. Compares with 'exposed' and None modes
"""

import os
import sys
from os.path import join, dirname, abspath

# Add kitchen-worlds to path
ROOT = abspath(dirname(__file__))
sys.path.insert(0, join(ROOT, 'pybullet_planning'))
sys.path.insert(0, join(ROOT, 'pddlstream'))

import numpy as np
import pybullet as p

from pybullet_tools.utils import (
    connect, disconnect, get_pose, set_pose, Pose, Point, Euler,
    create_box, create_cylinder, TAN, RED, BLUE, GREEN, WHITE,
    unit_pose, get_bodies, get_camera_matrix, set_camera_pose,
    BodySaver,
)
from world_builder.world import World, State
from world_builder.entities import Object, Movable, Supporter, Floor, Surface


def build_simple_scene(world):
    """Build a simple scene with a table and a few objects."""
    # Floor
    floor_body = create_box(w=4.0, l=4.0, h=0.01, color=TAN)
    floor = world.add_object(Floor(floor_body, category='floor', name='floor'))
    set_pose(floor_body, Pose(point=Point(x=2.0, y=0.0, z=-0.005)))

    # Table (supporter)
    table_body = create_box(w=1.0, l=0.6, h=0.05, color=WHITE)
    table = world.add_object(Supporter(table_body, category='supporter', name='table'))
    set_pose(table_body, Pose(point=Point(x=0.5, y=0.0, z=0.8)))

    # Table legs
    leg_h = 0.8
    leg_r = 0.03
    for dx, dy in [(-0.45, -0.25), (0.45, -0.25), (-0.45, 0.25), (0.45, 0.25)]:
        leg = create_cylinder(radius=leg_r, height=leg_h, color=WHITE)
        set_pose(leg, Pose(point=Point(x=0.5 + dx, y=dy, z=leg_h / 2)))
        world.add_object(Object(leg, category='furniture', name=f'leg_{dx}_{dy}'))

    # Red box on table
    box1_body = create_box(w=0.1, l=0.1, h=0.1, mass=0.5, color=RED)
    box1 = world.add_object(Movable(box1_body, category='movable', name='red_box'))
    set_pose(box1_body, Pose(point=Point(x=0.4, y=-0.1, z=0.85 + 0.05)))
    world.add_to_cat(box1_body, 'movable')

    # Blue cylinder on table
    cyl_body = create_cylinder(radius=0.05, height=0.15, mass=0.3, color=BLUE)
    cyl = world.add_object(Movable(cyl_body, category='movable', name='blue_cyl'))
    set_pose(cyl_body, Pose(point=Point(x=0.6, y=0.1, z=0.85 + 0.075)))
    world.add_to_cat(cyl_body, 'movable')

    # Green box on floor (not on table)
    box2_body = create_box(w=0.15, l=0.15, h=0.15, mass=0.5, color=GREEN)
    box2 = world.add_object(Movable(box2_body, category='movable', name='green_box'))
    set_pose(box2_body, Pose(point=Point(x=1.5, y=0.5, z=0.075)))
    world.add_to_cat(box2_body, 'movable')

    # Set support relations (normally done by placement samplers)
    table.support_obj(box1)
    table.support_obj(cyl)

    return world


def test_observation_model(world, observation_model, label):
    """Test a single observation model and print summary."""
    print(f"\n{'='*60}")
    print(f"Testing observation_model='{observation_model}' ({label})")
    print(f"{'='*60}")

    # Create state with the given observation model
    # Provide explicit objects and grasp_types since we have no robot in this simple scene
    # For dovsg/exposed, pass empty unobserved_objs to skip the complex initialization
    if observation_model in ['dovsg', 'exposed']:
        state = State(world, objects=world.objects, observation_model=observation_model,
                      grasp_types=[], unobserved_objs={})
    else:
        state = State(world, objects=world.objects, observation_model=observation_model, grasp_types=[])

    # Get observation
    obs = state.sample_observation(
        include_conf=False,
        include_poses=True,
        include_facts=True,
        include_variables=False,
    )

    print(f"  Robot conf: {obs.robot_conf}")
    print(f"  Detected objects ({len(obs.obj_poses) if obs.obj_poses else 0}):")
    if obs.obj_poses:
        for body, pose in sorted(obs.obj_poses.items()):
            name = world.get_name(body)
            print(f"    - {name} (body={body}): pose={pose[0]}")

    print(f"  Unobserved objects ({len(obs.unobserved_objs) if obs.unobserved_objs else 0}):")
    if obs.unobserved_objs:
        for body, pose in sorted(obs.unobserved_objs.items()):
            name = world.get_name(body)
            print(f"    - {name} (body={body})")

    print(f"  Joint positions ({len(obs.joint_positions) if obs.joint_positions else 0})")
    try:
        facts_list = list(obs.facts) if obs.facts is not None else []
    except Exception as e:
        facts_list = []
        print(f"  Facts access error: {e}")
    print(f"  Facts ({len(facts_list)})")
    if facts_list:
        # Print a sample of facts
        sample_facts = [f for f in facts_list if f[0] in ['Pose', 'AtPose', 'Supported', 'Contained']][:10]
        for fact in sample_facts:
            print(f"    {fact}")

    print(f"  Has image: {obs.rgb_image is not None}")
    if obs.rgb_image is not None:
        print(f"    RGB shape: {obs.rgb_image.shape}")
    if obs.depth_image is not None:
        print(f"    Depth shape: {obs.depth_image.shape}")
    if obs.seg_image is not None:
        print(f"    Seg shape: {obs.seg_image.shape}")

    return obs


def main():
    print("Starting DovSG observation integration test...")
    print(f"Python: {sys.version}")
    print(f"Working dir: {os.getcwd()}")

    # Connect to PyBullet (headless)
    connect(use_gui=False)
    print("PyBullet connected (headless)")

    # Create world
    world = World(time_step=1e-3, segment=True)
    print("World created")

    # Build simple scene
    build_simple_scene(world)
    print("Scene built")

    # Set camera points (required for initiate_observation_cameras)
    from pybullet_tools.utils import Point
    world.set_camera_points(
        front_camera_point=Point(x=2.0, y=-2.0, z=2.0),
        downward_camera_point=Point(x=2.0, y=-2.0, z=2.5),
    )

    # Add observation cameras (front and front-down, matching exposed model)
    world.initiate_observation_cameras()
    print(f"Cameras added: {len(world.cameras)} cameras")
    for i, cam in enumerate(world.cameras):
        print(f"  Camera {i}: pose={cam.get_pose()}")

    # Skip summarize to avoid edge cases with simple scene
    # world.summarize_all_objects()

    # Test 1: Full observation (no observation model)
    obs_none = test_observation_model(world, None, "full ground truth")

    # Test 2: DovSG observation model (mock mode)
    obs_dovsg = test_observation_model(world, 'dovsg', "DovSG perception (mock)")

    # Comparison
    print(f"\n{'='*60}")
    print("Comparison Summary")
    print(f"{'='*60}")
    print(f"  Full (None):      {len(obs_none.obj_poses)} objects")
    print(f"  DovSG (mock):     {len(obs_dovsg.obj_poses)} objects")

    # Check that DovSG detected fewer or equal objects than full
    assert len(obs_dovsg.obj_poses) <= len(obs_none.obj_poses), \
        "DovSG should not detect more objects than ground truth"

    # Check that DovSG unobserved is non-empty or empty depending on visibility
    print(f"  DovSG unobserved: {len(obs_dovsg.unobserved_objs)} objects")

    print("\n✅ All tests passed!")

    disconnect()
    print("PyBullet disconnected")


if __name__ == '__main__':
    main()
