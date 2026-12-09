#!/usr/bin/env python3

import sys

import rclpy
from geometry_msgs.msg import Pose
from moveit_msgs.msg import (
    AllowedCollisionEntry,
    CollisionObject,
    PlanningScene,
    PlanningSceneComponents,
)
from moveit_msgs.srv import ApplyPlanningScene, GetPlanningScene
from rclpy.node import Node
from shape_msgs.msg import SolidPrimitive


class SimulationSetup(Node):
    def __init__(self):
        super().__init__('simulation_setup')
        self.declare_parameter('planning_frame', 'base')
        self.declare_parameter('object_name', 'pick_object')
        self.declare_parameter('object_size', 0.04)
        self.declare_parameter('object_position.x', 0.45)
        self.declare_parameter('object_position.y', 0.0)
        self.declare_parameter('object_position.z', 0.02)
        self.declare_parameter('object_orientation.x', 0.0)
        self.declare_parameter('object_orientation.y', 0.0)
        self.declare_parameter('object_orientation.z', 0.0)
        self.declare_parameter('object_orientation.w', 1.0)
        self.declare_parameter(
            'touch_links', ['fr3_hand', 'fr3_leftfinger', 'fr3_rightfinger']
        )

    def setup(self):
        object_name = self.get_parameter('object_name').value
        object_size = self.get_parameter('object_size').value
        if object_size <= 0.0:
            raise ValueError('object_size must be positive')

        position = {
            axis: self.get_parameter(f'object_position.{axis}').value
            for axis in ('x', 'y', 'z')
        }
        orientation = {
            axis: self.get_parameter(f'object_orientation.{axis}').value
            for axis in ('x', 'y', 'z', 'w')
        }

        scene_client = self.create_client(ApplyPlanningScene, '/apply_planning_scene')
        if not scene_client.wait_for_service(timeout_sec=60.0):
            raise RuntimeError('MoveIt apply_planning_scene service is unavailable')

        collision_object = CollisionObject()
        collision_object.header.frame_id = self.get_parameter('planning_frame').value
        collision_object.id = object_name
        primitive = SolidPrimitive()
        primitive.type = SolidPrimitive.BOX
        primitive.dimensions = [object_size, object_size, object_size]
        pose = Pose()
        pose.position.x = position['x']
        pose.position.y = position['y']
        pose.position.z = position['z']
        pose.orientation.x = orientation['x']
        pose.orientation.y = orientation['y']
        pose.orientation.z = orientation['z']
        pose.orientation.w = orientation['w']
        collision_object.primitives = [primitive]
        collision_object.primitive_poses = [pose]
        collision_object.operation = CollisionObject.ADD

        get_scene_client = self.create_client(GetPlanningScene, '/get_planning_scene')
        if not get_scene_client.wait_for_service(timeout_sec=60.0):
            raise RuntimeError('MoveIt get_planning_scene service is unavailable')
        get_scene_request = GetPlanningScene.Request()
        get_scene_request.components.components = (
            PlanningSceneComponents.ALLOWED_COLLISION_MATRIX
        )
        get_scene_future = get_scene_client.call_async(get_scene_request)
        rclpy.spin_until_future_complete(self, get_scene_future, timeout_sec=60.0)
        if not get_scene_future.done():
            raise TimeoutError('Timed out retrieving the MoveIt collision matrix')
        get_scene_response = get_scene_future.result()
        if not get_scene_response:
            raise RuntimeError('MoveIt did not return the planning scene')
        allowed_collisions = get_scene_response.scene.allowed_collision_matrix
        self._allow_gripper_contacts(
            allowed_collisions,
            object_name,
            self.get_parameter('touch_links').value,
        )

        scene = PlanningScene()
        scene.is_diff = True
        scene.world.collision_objects = [collision_object]
        scene.allowed_collision_matrix = allowed_collisions
        request = ApplyPlanningScene.Request()
        request.scene = scene
        future = scene_client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=60.0)
        if not future.done():
            raise TimeoutError('Timed out adding the pick object to the MoveIt planning scene')
        response = future.result()
        if not response or not response.success:
            raise RuntimeError('MoveIt rejected the pick object planning-scene update')
        self.get_logger().info('Added the pick object to the MoveIt planning scene.')

    @staticmethod
    def _allow_gripper_contacts(allowed_collisions, object_name, touch_links):
        names = list(allowed_collisions.entry_names)
        entries = allowed_collisions.entry_values
        if len(entries) != len(names) or any(len(entry.enabled) != len(names) for entry in entries):
            raise RuntimeError('MoveIt returned an inconsistent allowed collision matrix')

        for name in [object_name, *touch_links]:
            if name in names:
                continue
            for entry in entries:
                entry.enabled.append(False)
            new_entry = AllowedCollisionEntry()
            new_entry.enabled = [False] * (len(names) + 1)
            names.append(name)
            allowed_collisions.entry_names.append(name)
            entries.append(new_entry)

        object_index = names.index(object_name)
        for link_name in touch_links:
            link_index = names.index(link_name)
            entries[object_index].enabled[link_index] = True
            entries[link_index].enabled[object_index] = True


def main(args=None):
    rclpy.init(args=args)
    node = SimulationSetup()
    try:
        node.setup()
    except Exception as error:
        node.get_logger().fatal(f'MoveIt scene setup failed: {error}')
        node.destroy_node()
        rclpy.shutdown()
        return 1
    node.destroy_node()
    rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
