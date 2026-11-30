#!/usr/bin/env python3

import sys
import math
import subprocess

import rclpy
from geometry_msgs.msg import Pose
from moveit_msgs.msg import CollisionObject, PlanningScene
from moveit_msgs.srv import ApplyPlanningScene
from rclpy.node import Node
from shape_msgs.msg import SolidPrimitive


class SimulationSetup(Node):
    def __init__(self):
        super().__init__('simulation_setup')
        self.declare_parameter('world_name', 'empty')
        self.declare_parameter('planning_frame', 'fr3_link0')
        self.declare_parameter('object_name', 'pick_object')
        self.declare_parameter('object_size', 0.04)
        self.declare_parameter('object_mass', 0.05)
        self.declare_parameter('object_position.x', 0.45)
        self.declare_parameter('object_position.y', 0.0)
        self.declare_parameter('object_position.z', 0.02)
        self.declare_parameter('object_orientation.x', 0.0)
        self.declare_parameter('object_orientation.y', 0.0)
        self.declare_parameter('object_orientation.z', 0.0)
        self.declare_parameter('object_orientation.w', 1.0)

    def setup(self):
        object_name = self.get_parameter('object_name').value
        object_size = self.get_parameter('object_size').value
        object_mass = self.get_parameter('object_mass').value
        position = {
            axis: self.get_parameter(f'object_position.{axis}').value
            for axis in ('x', 'y', 'z')
        }
        orientation = {
            axis: self.get_parameter(f'object_orientation.{axis}').value
            for axis in ('x', 'y', 'z', 'w')
        }
        if object_size <= 0.0 or object_mass <= 0.0:
            raise ValueError('object_size and object_mass must be positive')

        world_name = self.get_parameter('world_name').value
        inertia = object_mass * object_size * object_size / 6.0
        x, y, z, w = (
            orientation['x'],
            orientation['y'],
            orientation['z'],
            orientation['w'],
        )
        roll = math.atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y))
        pitch_sine = max(-1.0, min(1.0, 2.0 * (w * y - z * x)))
        pitch = math.asin(pitch_sine)
        yaw = math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
        sdf = f"""<?xml version="1.0"?>
<sdf version="1.9">
  <model name="{object_name}">
    <link name="link">
      <inertial>
        <mass>{object_mass}</mass>
        <inertia>
          <ixx>{inertia}</ixx><iyy>{inertia}</iyy><izz>{inertia}</izz>
          <ixy>0</ixy><ixz>0</ixz><iyz>0</iyz>
        </inertia>
      </inertial>
      <collision name="collision">
        <geometry><box><size>{object_size} {object_size} {object_size}</size></box></geometry>
        <surface><friction><ode><mu>1.0</mu><mu2>1.0</mu2></ode></friction></surface>
      </collision>
      <visual name="visual">
        <geometry><box><size>{object_size} {object_size} {object_size}</size></box></geometry>
        <material><ambient>0.9 0.25 0.05 1</ambient><diffuse>0.9 0.25 0.05 1</diffuse></material>
      </visual>
    </link>
  </model>
</sdf>"""

        spawn_command = [
            'ros2',
            'run',
            'ros_gz_sim',
            'create',
            '-world',
            world_name,
            '-string',
            sdf,
            '-name',
            object_name,
            '-x',
            str(position['x']),
            '-y',
            str(position['y']),
            '-z',
            str(position['z']),
            '-R',
            str(roll),
            '-P',
            str(pitch),
            '-Y',
            str(yaw),
        ]
        spawn_result = subprocess.run(
            spawn_command, check=False, capture_output=True, text=True, timeout=60.0
        )
        if spawn_result.returncode != 0:
            raise RuntimeError(
                'Gazebo failed to spawn the pick object: '
                f'{spawn_result.stdout.strip()} {spawn_result.stderr.strip()}'
            )
        self.get_logger().info(f'Spawned Gazebo object {object_name!r}.')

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

        scene = PlanningScene()
        scene.is_diff = True
        scene.world.collision_objects = [collision_object]
        scene_request = ApplyPlanningScene.Request()
        scene_request.scene = scene
        scene_future = scene_client.call_async(scene_request)
        rclpy.spin_until_future_complete(self, scene_future, timeout_sec=60.0)
        if not scene_future.done():
            raise TimeoutError('Timed out adding the pick object to the MoveIt planning scene')
        scene_response = scene_future.result()
        if not scene_response or not scene_response.success:
            raise RuntimeError('MoveIt rejected the pick object planning-scene update')
        self.get_logger().info('Added the pick object to the MoveIt planning scene.')


def main(args=None):
    rclpy.init(args=args)
    node = SimulationSetup()
    try:
        node.setup()
    except Exception as error:
        node.get_logger().fatal(f'Simulation setup failed: {error}')
        node.destroy_node()
        rclpy.shutdown()
        return 1
    node.destroy_node()
    rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
