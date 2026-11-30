#!/usr/bin/env python3

import time
from threading import Event

import rclpy
from control_msgs.action import FollowJointTrajectory
from franka_msgs.action import Grasp, Move
from geometry_msgs.msg import Pose
from moveit_msgs.msg import AttachedCollisionObject, CollisionObject, PlanningScene
from moveit_msgs.srv import ApplyPlanningScene
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.time import Time
from shape_msgs.msg import SolidPrimitive
from std_msgs.msg import Empty
from tf2_ros import Buffer, TransformException, TransformListener
from trajectory_msgs.msg import JointTrajectoryPoint


def quaternion_multiply(lhs, rhs):
    return (
        lhs[3] * rhs[0] + lhs[0] * rhs[3] + lhs[1] * rhs[2] - lhs[2] * rhs[1],
        lhs[3] * rhs[1] - lhs[0] * rhs[2] + lhs[1] * rhs[3] + lhs[2] * rhs[0],
        lhs[3] * rhs[2] + lhs[0] * rhs[1] - lhs[1] * rhs[0] + lhs[2] * rhs[3],
        lhs[3] * rhs[3] - lhs[0] * rhs[0] - lhs[1] * rhs[1] - lhs[2] * rhs[2],
    )


def quaternion_rotate(rotation, vector):
    vector_quaternion = (vector[0], vector[1], vector[2], 0.0)
    inverse = (-rotation[0], -rotation[1], -rotation[2], rotation[3])
    return quaternion_multiply(quaternion_multiply(rotation, vector_quaternion), inverse)[:3]


class SimulatedFrankaGripper(Node):
    def __init__(self):
        super().__init__('simulated_franka_gripper')
        self.declare_parameter('controller_action', '/fr3_gripper_controller/follow_joint_trajectory')
        self.declare_parameter('joint_name', 'fr3_finger_joint1')
        self.declare_parameter('open_width', 0.08)
        self.declare_parameter('detach_width', 0.07)
        self.declare_parameter('object_name', 'pick_object')
        self.declare_parameter('object_size', 0.04)
        self.declare_parameter('planning_frame', 'fr3_link0')
        self.declare_parameter('object_position.x', 0.45)
        self.declare_parameter('object_position.y', 0.0)
        self.declare_parameter('object_position.z', 0.02)
        self.declare_parameter('object_orientation.x', 0.0)
        self.declare_parameter('object_orientation.y', 0.0)
        self.declare_parameter('object_orientation.z', 0.0)
        self.declare_parameter('object_orientation.w', 1.0)
        self.declare_parameter('gripper_link', 'fr3_hand')
        self.declare_parameter('attach_topic', '/pick_object/attach')
        self.declare_parameter('detach_topic', '/pick_object/detach')
        self._joint_name = self.get_parameter('joint_name').value
        self._open_width = self.get_parameter('open_width').value
        self._detach_width = self.get_parameter('detach_width').value
        self._object_name = self.get_parameter('object_name').value
        self._object_size = self.get_parameter('object_size').value
        self._planning_frame = self.get_parameter('planning_frame').value
        self._gripper_link = self.get_parameter('gripper_link').value
        self._object_position = tuple(
            self.get_parameter(f'object_position.{axis}').value for axis in ('x', 'y', 'z')
        )
        self._object_orientation = tuple(
            self.get_parameter(f'object_orientation.{axis}').value
            for axis in ('x', 'y', 'z', 'w')
        )
        self._object_pose_in_gripper = None
        self._object_attached = False
        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)
        self._callback_group = ReentrantCallbackGroup()
        self._trajectory_client = ActionClient(
            self,
            FollowJointTrajectory,
            self.get_parameter('controller_action').value,
        )
        self._scene_client = self.create_client(
            ApplyPlanningScene, '/apply_planning_scene', callback_group=self._callback_group
        )
        self._attach_publisher = self.create_publisher(
            Empty, self.get_parameter('attach_topic').value, 10
        )
        self._detach_publisher = self.create_publisher(
            Empty, self.get_parameter('detach_topic').value, 10
        )
        self._move_server = ActionServer(
            self,
            Move,
            '/franka_gripper/move',
            execute_callback=self._execute_move,
            goal_callback=self._accept_move,
            cancel_callback=self._accept_cancel,
            callback_group=self._callback_group,
        )
        self._grasp_server = ActionServer(
            self,
            Grasp,
            '/franka_gripper/grasp',
            execute_callback=self._execute_grasp,
            goal_callback=self._accept_grasp,
            cancel_callback=self._accept_cancel,
            callback_group=self._callback_group,
        )

    def _accept_move(self, goal):
        if not 0.0 <= goal.width <= self._open_width or goal.speed <= 0.0:
            self.get_logger().error('Rejected invalid gripper move width or speed.')
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def _accept_grasp(self, goal):
        if not 0.0 < goal.width < self._open_width or goal.speed <= 0.0 or goal.force <= 0.0:
            self.get_logger().error('Rejected invalid simulated grasp width, speed, or force.')
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    @staticmethod
    def _accept_cancel(_goal_handle):
        return CancelResponse.ACCEPT

    def _execute_move(self, goal_handle):
        goal = goal_handle.request
        success, error = self._command_width(goal.width, goal.speed, goal_handle)
        result = Move.Result()
        result.success = success
        result.error = error
        if not success:
            goal_handle.abort()
            return result
        if goal.width >= self._detach_width and self._object_attached:
            if not self._detach_object():
                result.success = False
                result.error = 'Could not detach the simulated object from the planning scene.'
                goal_handle.abort()
                return result
        goal_handle.succeed()
        return result

    def _execute_grasp(self, goal_handle):
        goal = goal_handle.request
        success, error = self._command_width(goal.width, goal.speed, goal_handle)
        result = Grasp.Result()
        result.success = success
        result.error = error
        result.current_width = goal.width if success else 0.0
        if not success:
            goal_handle.abort()
            return result

        if not self._attach_object():
            result.success = False
            result.error = 'Could not attach the simulated object to the planning scene.'
            goal_handle.abort()
            return result
        goal_handle.succeed()
        return result

    def _attach_object(self):
        if not self._wait_for_scene_service():
            return False
        transform = self._lookup_gripper_transform()
        if transform is None:
            return False

        hand_position = transform.transform.translation
        hand_rotation = transform.transform.rotation
        rotation = (hand_rotation.x, hand_rotation.y, hand_rotation.z, hand_rotation.w)
        inverse_rotation = (-rotation[0], -rotation[1], -rotation[2], rotation[3])
        relative_position = quaternion_rotate(
            inverse_rotation,
            (
                self._object_position[0] - hand_position.x,
                self._object_position[1] - hand_position.y,
                self._object_position[2] - hand_position.z,
            ),
        )
        relative_orientation = quaternion_multiply(inverse_rotation, self._object_orientation)
        self._object_pose_in_gripper = Pose()
        self._object_pose_in_gripper.position.x = relative_position[0]
        self._object_pose_in_gripper.position.y = relative_position[1]
        self._object_pose_in_gripper.position.z = relative_position[2]
        self._object_pose_in_gripper.orientation.x = relative_orientation[0]
        self._object_pose_in_gripper.orientation.y = relative_orientation[1]
        self._object_pose_in_gripper.orientation.z = relative_orientation[2]
        self._object_pose_in_gripper.orientation.w = relative_orientation[3]

        attached = AttachedCollisionObject()
        attached.link_name = self._gripper_link
        attached.object = self._make_collision_object(self._gripper_link, self._object_pose_in_gripper)
        attached.object.operation = CollisionObject.ADD
        attached.touch_links = [
            self._gripper_link,
            'fr3_leftfinger',
            'fr3_rightfinger',
        ]
        scene = PlanningScene()
        scene.is_diff = True
        scene.robot_state.is_diff = True
        scene.robot_state.attached_collision_objects = [attached]
        scene.world.collision_objects = [self._make_remove_object()]
        if not self._apply_scene(scene):
            return False

        self._attach_publisher.publish(Empty())
        self._object_attached = True
        self.get_logger().info('Attached the simulated object to the Franka hand.')
        return True

    def _detach_object(self):
        if not self._wait_for_scene_service():
            return False
        transform = self._lookup_gripper_transform()
        if transform is None or self._object_pose_in_gripper is None:
            return False

        hand_position = transform.transform.translation
        hand_rotation = transform.transform.rotation
        rotation = (hand_rotation.x, hand_rotation.y, hand_rotation.z, hand_rotation.w)
        local_position = self._object_pose_in_gripper.position
        world_offset = quaternion_rotate(
            rotation, (local_position.x, local_position.y, local_position.z)
        )
        world_orientation = quaternion_multiply(
            rotation,
            (
                self._object_pose_in_gripper.orientation.x,
                self._object_pose_in_gripper.orientation.y,
                self._object_pose_in_gripper.orientation.z,
                self._object_pose_in_gripper.orientation.w,
            ),
        )
        world_pose = Pose()
        world_pose.position.x = hand_position.x + world_offset[0]
        world_pose.position.y = hand_position.y + world_offset[1]
        world_pose.position.z = hand_position.z + world_offset[2]
        world_pose.orientation.x = world_orientation[0]
        world_pose.orientation.y = world_orientation[1]
        world_pose.orientation.z = world_orientation[2]
        world_pose.orientation.w = world_orientation[3]

        attached = AttachedCollisionObject()
        attached.link_name = self._gripper_link
        attached.object.id = self._object_name
        attached.object.operation = CollisionObject.REMOVE
        collision_object = self._make_collision_object(self._planning_frame, world_pose)
        collision_object.operation = CollisionObject.ADD
        scene = PlanningScene()
        scene.is_diff = True
        scene.robot_state.is_diff = True
        scene.robot_state.attached_collision_objects = [attached]
        scene.world.collision_objects = [collision_object]
        if not self._apply_scene(scene):
            return False

        self._detach_publisher.publish(Empty())
        self._object_attached = False
        self.get_logger().info('Detached the simulated object at the place pose.')
        return True

    def _make_collision_object(self, frame_id, pose):
        collision_object = CollisionObject()
        collision_object.header.frame_id = frame_id
        collision_object.id = self._object_name
        primitive = SolidPrimitive()
        primitive.type = SolidPrimitive.BOX
        primitive.dimensions = [self._object_size, self._object_size, self._object_size]
        collision_object.primitives = [primitive]
        collision_object.primitive_poses = [pose]
        return collision_object

    def _make_remove_object(self):
        collision_object = CollisionObject()
        collision_object.id = self._object_name
        collision_object.operation = CollisionObject.REMOVE
        return collision_object

    def _wait_for_scene_service(self):
        for _ in range(100):
            if self._scene_client.service_is_ready():
                return True
            time.sleep(0.1)
        self.get_logger().error('MoveIt apply_planning_scene service is unavailable.')
        return False

    def _apply_scene(self, scene):
        request = ApplyPlanningScene.Request()
        request.scene = scene
        try:
            response = self._wait_for_future(self._scene_client.call_async(request), timeout=5.0)
        except TimeoutError:
            self.get_logger().error('Timed out updating the MoveIt planning scene.')
            return False
        if not response.success:
            self.get_logger().error('MoveIt rejected the object attachment update.')
            return False
        return True

    def _lookup_gripper_transform(self):
        for _ in range(30):
            try:
                return self._tf_buffer.lookup_transform(
                    self._planning_frame, self._gripper_link, Time()
                )
            except TransformException:
                time.sleep(0.1)
        self.get_logger().error(
            f'TF transform {self._planning_frame} -> {self._gripper_link} is unavailable.'
        )
        return None

    def _command_width(self, width, speed, goal_handle):
        if not self._trajectory_client.wait_for_server(timeout_sec=10.0):
            return False, 'Gazebo gripper trajectory controller is unavailable.'

        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = [self._joint_name]
        point = JointTrajectoryPoint()
        point.positions = [width / 2.0]
        duration = max(width / speed, 0.5)
        point.time_from_start.sec = int(duration)
        point.time_from_start.nanosec = int((duration % 1.0) * 1_000_000_000)
        goal.trajectory.points = [point]

        try:
            goal_future = self._trajectory_client.send_goal_async(goal)
            trajectory_handle = self._wait_for_future(goal_future, timeout=10.0)
            if not trajectory_handle.accepted:
                return False, 'Gazebo rejected the gripper trajectory.'
            if goal_handle.is_cancel_requested:
                trajectory_handle.cancel_goal_async()
                return False, 'Gripper command canceled.'
            result = self._wait_for_future(
                trajectory_handle.get_result_async(), timeout=30.0
            )
        except TimeoutError:
            return False, 'Timed out moving the simulated gripper.'

        if result.status != 4 or result.result.error_code != FollowJointTrajectory.Result.SUCCESSFUL:
            return False, result.result.error_string or 'Simulated gripper trajectory failed.'
        return True, ''

    @staticmethod
    def _wait_for_future(future, timeout):
        completed = Event()
        future.add_done_callback(lambda _future: completed.set())
        if not completed.wait(timeout):
            raise TimeoutError
        return future.result()


def main(args=None):
    rclpy.init(args=args)
    node = SimulatedFrankaGripper()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
