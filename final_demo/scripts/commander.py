#!/usr/bin/env python3
from math import dist, isfinite, radians
from copy import deepcopy

import numpy as np

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.task import Future
from geometry_msgs.msg import Quaternion
from control_msgs.action import GripperCommand
from rclpy.action import ActionClient

from scipy.spatial.transform import Rotation, Slerp


# Helper functions for rotation conversions
def to_rotation(q: Quaternion) -> Rotation:
    return Rotation.from_quat([q.x, q.y, q.z, q.w])

def to_quaternion(rotation: Rotation) -> Quaternion:
    x, y, z, w = rotation.as_quat()
    return Quaternion(x=float(x), y=float(y), z=float(z), w=float(w))


class RobotCommander(Node):
    def __init__(self):
        super().__init__("robot_commander")

        self.current_pose: PoseStamped | None = None
        self.goal_pose: PoseStamped | None = None
        self.goal_pub = self.create_publisher(PoseStamped, "/goal_pose", 1)

        # Dictionary of named poses. These can be passed to move_to_named_pose()
        # e.g. self.move_to_named_pose("home", speed=0.5)
        self.task_poses = {   # x, y, z, r, p, y
            'home' : [0.55, -0.2, 1.4, np.pi, 0.0, 0.0],
            'above_target_table' : [0, 0.55, 1.4, np.pi, 0.0, np.pi/2],
            'first_place_pose' : [0.0, 0.65, 1.04, np.pi, 0.0, np.pi/2],
        }

        # Subscriber for end-effector pose feedback
        self.feedback_sub = self.create_subscription(
            PoseStamped,
            "/current_pose",
            self.on_current_pose,
            qos_profile_sensor_data,
        )

        # Subscriber for pose estimated from aruco (base frame)
        self.marker_pose_future = None
        self.marker_sub = self.create_subscription(
            PoseStamped,
            "/marker_pose_base",
            self.marker_pose_callback,
            10,
        )

        # 100 Hz timer for publishing goal poses
        self.timer = self.create_timer(0.01, self.publish_goal)

        # Gripper client for publishing gripper commands
        self.gripper_client = ActionClient(
            self,
            GripperCommand,
            "/gripper_action_controller/gripper_cmd",
        )

        # Gripper open and close positions (in meters)
        self.gripper_open_value = 0.028
        self.gripper_close_value = 0.0225

        # Flags and parameters
        self.move_done = None
        self.position_tolerance = 0.01  # metres
        self.angular_tolerance = radians(5.0)
        self.arrival_timeout = 5.0 # seconds allowed after the final command

        # Counter for storing how many cubes have been stacked/placed
        self.placed_count = 0

        # Flag for search mode and variable for storing the estimated marker pose
        self.searching = False
        self.marker_pose = None


    # Callback function for current pose feedback
    def on_current_pose(self, msg: PoseStamped):

        # Check if the feedback is in the expected frame (base)
        if msg.header.frame_id != "base":
            self.get_logger().warning(
                f"Expected feedback in 'base', got '{msg.header.frame_id}'",
                throttle_duration_sec=5.0,
            )
            return

        self.current_pose = msg

        # When first current pose arrives, store the pose and start demo sequence
        if self.goal_pose is None:
            self.goal_pose = deepcopy(msg)
            self.executor.create_task(self.run_continuously)

        # Check if the target has been reached within tolerances after the final pose is published
        if (self.move_done is not None and not self.move_done.done() and self.final_published):

            p = msg.pose.position
            position_error = dist((p.x, p.y, p.z), self.target_xyz)

            measured_rotation = to_rotation(msg.pose.orientation)
            angle_error = (measured_rotation.inv() * self.target_rotation).magnitude()

            # If both position and orientation errors are within the specified tolerances, mark the movement as done
            if (position_error <= self.position_tolerance and angle_error <= self.angular_tolerance):
                self.move_done.set_result(None)


    # Publish goal poses at 100 Hz
    # This function is called by the timer created in the constructor
    # Interpolates the position and orientation of the end-effector based on the elapsed time and the total duration of the movement
    def publish_goal(self):

        if self.goal_pose is None:
            return

        now = self.get_clock().now()
        moving = self.move_done is not None and not self.move_done.done()

        if moving:
            # Compute the elapsed time and convert from Time object to seconds (float)
            elapsed = (now - self.move_started).nanoseconds * 1e-9

            # When elapsed time exceeds the computed duration, publish the final position 
            if elapsed >= self.move_duration:
                xyz = self.target_xyz
                rotation = self.target_rotation
                self.position_delta = (0.0, 0.0, 0.0)  # Reset position delta to zero when movement is complete

            # When elapsed time is less than the computed duration, interpolate the position and orientation
            else:
                # Get the fraction of the movement completed based on elapsed time and total duration (0.0 to 1.0)
                fraction = max(0.0, elapsed) / self.move_duration

                # Compute the interpolated position based on the fraction of movement completed
                x = self.start_xyz[0] + fraction * (self.position_delta[0])
                y = self.start_xyz[1] + fraction * (self.position_delta[1])
                z = self.start_xyz[2] + fraction * (self.position_delta[2])
                xyz = (x, y, z)

                # Apply the interpolated rotation to the goal pose (using spherical linear interpolation object)
                rotation = self.slerp(fraction)

            # Update the goal pose with the computed position and orientation
            self.goal_pose.pose.position.x = xyz[0]
            self.goal_pose.pose.position.y = xyz[1]
            self.goal_pose.pose.position.z = xyz[2]

            # Update the goal pose with the computed orientation (converted to quaternion)
            self.goal_pose.pose.orientation = to_quaternion(rotation)

        self.goal_pose.header.stamp = now.to_msg()
        self.goal_pub.publish(self.goal_pose)

        # Set the final_published flag to True when the final pose is published
        # The current_pose callback will check if the target has been reached within tolerances after this
        if moving and elapsed >= self.move_duration:
            self.final_published = True
            if elapsed >= self.move_duration + self.arrival_timeout:
                self.move_done.set_exception(
                    TimeoutError("Measured position did not reach the target")
                )


    # Try to detect marker without EE movement
    async def wait_for_marker_pose(self) -> PoseStamped:

        if self.marker_pose_future is not None:
            raise RuntimeError("Already waiting for a marker pose")

        future = Future(executor=self.executor)
        self.marker_pose_future = future
        try:
            return await future
        finally:
            self.marker_pose_future = None


    # Callback for receiving marker poses from /marker_pose_base topic
    def marker_pose_callback(self, msg: PoseStamped):

        if msg.header.frame_id != "base":
            return

        if self.searching and self.marker_pose is None:
            self.marker_pose = msg
            self.goal_pose = deepcopy(self.current_pose)

            if self.move_done is not None and not self.move_done.done():
                self.move_done.set_result(None)

        future = self.marker_pose_future

        if future is not None and not future.done():
            future.set_result(msg)


    # Function for detecting marker by slighly moving the EE in a search pattern
    async def search_for_marker(self, table: str = 'pick') -> PoseStamped | None:
        
        if self.current_pose is None:
            raise RuntimeError("Waiting for the first measured pose")
        if self.searching or self.move_done is not None:
            raise RuntimeError("A move is already active")

        start = deepcopy(self.current_pose)
        end = deepcopy(start)

        self.get_logger().info(
            f"Searching ArUco from {table} table..."
        )

        # Movement in z-direction when searching marker from target table
        if table == 'target':
            end.pose.position.z += 0.15
        # Movement in y-direction when searching marker from pick table
        else:
            end.pose.position.y += 0.4

        self.marker_pose = None
        self.searching = True

        # Search marker and return marker pose when found
        try:
            while True:
                for endpoint in (end, start):
                    await self.move_to(endpoint, speed=0.05)
                    if self.marker_pose is not None:
                        return self.marker_pose
        finally:
            self.searching = False


    # Move to a target pose
    # Sets the goal_pose, movement start time, and computes the duration of the movement
    # The publish_goal function will handle the interpolation and the actual publishing of the goal pose
    async def move_to(self, target: PoseStamped, speed: float, angular_speed: float = radians(30.0)):

        if self.current_pose is None:
            raise RuntimeError("Waiting for the first measured pose")
        
        if self.move_done is not None:
            raise RuntimeError("A move is already active")
        
        if target.header.frame_id != "base":
            raise ValueError("Target pose must be in 'base'")
        
        if not isfinite(speed) or speed <= 0:
            raise ValueError("Speed must be positive and finite")

        if not isfinite(angular_speed) or angular_speed <= 0:
            raise ValueError("Angular speed must be positive and finite")

        start = self.current_pose.pose.position
        end = target.pose.position

        self.start_xyz = (start.x, start.y, start.z)
        self.target_xyz = (end.x, end.y, end.z)
        self.position_delta  = (self.target_xyz[0] - self.start_xyz[0],
                                self.target_xyz[1] - self.start_xyz[1],
                                self.target_xyz[2] - self.start_xyz[2])

        distance = dist(self.start_xyz, self.target_xyz)

        start_rotation = to_rotation(self.current_pose.pose.orientation)
        self.target_rotation = to_rotation(target.pose.orientation)

        # Compute the angle between the start and target rotations
        angle = (start_rotation.inv() * self.target_rotation).magnitude()

        # Create a Slerp object for interpolating between the start and target rotations
        self.slerp = Slerp(
            [0.0, 1.0],
            Rotation.concatenate([start_rotation, self.target_rotation]),
        )

        # Initialize the goal pose to the current pose to start the movement
        self.goal_pose = deepcopy(self.current_pose)

        # Compute the duration of the movement based on the distance and speed, and the angle and angular speed
        # Select the maximum of the two durations to ensure both position and orientation are reached
        self.move_duration = max(distance / speed, angle / angular_speed)

        self.move_started = self.get_clock().now()
        self.final_published = False

        self.move_done = Future(executor=self.executor)

        try:
            await self.move_done
        finally:
            self.move_done = None


    # Move to a named pose from the task_poses dictionary
    async def move_to_named_pose(self, name: str, speed: float):

        x, y, z, roll, pitch, yaw = self.task_poses[name]

        # Construct a PoseStamped message for the target pose
        target = PoseStamped()
        target.header.frame_id = "base"
        target.header.stamp = self.get_clock().now().to_msg()
        target.pose.position.x = float(x)
        target.pose.position.y = float(y)
        target.pose.position.z = float(z)

        rotation = Rotation.from_euler("xyz", [roll, pitch, yaw], degrees=False)
        target.pose.orientation = to_quaternion(rotation)

        await self.move_to(target, speed=speed)


    # Command the gripper using the action client
    async def command_gripper(self, position: float) -> GripperCommand.Result:

        goal = GripperCommand.Goal()
        goal.command.position = position

        handle = await self.gripper_client.send_goal_async(goal)
        response = await handle.get_result_async()

        return response.result


    async def open_gripper(self):
        self.get_logger().info("Open gripper")
        await self.command_gripper(self.gripper_open_value)


    async def close_gripper(self):
        self.get_logger().info("Close gripper")
        await self.command_gripper(self.gripper_close_value)


    async def delay(self, seconds):
    
        if seconds <= 0:
            return

        done = Future()

        def finish_delay():
            timer.cancel()
            done.set_result(None)

        timer = self.create_timer(seconds, finish_delay)
        try:
            await done
        finally:
            self.destroy_timer(timer)


    # Log the detected marker pose in a human-readable format
    def log_marker_pose(self, marker_pose: PoseStamped):

        orientation_euler = to_rotation(marker_pose.pose.orientation).as_euler("xyz", degrees=True)
        yaw = orientation_euler[2]

        self.get_logger().info(
            f'Marker found: x={marker_pose.pose.position.x:.3f}'
            f' y={marker_pose.pose.position.y:.3f}'
            f' z={marker_pose.pose.position.z:.3f}'
            f' yaw={yaw:.2f} deg'
        )


    # Main sequence function, orchestrates the robot's actions
    async def run_sequence(self):

        try:
            await self.open_gripper()
            await self.delay(1.0)

            # Detect marker
            marker_pose = await self.search_for_marker()
            self.log_marker_pose(marker_pose=marker_pose)
            
            above_marker_pose = deepcopy(marker_pose)

            # Move above the marker by 15 cm 
            above_marker_pose.pose.position.z += 0.15

            await self.move_to(above_marker_pose, speed=0.3)
            await self.delay(1.0)

            # Detect marker again to get more accurate pose
            marker_pose = await self.wait_for_marker_pose()
            self.log_marker_pose(marker_pose=marker_pose)

            grasp_pose = deepcopy(marker_pose)
            # Move to grasp pose by lowering the end-effector to 1.035 m in z-direction
            grasp_pose.pose.position.z = 1.035

            # Move to grasp pose, close gripper, and move back up
            await self.move_to(grasp_pose, speed=0.05)
            await self.delay(1.0)
            await self.close_gripper()
            await self.delay(1.0)
            await self.move_to(above_marker_pose, speed=0.1)
            await self.delay(0.5)

            self.get_logger().info("Moving to target table...")
            await self.move_to_named_pose("above_target_table", speed=0.3)
            await self.delay(1.0)

            # First place sequence
            if self.placed_count == 0:
                self.get_logger().info(
                    "No boxes on target table: place at 'first_place_pose'"
                )
                await self.move_to_named_pose("first_place_pose", speed=0.1)
                await self.delay(1.0)
                await self.open_gripper()
                await self.delay(1.0)
                await self.move_to_named_pose("above_target_table", speed=0.1)

            # Sequence for stacking cubes
            else:
                # Search marker on target table and log its pose
                marker_pose = await self.search_for_marker(table='target')
                self.log_marker_pose(marker_pose=marker_pose)

                # Move near detected marker (14 cm above) and detect again
                near_place_pose = deepcopy(marker_pose)
                near_place_pose.pose.position.z += 0.14
                near_place_pose.pose.position.y -= 0.1

                await self.move_to(near_place_pose, speed=0.05)
                await self.delay(0.5)

                marker_pose = await self.wait_for_marker_pose()
                self.log_marker_pose(marker_pose=marker_pose)

                # Above place pose 5 cm above the detected marker
                above_place_pose = deepcopy(marker_pose)
                above_place_pose.pose.position.z += 0.05
                # Actual place pose 0.04 above the detected marker
                place_pose = deepcopy(above_place_pose)
                place_pose.pose.position.z -= 0.01

                # Move to above place pose, then to place pose, open gripper, and move back up
                await self.move_to(above_place_pose, speed=0.05)
                await self.delay(1.0)
                await self.move_to(place_pose, speed=0.05)
                await self.delay(1.0)
                await self.open_gripper()
                await self.delay(1.0)

                above_place_pose.pose.position.z += 0.05
                await self.move_to(above_place_pose, speed=0.1)

            self.placed_count += 1
            box_string = "box" if self.placed_count == 1 else "boxes"

            self.get_logger().info(f"Sequence run successfully, {self.placed_count} {box_string} placed")

        except TimeoutError as exc:
            self.get_logger().warning(str(exc))


    # Run the main sequence continuously, returning to home position after each run
    async def run_continuously(self):
        while rclpy.ok():
            await self.run_sequence()
            await self.delay(1.0)
            self.get_logger().info(f"Homing...")
            await self.move_to_named_pose("home", speed=0.8)


def main():
    rclpy.init()
    node = RobotCommander()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()