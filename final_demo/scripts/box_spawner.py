#!/usr/bin/env python3
import math
import random
from pathlib import Path

import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.node import Node
from ros_gz_interfaces.srv import SpawnEntity
from std_srvs.srv import Trigger
from ament_index_python.packages import get_package_share_directory

from geometry_msgs.msg import Pose


def random_box_pose() -> Pose:
    yaw = random.uniform(-math.pi / 2, math.pi / 2)

    # Half-extent of the rotated square footprint along either world axis.
    half_extent = 0.045 / 2 * (abs(math.cos(yaw)) + abs(math.sin(yaw)))
    x_range = 0.3 / 2 - half_extent
    y_range = 0.3 / 2 - half_extent

    pose = Pose()
    pose.position.x = 0.60 + random.uniform(-x_range, x_range)
    pose.position.y = random.uniform(-y_range, y_range)
    pose.position.z = 1.025  # Tabletop at 1.0 m + half the box height
    pose.orientation.z = math.sin(yaw / 2)
    pose.orientation.w = math.cos(yaw / 2)

    # Return both the pose and the yaw angle for logging purposes
    return pose, yaw

class BoxSpawner(Node):
    def __init__(self):
        super().__init__("box_spawner")

        world = "workcell"
        model_path = (
            Path(get_package_share_directory("final_demo"))
            / "model" / "pick_box" / "model.sdf"
        )
        self.model_sdf = model_path.read_text(encoding="utf-8")

        if not model_path:
            raise ValueError("Set model_sdf to the path of pick_box/model.sdf")

        self.model_sdf = Path(model_path).read_text(encoding="utf-8")
        self.box_number = 1

        # Allow the Gazebo response to run while the Trigger callback awaits it.
        self.client_group = MutuallyExclusiveCallbackGroup()
        self.spawn_client = self.create_client(
            SpawnEntity,
            f"/world/{world}/create",
            callback_group=self.client_group,
        )
        self.spawn_service = self.create_service(
            Trigger, "/spawn_pick_box", self.spawn_box
        )

    async def spawn_box(self, _request, response):

        if not self.spawn_client.service_is_ready():
            response.message = "Gazebo create service is unavailable"
            return response

        name = f"pick_box_{self.box_number}"
        request = SpawnEntity.Request()
        factory = request.entity_factory
        factory.name = name
        factory.sdf = self.model_sdf.replace("__NUMBER__.png", f"{self.box_number}.png")
        factory.pose, yaw = random_box_pose()
        yaw_deg = math.degrees(yaw)
        factory.allow_renaming = False

        result = await self.spawn_client.call_async(request)
        response.success = result.success
        if result.success:
            self.box_number += 1
            response.message = f'Box spawned: x={factory.pose.position.x:.3f} y={factory.pose.position.y:.3f} yaw={yaw_deg:.3f} deg'
        else:
            response.message = f"Gazebo could not spawn {name}"

        return response

def main(args=None):
    rclpy.init(args=args)
    node = BoxSpawner()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == "__main__":
    main()