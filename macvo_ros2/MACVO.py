#!/usr/bin/env python3
import rclpy
import torch
import pypose as pp
import os
from pathlib import Path
import logging

from rclpy.node import Node
from sensor_msgs.msg import Image, PointCloud, CompressedImage, CameraInfo
from geometry_msgs.msg import PoseStamped
from message_filters import ApproximateTimeSynchronizer, Subscriber
from ament_index_python.packages import get_package_share_directory
from builtin_interfaces.msg import Time

from macvo_ros2.MessageFactory import (
    to_stamped_pose, from_compressed_image, to_pointcloud, to_image
)
from macvo.Odometry.MACVO import MACVO
from macvo.DataLoader import StereoFrame, StereoData, SmartResizeFrame
from macvo.Utility.Config import load_config
from macvo.Utility.Timer import Timer
from macvo.Utility.PrettyPrint import Logger


PACKAGE_NAME = "macvo_ros2"


class MACVONode(Node):
    def __init__(self):
        super().__init__("macvo")

        # -----------------------------
        # Declare ROS parameters
        # -----------------------------
        self.declare_parameter("config_path", "s3e_macvo.yaml")
        self.declare_parameter("imageL_subscribe", "/Alpha/left_cam/image_rect/compressed")
        self.declare_parameter("imageR_subscribe", "/Alpha/right_cam/image_rect/compressed")
        self.declare_parameter("pose_publish", "/macvo/pose")
        self.declare_parameter("map_pc_publish", "/macvo/map")
        self.declare_parameter("imageL_publish", "/macvo/img")
        self.declare_parameter("queue_size", 2)
        self.declare_parameter("slop", 0.1)
        self.declare_parameter("coord_frame", "odom")

        # Retrieve parameters
        config = Path(os.path.join(
            get_package_share_directory(PACKAGE_NAME), "config",
            self.get_parameter("config_path").get_parameter_value().string_value))
        imageL_sub = self.get_parameter("imageL_subscribe").get_parameter_value().string_value
        imageR_sub = self.get_parameter("imageR_subscribe").get_parameter_value().string_value
        pose_pub   = self.get_parameter("pose_publish").get_parameter_value().string_value
        map_pub    = self.get_parameter("map_pc_publish").get_parameter_value().string_value
        img_pub    = self.get_parameter("imageL_publish").get_parameter_value().string_value
        queue_size = self.get_parameter("queue_size").get_parameter_value().integer_value
        slop       = self.get_parameter("slop").get_parameter_value().double_value
        self.coord_frame = self.get_parameter("coord_frame").get_parameter_value().string_value

        self.get_logger().info(f"Loaded config: {config}")
        self.get_logger().info(f"Subscribed topics: {imageL_sub}, {imageR_sub}")
        self.get_logger().info(f"Publishing to: {pose_pub}, {map_pub}, {img_pub}")

        # -----------------------------
        # Setup message filters
        # -----------------------------
        imageL_recv = Subscriber(self, CompressedImage, imageL_sub, qos_profile=1)
        imageR_recv = Subscriber(self, CompressedImage, imageR_sub, qos_profile=1)
        caminfoL_recv = Subscriber(self, CameraInfo, imageL_sub.replace("image_rect/compressed", "camera_info"), qos_profile=1)
        caminfoR_recv = Subscriber(self, CameraInfo, imageR_sub.replace("image_rect/compressed", "camera_info"), qos_profile=1)

        self.stereo_recv = ApproximateTimeSynchronizer(
            [imageL_recv, imageR_recv, caminfoL_recv, caminfoR_recv],
            queue_size=queue_size,
            slop=slop
        )
        self.stereo_recv.registerCallback(self.receive_stereo)

        # -----------------------------
        # Publishers
        # -----------------------------
        self.pose_send = self.create_publisher(PoseStamped, pose_pub, qos_profile=1)
        self.map_send  = self.create_publisher(PointCloud, map_pub, qos_profile=1)
        self.img_send  = self.create_publisher(Image, img_pub, qos_profile=1)

        # -----------------------------
        # Load MACVO config and model
        # -----------------------------
        cfg, _ = load_config(config)
        self.frame_id, self.camera = 0, cfg.Camera

        original_cwd = os.getcwd()
        try:
            os.chdir(get_package_share_directory(PACKAGE_NAME))
            self.get_logger().info("Loading MAC-VO model...")
            self.odometry = MACVO[StereoFrame].from_config(cfg)
        finally:
            os.chdir(original_cwd)

        self.frame_fn = SmartResizeFrame({"height": 320, "width": 320, "interp": "bilinear"})
        self.odometry.register_on_optimize_finish(self.publish_data)

    # -----------------------------
    # Callbacks
    # -----------------------------
    def publish_data(self, system: MACVO):
        pose = pp.SE3(system.graph.frames.data["pose"][-1])
        time_ns = int(system.graph.frames.data["time_ns"][-1].item())
        time = Time()
        time.sec = time_ns // 1_000_000_000
        time.nanosec = time_ns % 1_000_000_000

        pose_msg = to_stamped_pose(pose, self.coord_frame, time)

        # Map
        if system.mapping:
            points = system.graph.get_frame2map(system.graph.frames[-2:-1])
        else:
            points = system.graph.get_match2point(system.graph.get_frame2match(system.graph.frames[-1:]))

        map_pc_msg = to_pointcloud(
            position=points.data["pos_Tw"],
            keypoints=None,
            frame_id=self.coord_frame,
            colors=points.data["color"],
            time=time,
        )

        self.pose_send.publish(pose_msg)
        self.map_send.publish(map_pc_msg)

    def receive_stereo(self, msg_imageL, msg_imageR, msg_caminfoL, msg_caminfoR):
        imageL, timestamp = from_compressed_image(msg_imageL), msg_imageL.header.stamp
        imageR = from_compressed_image(msg_imageR)

        fx, fy, cx, cy = msg_caminfoL.k[0], msg_caminfoL.k[4], msg_caminfoL.k[2], msg_caminfoL.k[5]

        stereo_frame = self.frame_fn(StereoFrame(
            idx=[self.frame_id],
            time_ns=[timestamp.nanosec + timestamp.sec * 1_000_000_000],
            stereo=StereoData(
                T_BS=pp.identity_SE3(1),
                K=torch.tensor([[
                    [fx, 0., cx],
                    [0., fy, cy],
                    [0., 0., 1.],
                ]]),
                baseline=torch.tensor([self.camera.bl]),
                time_ns=[timestamp.nanosec + timestamp.sec * 1_000_000_000],
                height=imageL.shape[0],
                width=imageL.shape[1],
                imageL=torch.tensor(imageL)[..., :3].float().permute(2, 0, 1).unsqueeze(0) / 255.,
                imageR=torch.tensor(imageR)[..., :3].float().permute(2, 0, 1).unsqueeze(0) / 255.,
            )
        ))
        self.odometry.run(stereo_frame)
        self.frame_id += 1

    def destroy_node(self):
        self.odometry.terminate()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = MACVONode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
