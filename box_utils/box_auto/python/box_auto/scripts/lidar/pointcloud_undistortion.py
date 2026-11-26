#!/usr/bin/env python3

import os
from pathlib import Path
import subprocess
import rosbag
from box_auto.utils import get_bag, upload_bag
from box_auto.utils.atomic_file import atomic_output
from box_auto.utils.ros_session import private_ros_session
import tf
from geometry_msgs.msg import TransformStamped, Quaternion
from tf2_msgs.msg import TFMessage
import copy
from tqdm import tqdm
import numpy as np


def launch_undistorter(
    run_camera_sync,
    input_image_path,
    input_image_topic,
    input_rosbag_path,
    input_trajectory_bag_path,
    input_tf_static_bag_path,
    output_bag_path,
    pcd_topic_in,
    child_frame,
    target_frame,
    unified_undistortion,
):
    output_bag_path = Path(output_bag_path)
    if os.path.lexists(output_bag_path):
        raise FileExistsError(output_bag_path)
    inputs = [input_rosbag_path, input_trajectory_bag_path, input_tf_static_bag_path]
    if run_camera_sync:
        inputs.append(input_image_path)
    for path in inputs:
        if not path or not Path(path).is_file():
            raise FileNotFoundError(str(path))
    with rosbag.Bag(str(input_rosbag_path), "r") as bag:
        topics = bag.get_type_and_topic_info().topics
        if pcd_topic_in not in topics or topics[pcd_topic_in].msg_type != "sensor_msgs/PointCloud2":
            raise ValueError("Missing PointCloud2 input topic: " + pcd_topic_in)
    with atomic_output(output_bag_path, overwrite=False) as pending:
        parameters = dict(
            run_camera_sync=str(run_camera_sync).lower(),
            lidar_bag_path=input_rosbag_path,
            image_bag_path=input_image_path or "",
            input_image_topic=input_image_topic,
            trajectory_bag_path=input_trajectory_bag_path,
            tf_static_bag_path=input_tf_static_bag_path,
            output_bag_path=pending,
            lidar_topic=pcd_topic_in,
            child_frame=child_frame,
            unified_undistortion=str(unified_undistortion).lower(),
            target_frame=target_frame,
        )
        with private_ros_session() as environment:
            subprocess.run(
                ["roslaunch", "pointcloud_undistortion", "undistort_pointcloud.launch"]
                + [key + ":=" + str(value) for key, value in parameters.items()],
                env=environment,
                check=True,
            )
        # roslaunch may return zero after a required node fails. Require actual
        # undistorted clouds before exposing the output to subsequent stages.
        with rosbag.Bag(str(pending), "r") as bag:
            if not bag.get_message_count(topic_filters=[pcd_topic_in + "_undistorted"]):
                raise ValueError("Undistortion produced no point clouds")
    upload_bag(str(output_bag_path))


def switch_tf(exists_skip=False):
    if exists_skip:
        try:
            get_bag("*_lpc_tf_reverse.bag")
            return
        except:
            pass

    # Get input and output bag file names
    bag_in = get_bag("*_lpc_tf.bag")
    bag_out = bag_in.replace("_lpc_tf.bag", "_lpc_tf_reverse.bag")

    # Open input and output bag files
    with rosbag.Bag(bag_in, "r") as in_bag, rosbag.Bag(bag_out, "w", compression="lz4") as out_bag:
        tf_message_count = in_bag.get_message_count() - 1  # -1 to exclude the /tf_static message

        for topic, msg, t in tqdm(
            in_bag.read_messages(topics=["/tf"]), total=tf_message_count, desc="Processing TF messages"
        ):
            new_transforms = []
            for transform in msg.transforms:
                if transform.header.frame_id == "odom" and transform.child_frame_id == "base":
                    # Invert the transform
                    inverted_transform = TransformStamped()
                    inverted_transform.header = copy.deepcopy(transform.header)
                    inverted_transform.header.frame_id = transform.child_frame_id
                    inverted_transform.child_frame_id = transform.header.frame_id

                    # Extract the original rotation as a quaternion
                    original_quaternion = [
                        transform.transform.rotation.x,
                        transform.transform.rotation.y,
                        transform.transform.rotation.z,
                        transform.transform.rotation.w,
                    ]
                    # Compute the inverse rotation
                    inverted_quaternion = tf.transformations.quaternion_inverse(original_quaternion)

                    # Convert the inverted quaternion to a rotation matrix
                    R_inv = tf.transformations.quaternion_matrix(inverted_quaternion)[:3, :3]

                    # Extract the original translation vector
                    original_translation = np.array(
                        [
                            transform.transform.translation.x,
                            transform.transform.translation.y,
                            transform.transform.translation.z,
                        ]
                    )
                    # Compute the inverted translation: t_inv = -R_inv * t
                    inverted_translation = -np.dot(R_inv, original_translation)

                    inverted_transform.transform.translation.x = inverted_translation[0]
                    inverted_transform.transform.translation.y = inverted_translation[1]
                    inverted_transform.transform.translation.z = inverted_translation[2]

                    inverted_transform.transform.rotation = Quaternion(
                        x=inverted_quaternion[0],
                        y=inverted_quaternion[1],
                        z=inverted_quaternion[2],
                        w=inverted_quaternion[3],
                    )

                    new_transforms.append(inverted_transform)
                else:
                    new_transforms.append(transform)

            out_bag.write(topic, TFMessage(transforms=new_transforms), t)


if __name__ == "__main__":
    is_unified = True
    input_trajectory_bag_path = None
    print("Unified undistortion is enabled. Combined tf will be used.")
    input_trajectory_bag_path = get_bag("*tf_minimal.bag")

    # TF static
    input_tf_static_path = get_bag("*_tf_static_start_end.bag", return_upon_no_files=True)
    if input_tf_static_path is None:
        print("No static tf bag found. Using minimal tf bag instead.")
        input_tf_static_path = get_bag("*_tf_static.bag")

    # Filtered Hesai bag
    run_camera_sync = True  # Set to False if you want to use the existing camera sync
    input_image_path = get_bag("*_nuc_alphasense_color.bag")
    print(f"Input image path: {input_image_path}")
    input_image_topic = "/gt_box/alphasense_driver_node/cam1/color_corrected/image/compressed"
    input_hesai_bag_path = get_bag("*_nuc_hesai_ready.bag")
    output_hesai_bag_path = input_hesai_bag_path.replace("_nuc_hesai_ready.bag", "_nuc_hesai_undist.bag")
    launch_undistorter(
        run_camera_sync,
        input_image_path,
        input_image_topic,
        input_hesai_bag_path,
        input_trajectory_bag_path,
        input_tf_static_path,
        output_hesai_bag_path,
        pcd_topic_in="/gt_box/hesai/points",
        child_frame="base",  # Used if not unified
        target_frame="odom",
        unified_undistortion=is_unified,
    )

    # Filtered Livox bag
    input_livox_bag_path = get_bag("*_nuc_livox_ready.bag")
    output_livox_bag_path = input_livox_bag_path.replace("_nuc_livox_ready.bag", "_nuc_livox_undist.bag")
    launch_undistorter(
        run_camera_sync=run_camera_sync,
        input_image_path=input_image_path,
        input_image_topic=input_image_topic,
        input_rosbag_path=input_livox_bag_path,
        input_trajectory_bag_path=input_trajectory_bag_path,
        input_tf_static_bag_path=input_tf_static_path,
        output_bag_path=output_livox_bag_path,
        pcd_topic_in="/gt_box/livox/lidar",
        child_frame="base",  # Used if not unified
        target_frame="odom",
        unified_undistortion=is_unified,
    )

    # # Airy
    # input_livox_bag_path = get_bag("*_gps.bag")
    # output_livox_bag_path = input_livox_bag_path.replace("_gps.bag", "_gps_undist.bag")
    # launch_undistorter(
    #     input_livox_bag_path,
    #     input_trajectory_bag_path,
    #     input_tf_static_path,
    #     output_livox_bag_path,
    #     pcd_topic_in="/rslidar_points",
    #     child_frame="base",  # Used if not unified
    #     target_frame="odom",
    #     unified_undistortion=is_unified,
    # )
