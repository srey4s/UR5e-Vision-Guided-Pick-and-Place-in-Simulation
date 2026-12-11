"""
Launch the UR5e simulation with the shelf world, MoveIt, the camera and the
suction gripper.

    ros2 launch pick_bringup sim.launch.py

Besides the standard UR launch (ur_sim_moveit.launch.py) this starts:
  * a bridge for the camera topics (/camera/image, /camera/depth_image,
    /camera/camera_info)
  * a bridge for the gripper topics (/gripper/<item>/attach, detach, state)
  * release_items, which detaches all items at startup
  * static TFs base_link -> camera_link -> camera_optical_frame
"""

import math
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

from pick_place import scene


def _static_tf(name, xyz, rpy, parent, child):
    args = []
    for flag, v in zip(("--x", "--y", "--z", "--roll", "--pitch", "--yaw"), (*xyz, *rpy)):
        args += [flag, f"{v:.6f}"]
    return Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name=name,
        arguments=args + ["--frame-id", parent, "--child-frame-id", child],
        output="log",
    )


def generate_launch_description():
    share = get_package_share_directory("pick_bringup")
    world = os.path.join(share, "worlds", "shelf.sdf")
    robot = os.path.join(share, "urdf", "ur5e_suction.urdf.xacro")
    ur_sim_moveit = os.path.join(
        get_package_share_directory("ur_simulation_gz"), "launch", "ur_sim_moveit.launch.py"
    )
    camera_bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        name="camera_bridge",
        arguments=[
            # "[" means Gazebo -> ROS
            "/camera/image@sensor_msgs/msg/Image[gz.msgs.Image",
            "/camera/depth_image@sensor_msgs/msg/Image[gz.msgs.Image",
            "/camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo",
        ],
        parameters=[{"use_sim_time": True}],
        output="screen",
    )
    gripper_topics = []
    for item in scene.ITEMS:
        # "]" means ROS -> Gazebo, "[" means Gazebo -> ROS
        gripper_topics += [
            scene.gripper_topic(item, "attach") + "@std_msgs/msg/Empty]gz.msgs.Empty",
            scene.gripper_topic(item, "detach") + "@std_msgs/msg/Empty]gz.msgs.Empty",
            scene.gripper_topic(item, "state") + "@std_msgs/msg/String[gz.msgs.StringMsg",
        ]
    gripper_bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        name="gripper_bridge",
        arguments=gripper_topics,
        output="screen",
    )
    release_items = Node(package="pick_place", executable="release_items", output="screen")
    return LaunchDescription([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(ur_sim_moveit),
            launch_arguments={"ur_type": "ur5e", "world_file": world, "description_file": robot}.items(),
        ),
        camera_bridge,
        gripper_bridge,
        release_items,
        _static_tf("tf_camera", scene.CAMERA_POS, scene.camera_rpy(), "base_link", scene.CAMERA_FRAME),
        # camera body frame -> optical frame (standard rotation)
        _static_tf("tf_camera_optical", (0.0, 0.0, 0.0), (-math.pi / 2, 0.0, -math.pi / 2),
                   scene.CAMERA_FRAME, scene.CAMERA_OPTICAL_FRAME),
    ])
