import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, TextSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from ament_index_python.packages import get_package_share_directory


def package_launch_file(package_name, launch_file_name):
    return os.path.join(
        get_package_share_directory(package_name),
        "launch",
        launch_file_name,
    )


def generate_launch_description():
    launch_args = [
        DeclareLaunchArgument(
            "yolo_config_file",
            default_value=TextSubstitution(
                text="/root/racing_ws/config/yolov5sconfig.json"
            ),
        ),
        DeclareLaunchArgument(
            "yolo_executable",
            default_value=TextSubstitution(
                text="/root/racing_ws/install/racing_obstacle_detection_yolo/"
                "lib/racing_obstacle_detection_yolo/racing_obstacle_detection_yolo"
            ),
        ),
        DeclareLaunchArgument(
            "aurora_resolution_mode_index",
            default_value=TextSubstitution(text="2"),
        ),
        DeclareLaunchArgument(
            "aurora_rgb_fps",
            default_value=TextSubstitution(text="15"),
        ),
        DeclareLaunchArgument(
            "web_jpeg_quality",
            default_value=TextSubstitution(text="95.0"),
        ),
        DeclareLaunchArgument(
            "aurora_exposure_enable",
            default_value=TextSubstitution(text="True"),
        ),
        DeclareLaunchArgument(
            "aurora_exposure_time",
            default_value=TextSubstitution(text="1"),
        ),
        DeclareLaunchArgument(
            "aurora_gain_enable",
            default_value=TextSubstitution(text="True"),
        ),
        DeclareLaunchArgument(
            "aurora_gain_value",
            default_value=TextSubstitution(text="60"),
        ),
    ]

    # 1. Aurora camera. This device reports mode 2 as its maximum RGB mode:
    #    640x400. Pass numeric values explicitly so the driver does not fall
    #    back to its 320x200 default.
    aurora_camera_node = Node(
        package="deptrum-ros-driver-aurora930",
        executable="aurora930_node",
        namespace="aurora",
        output="screen",
        parameters=[{
            "rgb_enable": True,
            "ir_enable": False,
            "depth_enable": False,
            "point_cloud_enable": False,
            "rgbd_enable": False,
            "boot_order": 1,
            "resolution_mode_index": ParameterValue(
                LaunchConfiguration("aurora_resolution_mode_index"),
                value_type=int,
            ),
            "rgb_fps": ParameterValue(
                LaunchConfiguration("aurora_rgb_fps"),
                value_type=int,
            ),
            "ir_fps": 15,
            "exposure_enable": ParameterValue(
                LaunchConfiguration("aurora_exposure_enable"),
                value_type=bool,
            ),
            "exposure_time": ParameterValue(
                LaunchConfiguration("aurora_exposure_time"),
                value_type=int,
            ),
            "gain_enable": ParameterValue(
                LaunchConfiguration("aurora_gain_enable"),
                value_type=bool,
            ),
            "gain_value": ParameterValue(
                LaunchConfiguration("aurora_gain_value"),
                value_type=int,
            ),
            "depth_correction": False,
            "align_mode": False,
            "log_dir": "/tmp/",
            "stream_sdk_log_enable": False,
            "heart_enable": False,
        }],
    )

    # 2. JPEG encode: BGR -> JPEG for Web display only.
    jpeg_codec_node = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            package_launch_file("hobot_codec", "hobot_codec_encode.launch.py")
        ),
        launch_arguments={
            "codec_in_mode": "ros",
            "codec_in_format": "bgr8",
            "codec_out_mode": "ros",
            "codec_out_format": "jpeg",
            "codec_sub_topic": "/aurora/rgb/image_raw",
            "codec_pub_topic": "/image_mjpeg",
            "codec_jpg_quality": LaunchConfiguration("web_jpeg_quality"),
            "codec_input_framerate": LaunchConfiguration("aurora_rgb_fps"),
        }.items()
    )

    # 3. DNN input: JPEG -> NV12 shared memory. The codec on this platform
    #    supports this path; keep JPEG quality high to preserve QR edges.
    jpeg_decode_node = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            package_launch_file("hobot_codec", "hobot_codec_decode.launch.py")
        ),
        launch_arguments={
            "codec_in_mode": "ros",
            "codec_in_format": "jpeg",
            "codec_out_mode": "shared_mem",
            "codec_out_format": "nv12",
            "codec_sub_topic": "/image_mjpeg",
            "codec_pub_topic": "/hbmem_img",
            "codec_input_framerate": LaunchConfiguration("aurora_rgb_fps"),
        }.items()
    )

    # 4. Web 可视化
    web_node = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            package_launch_file("websocket", "websocket.launch.py")
        ),
        launch_arguments={
            "websocket_image_topic": "/image_mjpeg",
            "websocket_image_type": "mjpeg",
            "websocket_smart_topic": "/origincar_competition",
        }.items()
    )

    # 5. YOLOv5 推理（使用 racing_obstacle_detection_yolo 的专用 parser）
    yolo_node = Node(
        executable=LaunchConfiguration("yolo_executable"),
        output="screen",
        parameters=[
            {"is_shared_mem_sub": True},
            {"sub_img_topic": "/hbmem_img"},
            {"config_file": LaunchConfiguration("yolo_config_file")},
        ],
        arguments=["--ros-args", "--log-level", "warn"],
    )

    return LaunchDescription(launch_args + [
        aurora_camera_node,
        jpeg_codec_node,
        jpeg_decode_node,
        yolo_node,
        web_node
    ])
