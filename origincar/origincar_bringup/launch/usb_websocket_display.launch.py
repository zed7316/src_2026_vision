import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, ExecuteProcess
from launch_ros.actions import Node
from launch.substitutions import TextSubstitution, LaunchConfiguration
from launch.launch_description_sources import PythonLaunchDescriptionSource
from ament_index_python import get_package_share_directory, get_package_prefix

def generate_launch_description():

    dnn_node_example_path = os.path.join(get_package_prefix('dnn_node_example'), "lib/dnn_node_example")
    os.system(f"cp -r {dnn_node_example_path}/config .")

    launch_args = [
        DeclareLaunchArgument("dnn_example_config_file", default_value=TextSubstitution(text="config/fcosworkconfig.json")),
        DeclareLaunchArgument("dnn_example_dump_render_img", default_value=TextSubstitution(text="0")),
        DeclareLaunchArgument("dnn_example_image_width", default_value=TextSubstitution(text="480")),
        DeclareLaunchArgument("dnn_example_image_height", default_value=TextSubstitution(text="272")),
        DeclareLaunchArgument("dnn_example_msg_pub_topic_name", default_value=TextSubstitution(text="hobot_dnn_detection")),
        DeclareLaunchArgument('device', default_value='/dev/video0', description='usb camera device'),
    ]

    rosbridge_node = ExecuteProcess(
        cmd=['ros2', 'launch', 'rosbridge_server', 'rosbridge_websocket_launch.xml'],
        output='screen'
    )

    usb_node = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(      # launch 文件来源
            get_package_share_directory('hobot_usb_cam') + '/launch/hobot_usb_cam.launch.py'
        ),
        launch_arguments={                  # 传递给子文件的参数（字典.items()）
            'usb_image_width': '640',
            'usb_image_height': '480',
            'usb_zero_copy': 'True',
            'usb_video_device': LaunchConfiguration('device')
        }.items()
    )

    nv12_decode_node = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            get_package_share_directory('hobot_codec') + '/launch/hobot_codec_decode.launch.py'
        ),
        launch_arguments={
            'codec_channel': '1',
            'codec_in_format': 'jpeg',
            'codec_out_format': 'nv12',
            'codec_in_mode': 'shared_mem',
            'codec_out_mode': 'shared_mem',
            'codec_sub_topic': '/hbmem_img',
            'codec_pub_topic': '/nv12_img'
        }.items()
    )

    """
    |      参数名      |           含义             |                 取值                   |         默认值         |
    |------------------|---------------------------|----------------------------------------|-----------------------|
    | channel          | 处理通道号                 | 0-3                                    | 0                     |
    | in_mode          | 接入数据传输的方式          | ros/shared_mem                         | ros                   |
    | out_mode         | 发出数据传输方式            | ros/shared_mem                         | ros                   |
    | in_format        | 订阅的数据格式              | bgr8/rgb8/nv12/jpeg/h264/h265          | bgr8                  |
    | out_format       | 处理后发布的数据格式         | bgr8/rgb8/nv12/jpeg/h264/h265         | jpeg                   |
    | sub_topic        | 订阅的话题名字               | 任意字符串，但必须是别的node发布的topic | /image_raw             |
    | pub_topic        | 发布的话题名字               | 任意字符串                            | /image_raw/compressed  |
    | enc_qp           | 264/265编码质量             | 浮点数 0-100                          | 10.0                   |
    | jpg_quality      | jpeg 编码质量               | 浮点数 0-100                          | 60.0                   |
    | input_framerate  | 输入帧率，实际送数据帧率     | 正整数                                | 30                     |
    | output_framerate | 输出帧率，仅编码模式支持配置 | 正整数，小于等于输入帧率                | -1 (不开启帧率控制)     |
    | dump_output      | 存储编解码输出配置          | True存储，False不存储                  | False                 |
    """

    img_encode_node = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            get_package_share_directory('hobot_codec') + '/launch/hobot_codec_encode.launch.py'
        ),
        launch_arguments={
            'codec_channel': '2',
            'codec_jpg_quality': '70.0',
            'codec_output_framerate': '30',
            'codec_in_format': 'nv12',
            'codec_out_format': 'jpeg',
            'codec_in_mode': 'shared_mem',
            'codec_out_mode': 'ros',
            'codec_sub_topic': '/nv12_img',
            'codec_pub_topic': '/jpeg_img'
        }.items()
    )

    web_node = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            get_package_share_directory('websocket') + '/launch/websocket.launch.py'
        ),
        launch_arguments={
            'websocket_image_topic': '/jpeg_img',
            'websocket_image_type': 'mjpeg',
            'websocket_smart_topic': '/racing_obstacle_detection'   # racing_track_center_detection
        }.items()
    )

    racing_track_detection_resnet_go = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            get_package_share_directory('racing_track_detection_resnet_go') + '/launch/racing_track_detection_resnet.launch.py'
        )
    )

    racing_track_detection_resnet_s = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            get_package_share_directory('racing_track_detection_resnet_s') + '/launch/racing_track_detection_resnet.launch.py'
        )
    )

    racing_track_detection_resnet_n = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            get_package_share_directory('racing_track_detection_resnet_n') + '/launch/racing_track_detection_resnet.launch.py'
        )
    )

    racing_track_detection_resnet_back = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            get_package_share_directory('racing_track_detection_resnet_back') + '/launch/racing_track_detection_resnet.launch.py'
        )
    )


    racing_obstacle_detection_yolo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            get_package_share_directory('racing_obstacle_detection_yolo') + '/launch/racing_obstacle_detection_yolo.launch.py'
        )
    )

    origincar_base = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            get_package_share_directory('origincar_base') + '/launch/origincar_bringup.launch.py'
        )
    )

    racing_control = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            get_package_share_directory('racing_control') + '/launch/racing_control.launch.py'
        )
    )

    dnn_node_example_node = Node(
        package='dnn_node_example',                 # 功能包名
        executable='example',                       # 可执行文件名
        output='screen',                            # 输出方式，'screen'表示输出到屏幕  
        parameters=[                                # 传递给节点的参数列表（字典）
            {"config_file": LaunchConfiguration('dnn_example_config_file')},
            {"dump_render_img": LaunchConfiguration('dnn_example_dump_render_img')},
            {"feed_type": 1},
            {"is_shared_mem_sub": 1},
            {"msg_pub_topic_name": LaunchConfiguration("dnn_example_msg_pub_topic_name")}
        ],
        arguments=['--ros-args', '--log-level', 'warn']     # 传递给节点的命令行参数（列表）
    )

    vision_language_model = Node(
        package='vision_language_model',
        executable='vision_language_model',
        output='screen',
        arguments=['--ros-args', '--log-level', 'info']
    )

    qrcode = Node(
        package='qrcode',
        executable='qrcode',
        output='screen',
        arguments=['--ros-args', '--log-level', 'info']
    )

    return LaunchDescription(launch_args + [
        rosbridge_node,
        usb_node,
        nv12_decode_node,
        img_encode_node,  
        qrcode,
        racing_track_detection_resnet_go,
        racing_track_detection_resnet_s,
        racing_track_detection_resnet_n,
        racing_track_detection_resnet_back,
        racing_obstacle_detection_yolo,
        origincar_base,
        web_node,
        vision_language_model,
        racing_control,
    ])
