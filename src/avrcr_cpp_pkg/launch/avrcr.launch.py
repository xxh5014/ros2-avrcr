import os
import xacro
from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory



from launch.substitutions import Command
from launch_ros.parameter_descriptions import ParameterValue

#robot_state_publisher
#lidar_publisher
#imu_publisher
#odom_publisher
#robot_localization
#slam_toolbox


def generate_launch_description():
    pkg_path = get_package_share_directory('avrcr_cpp_pkg')

    # 用 xacro Python API 直接处理 URDF，得到纯字符串（Jazzy 下最可靠）
    xacro_file = os.path.join(pkg_path, 'urdf', 'avrcr.urdf.xacro')
    robot_desc = xacro.process_file(xacro_file).toxml()
    robot_desc = ParameterValue(Command(['xacro ', xacro_file]), value_type=str)

    # ------ robot_localization 配置文件 ------
    ekf_config = os.path.join(pkg_path, 'config', 'ekf.yaml')


    return LaunchDescription([
        # 发布 URDF（把 link/joint 的 TF 树给出来：base_link → left_wheel 等）
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            parameters=[{'robot_description': robot_desc}],
            output='screen'
        ),
        # joint_state_publisher 为 continuous 关节（车轮）发布默认关节状态

        #Node(
        #    #package='joint_state_publisher',
        #    #executable='joint_state_publisher',
        #    package='joint_state_publisher_gui',
        #    executable='joint_state_publisher_gui',
        #    parameters=[{'robot_description': robot_desc}],#加了这条，不需要订阅 topic 等消息，启动更快，立刻就能开始发关节状态
        #    name='joint_state_publisher',
        #    output='screen'
        #),

        # 激光雷达节点
        Node(
            package='avrcr_cpp_pkg',
            executable='lidar_publisher',
            name='lidar_publisher',
            output='screen'
        ),

        # IMU 发布器
        Node(
            package='avrcr_cpp_pkg',
            executable='imu_publisher',
            name='imu_publisher',
            output='screen'
        ),

        # 航迹推算（发布 /odom，x,y 可信；yaw covariance 很大让 EKF 不相信它）
        Node(
            package='avrcr_cpp_pkg',
            executable='odom_publisher',
            parameters=[{
                'publish_tf': False,  # 不发布 TF
                #'wheel_radius': 0.125,
                #'wheel_separation': 0.76
            }],
            name='odom_publisher',
            output='screen'
        ),
        Node(
            package='rf2o_laser_odometry',
            executable='rf2o_laser_odometry_node',
            name='rf2o_laser_odometry_node',
            output='screen',
            parameters=[{
                'laser_scan_topic': '/scan',
                'odom_topic': '/rf2o_odom',
                'base_frame_id': 'base_link',
                'odom_frame_id': 'odom',
                'freq': 10.0,
                'publish_tf': False,
                'init_pose_from_topic': '',
            }]
        ),

        # ⭐ robot_localization 的 EKF：融合 odom + IMU，发布 odom -> base_link TF
        Node(
            package='robot_localization',
            executable='ekf_node',
            name='ekf_filter_node',
            output='screen',
            parameters=[ekf_config]
        ),

        
    ])