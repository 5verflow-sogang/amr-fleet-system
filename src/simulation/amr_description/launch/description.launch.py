"""xacro를 처리해 robot_state_publisher를 띄운다.

    ros2 launch amr_description description.launch.py namespace:=amr_01

발행: /<namespace>/robot_description, /tf_static (센서·캐스터), /tf (바퀴, joint_states 필요)
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    xacro_file = os.path.join(
        get_package_share_directory('amr_description'), 'urdf', 'amr.urdf.xacro')

    namespace = LaunchConfiguration('namespace')
    robot_description = ParameterValue(
        Command([
            'xacro ', xacro_file,
            ' namespace:=', namespace,
            ' payload_mass:=', LaunchConfiguration('payload_mass'),
            ' gt_rate:=', LaunchConfiguration('gt_rate'),
            ' enable_camera:=', LaunchConfiguration('enable_camera'),
            ' max_linear_acceleration:=', LaunchConfiguration('max_linear_acceleration'),
            ' label_camera:=', LaunchConfiguration('label_camera'),
            ' body:=', LaunchConfiguration('body'),
            ' look:=', LaunchConfiguration('look'),
        ]),
        value_type=str)

    return LaunchDescription([
        DeclareLaunchArgument(
            'namespace', default_value='amr_01',
            description='로봇 네임스페이스. TF 프레임 접두어로도 쓴다'),
        DeclareLaunchArgument(
            'payload_mass', default_value='0.0',
            description='적재물 질량 [kg]'),
        DeclareLaunchArgument(
            'gt_rate', default_value='100',
            description='GT 토픽(ground_truth/odom) 발행 주기 [Hz]'),
        DeclareLaunchArgument(
            'enable_camera', default_value='true',
            description='RGBD 카메라 센서를 만들지. false면 TF 프레임만 남는다'),
        DeclareLaunchArgument(
            'max_linear_acceleration', default_value='1.0',
            description='DiffDrive 선가속 상한 [m/s²]. 크게 주면 바퀴 토크 한계가 질량에 따라 가감속을 정한다'),
        DeclareLaunchArgument(
            'label_camera', default_value='false',
            description='라벨 카메라(YOLO 학습 데이터 수집 전용)를 만들지'),
        DeclareLaunchArgument(
            'body', default_value='amr',
            description='몸체 종류. amr(기본) 또는 serving(트레이 타워, 식당 월드)'),
        DeclareLaunchArgument(
            'look', default_value='classic',
            description='겉모습(시각만): classic(지금 모양) 또는 realistic(serving을 실제 서빙 로봇처럼, serving_look.xacro)'),
        DeclareLaunchArgument(
            'use_sim_time', default_value='true',
            description='Gazebo /clock 사용 여부'),
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            namespace=namespace,
            parameters=[{
                'robot_description': robot_description,
                'use_sim_time': LaunchConfiguration('use_sim_time'),
            }],
            output='screen',
        ),
    ])
