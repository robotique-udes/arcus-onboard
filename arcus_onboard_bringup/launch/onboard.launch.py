"""Start the Arcus 3D car: the arcus-onboard equivalent of arcus-vesc's arcus_bringup.

  robot model     arcus_description (arcus-3D)       base_link -> sensors, /robot_description
  joint states    joint_state_estimator               wheels and steering in the model
  VESC            vesc_driver + vesc_ackermann        /drive -> motor/servo, /odom, /imu/data
  ZED X           zed_wrapper                         /zed/zed_node/* (RGB-D, cloud, IMU, VIO)
  localization    arcus_localization (arcus-3D)       EKF odom -> base_link, RTAB-Map map -> odom
  driving         arcus_master, drive_controller,     /drive from the joystick or pure pursuit
                  pure_pursuit (arcus-3D)

The robot model and localization are the same launch files arcus-simulation runs, so the car
and the sim publish the same TF tree:

  map -> odom -> base_link -> chassis, wheels, imu_link, zed_camera_link -> ZED frames
  (RTAB-Map)  (EKF)          (robot_state_publisher)

What starts (controllers, localization) is set in config/arcus.yaml; a launch
argument with the same name as a setting overrides it for one run.

  ros2 launch arcus_onboard_bringup onboard.launch.py
  ros2 launch arcus_onboard_bringup onboard.launch.py localize:=true          # drive in the saved map
  ros2 launch arcus_onboard_bringup onboard.launch.py pure_pursuit:=true run_slam:=false
"""

import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _include(package: str, launch_file: str, **arguments) -> IncludeLaunchDescription:
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory(package), 'launch', launch_file)
        ),
        launch_arguments={k: str(v) for k, v in arguments.items()}.items(),
    )


# arcus.yaml section and key of each setting; the launch argument has the key's name.
SETTINGS = {
    'drive_controller': 'controllers',
    'pure_pursuit': 'controllers',
    'waypoints_file_path': 'pure_pursuit',
    'deadman_required': 'arcus_master',
    'run_ekf': 'localization',
    'run_slam': 'localization',
    'localize': 'localization',
    'database_path': 'localization',
}


def _settings(context) -> dict:
    """arcus.yaml, with the launch arguments that were given on top."""
    path = LaunchConfiguration('config').perform(context).strip() or os.path.join(
        get_package_share_directory('arcus_onboard_bringup'), 'config', 'arcus.yaml'
    )
    with open(os.path.abspath(os.path.expanduser(path))) as f:
        config = yaml.safe_load(f) or {}
    settings = {}
    for key, section in SETTINGS.items():
        override = LaunchConfiguration(key).perform(context).strip()
        if override:
            settings[key] = override
        elif key in (config.get(section) or {}):
            settings[key] = config[section][key]
        else:
            raise RuntimeError(f'{path}: missing {section}.{key}')
    print(f'[onboard] {path}: ' + ', '.join(f'{k}={v}' for k, v in settings.items()))
    return settings


def _on(value) -> bool:
    return str(value).lower() in ('true', '1', 'yes')


def _launch_setup(context, *_args, **_kwargs):
    cfg = _settings(context)
    arg = lambda name: LaunchConfiguration(name).perform(context)  # noqa: E731
    vesc_params = os.path.join(
        get_package_share_directory('arcus_onboard_bringup'), 'config', 'vesc.yaml'
    )

    actions = [
        # --- Robot model (shared with arcus-simulation) ---
        _include(
            'arcus_description', 'description.launch.py',
            external_imu=str(_on(arg('external_imu'))).lower(),
            external_imu_xyz=arg('external_imu_xyz'),
            external_imu_rpy=arg('external_imu_rpy'),
        ),
        Node(
            package='arcus_onboard_bringup',
            executable='joint_state_estimator',
            name='joint_state_estimator',
            output='log',
        ),
        # --- VESC ---
        Node(
            package='vesc_driver',
            executable='vesc_driver_node',
            name='vesc_driver_node',
            output='screen',
            parameters=[vesc_params],
            # The sim's IMU topic, so arcus_localization takes the same inputs on both.
            remappings=[('imu/raw', '/imu/data')],
        ),
        Node(
            package='vesc_ackermann',
            executable='ackermann_to_vesc_node',
            name='ackermann_to_vesc_node',
            output='screen',
            parameters=[vesc_params],
        ),
        Node(
            package='vesc_ackermann',
            executable='vesc_to_odom_node',
            name='vesc_to_odom_node',
            output='screen',
            parameters=[vesc_params],
        ),
        # --- Driving (arcus-3D): arcus_master picks the /drive source ---
        _include(
            'arcus_master', 'master_node.launch.py',
            deadman_required=str(_on(cfg['deadman_required'])).lower(),
        ),
    ]

    # --- Controllers ---
    if _on(cfg['drive_controller']):
        actions.append(_include('drive_controller', 'drive_controller.launch.py'))
    if _on(cfg['pure_pursuit']):
        pp_args = {}
        if cfg['waypoints_file_path']:
            pp_args['waypoints_file_path'] = cfg['waypoints_file_path']
        actions.append(_include('pure_pursuit', 'pure_pursuit.launch.py', **pp_args))

    # --- Sensors ---
    if _on(arg('zed')):
        # The wrapper's own URDF and TF are off: arcus_description has the camera on the car,
        # the EKF owns odom -> base_link and RTAB-Map map -> odom. It still publishes
        # zed_left_camera_frame -> zed_imu_link (factory calibration), as the sim bridge does.
        actions.append(
            _include(
                'zed_wrapper', 'zed_camera.launch.py',
                camera_name='zed',
                camera_model='zedx',
                publish_urdf='false',
                publish_tf='false',
                publish_map_tf='false',
            )
        )
    # TODO external IMU: start its driver here (frame_id ext_imu_link) once the sensor is
    # chosen, and add it to arcus_localization's EKF as imu1.

    # --- Localization ---
    if _on(cfg['run_ekf']):
        actions.append(
            _include(
                'arcus_localization', 'localization.launch.py',
                slam=str(_on(cfg['run_slam'])).lower(),
                localization=str(_on(cfg['localize'])).lower(),
                database_path=cfg['database_path'],
            )
        )
    elif _on(cfg['run_slam']):
        print('[onboard] run_slam ignored: RTAB-Map uses the EKF odometry, and run_ekf is false')
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'config', default_value='', description='Settings file (empty = config/arcus.yaml)'
        ),
        *[
            DeclareLaunchArgument(
                key, default_value='', description=f'Override arcus.yaml {section}.{key}'
            )
            for key, section in SETTINGS.items()
        ],
        # Sensors: always on, not in arcus.yaml. zed:=false is for testing without the camera.
        DeclareLaunchArgument('zed', default_value='true', description='Start the ZED X wrapper'),
        DeclareLaunchArgument('external_imu', default_value='false', description='Add ext_imu_link'),
        DeclareLaunchArgument('external_imu_xyz', default_value='0 0 0.05'),
        DeclareLaunchArgument('external_imu_rpy', default_value='0 0 0'),
        OpaqueFunction(function=_launch_setup),
    ])
