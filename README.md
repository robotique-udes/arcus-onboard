# arcus-onboard

ROS 2 (Jazzy) software that runs on the Arcus 3D car: the 3D-stack equivalent of `arcus-vesc`. It talks to the car's hardware (VESC, ZED X) and starts the shared arcus-3D packages.

| Package or folder | What it does |
| --- | --- |
| `arcus_onboard_bringup` | Starts the car (`onboard.launch.py`), holds the VESC settings (`config/vesc.yaml`) and `joint_state_estimator`, which turns the steering command and wheel speed into `/joint_states` so the robot model's wheels and steering move. |
| `vesc/` | VESC driver, Ackermann conversion and messages, copied unchanged from `arcus-vesc`. |
| `transport_drivers/` | Serial support for the VESC, copied unchanged from `arcus-vesc`. |
| `scripts/launch_car_packages.sh` | Startup script: serial port permissions, Wi-Fi power save, then the launch. |

## Shared with the simulation (arcus-3D)

The car and `arcus-simulation` run the same launch files from arcus-3D, so they publish the same robot model and TF tree:

- `arcus_description`: URDF and meshes (generated from the sim's MuJoCo car), the ZED X mount, the IMU frame, and `robot_state_publisher`.
- `arcus_localization`: EKF (`robot_localization`) and RTAB-Map.

```text
map ──> odom ──> base_link ──> chassis, wheels, steering   (robot_state_publisher + /joint_states)
   RTAB-Map   EKF          ├─> imu_link                    VESC IMU
                           └─> zed_camera_link ──> ZED X frames
```

Each transform has a single publisher. On the car, the ZED wrapper runs with `publish_urdf:=false publish_tf:=false publish_map_tf:=false`, and `vesc_to_odom` runs with `publish_tf: false`.

## Topics

| Topic | From | Used by |
| --- | --- | --- |
| `/drive` | `arcus_master` (joystick or pure pursuit) | `ackermann_to_vesc_node`, `joint_state_estimator` |
| `/odom` | `vesc_to_odom_node` (wheel odometry) | EKF, `joint_state_estimator` |
| `/imu/data` | `vesc_driver_node` (remapped from `imu/raw`, same name as the sim) | EKF |
| `/zed/zed_node/*` | ZED wrapper | EKF (orientation), RTAB-Map |
| `/odometry/filtered` | EKF | RTAB-Map |

## Build and run

Clone arcus-3D in the same workspace (`src/arcus-3D`), plus the ZED SDK and [`zed-ros2-wrapper`](https://github.com/stereolabs/zed-ros2-wrapper) on the Jetson.

```bash
colcon build --symlink-install
source install/setup.bash
ros2 launch arcus_onboard_bringup onboard.launch.py
```

### Choosing what runs: `config/arcus.yaml`

As in arcus-vesc, `arcus_onboard_bringup/config/arcus.yaml` sets what the launch starts. The robot model, `joint_state_estimator`, the VESC, the ZED X and `arcus_master` always run.

| Setting | Default | What it does |
| --- | --- | --- |
| `controllers.drive_controller` | `true` | Joystick driving and the deadman button |
| `controllers.pure_pursuit` | `false` | Waypoint following (`pure_pursuit.waypoints_file_path`, empty = pure_pursuit's config) |
| `arcus_master.deadman_required` | `true` | `/drive` reaches the car only while the deadman is held |
| `localization.run_ekf` | `true` | EKF (`odom -> base_link`) |
| `localization.run_slam` | `true` | RTAB-Map (`map -> odom`); needs `run_ekf` and the ZED |
| `localization.localize` | `false` | Localize in the saved map (`database_path`) instead of building a new one |

A launch argument with the setting's name overrides it for one run, for example `pure_pursuit:=true run_slam:=false`, or `zed:=false run_ekf:=false` to test the VESC alone.

The sensors are launch arguments only: `zed:=false` leaves out the ZED wrapper (testing without the camera), and `external_imu:=true external_imu_xyz:="x y z" external_imu_rpy:="r p y"` adds `ext_imu_link` to the model. Its driver and EKF input are still a TODO in `onboard.launch.py`. `config:=/path/to/file.yaml` uses another file. Build with `--symlink-install` so edits to `arcus.yaml` apply without rebuilding.

## To check on the real car

- The sensor mounts in `arcus_description/urdf/arcus.urdf.xacro` come from the sim model. Measure the ZED X and VESC positions on the car. If they differ, fix both the xacro and the sim's `vehicle.xml`.
- The VESC gains come from the 2D car (`config/vesc.yaml`).
- The VESC IMU orientation relative to `imu_link`.
