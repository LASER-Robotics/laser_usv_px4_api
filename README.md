# LASER USV PX4 API

This API serves as the communication bridge between the autopilot hardware and the high/low-level control systems on the companion computer, managing time synchronization and reference frame conversions.

-   **Subscribed Topics:**
    - `/rahcm/actuator_motors`: Used to send normalized commands directly to USV's motors.
    - `/<namespace>/external_odometry` (`nav_msgs/msg/Odometry`) accepts odometry from an external source.

-   **Published Topics:**
    - `/imu`: Publishes filtered data from the autopilot's internal IMU (Inertial Measurement Unit).
    - `/odometry`: Publishes the estimated state of the USV, including its position, orientation, and velocities.

-   **Services:**
    - `/arm`: Service to arm the USV's motors. 
    - `/disarm`: Service to disarm the USV's motors. 

-   The Offboard mode configuration can be set in `api.yaml`:
```
offboard: 
    position: true              # to work with control manager
    velocity: false
    acceleration: false
    attitude: false
    thrust_and_torque: false
    body_rate: false
    direct_actuator: false      # to work with teleop
```
This configuration defines which setpoint type PX4 will accept through Offboard mode. The fields are prioritized from top to bottom, so only one control level should be enabled at a time. To use the teleoperation node (from [`laser_usv_teleop`](https://github.com/LASER-Robotics/laser_usv_teleop)), set `direct_actuator: true`. To use the Control Manager (from [`laser_usv_control_manager`](https://github.com/LASER-Robotics/laser_usv_control_manager)), set `position: true` and keep all other fields set to `false`.

## External odometry

The active API publishes external odometry to `/<namespace>/fmu/in/vehicle_visual_odometry` as
`px4_msgs/msg/VehicleOdometry`. The input pose uses an ENU world frame and an FLU body frame.
By default the twist is expressed in the FLU child frame, as defined by
`nav_msgs/msg/Odometry`. The API converts the data to PX4's NED and FRD frames and uses the
measurement stamp in microseconds. An empty stamp uses the API clock at receipt.
On hardware, use `use_sim_time:=false`, keep the source and the DDS agent on synchronized
clocks, and align the source's world axes to ENU.

The Gazebo P3D plugin publishes its twist in the world frame. With the simulator running,
launch the API with the ground truth as its input and enable the corresponding twist conversion.

```bash
ros2 launch laser_usv_px4_api api.launch.py \
  external_odometry_topic:="/${NAMESPACE}/ground_truth/odom" \
  external_odometry_twist_in_world_frame:=true
```

To verify receipt on PX4, run `listener vehicle_visual_odometry` in the PX4 shell.
When PX4 SITL and ROS both use Gazebo's clock, set `UXRCE_DDS_SYNCT=0` on SITL so the
DDS client uses those timestamps directly. To fuse the received data, enable the desired
external odometry measurements with `EKF2_EV_CTRL`.
