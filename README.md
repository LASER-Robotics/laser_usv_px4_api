# LASER USV PX4 API

This API serves as the communication bridge between the autopilot hardware and the high/low-level control systems on the companion computer, managing time synchronization and reference frame conversions.

-   **Subscribed Topics:**
    - `/rahcm/actuator_motors`: Used to send normalized commands directly to USV's motors.
    - `/<namespace>/external_odometry` (`nav_msgs/msg/Odometry`) accepts odometry from an external source. The simulation launch defaults to `/<namespace>/ground_truth/odom`.

-   **Published Topics:**
    - `/imu`: Publishes filtered data from the autopilot's internal IMU (Inertial Measurement Unit).
    - `/odometry`: Publishes the estimated state of the USV, including its position, orientation, and velocities.

-   **Services:**
    - `/arm`: Service to arm the USV's motors. 
    - `/disarm`: Service to disarm the USV's motors. 

-   The Offboard mode configuration can be set in `api.yaml`:
```
offboard: 
    position: true              # behavior tree and control manager
    velocity: false
    acceleration: false
    attitude: false
    thrust_and_torque: false
    body_rate: false
    direct_actuator: false      # enable for teleop with position disabled
```
The default configuration accepts position setpoints from the behavior tree and Control Manager
in Offboard. Enable one control level at a time. For teleoperation with
`laser_usv_teleop`, launch the API with an `api_file` that sets `position: false` and
`direct_actuator: true`.

## External odometry

The active API publishes external odometry to `/<namespace>/fmu/in/vehicle_visual_odometry` as
`px4_msgs/msg/VehicleOdometry`. The input pose uses an ENU world frame and an FLU body frame.
Standard `nav_msgs/msg/Odometry` sources express twist in the FLU child frame. The Gazebo
ground truth expresses twist in the ENU world frame, which the launch selects automatically
for that topic. The API converts the data to PX4's NED and FRD frames and uses the measurement
stamp in microseconds. An empty stamp uses the API clock at receipt.
On hardware, use `use_sim_time:=false`, keep the source and the DDS agent on synchronized
clocks, and align the source's world axes to ENU.

With `use_sim_time:=true` (the launch default), the API reads `/<namespace>/ground_truth/odom`.
With `use_sim_time:=false`, it reads `/<namespace>/external_odometry`. Set
`external_odometry_topic` to use a different source and
`external_odometry_twist_in_world_frame:=true` if that source expresses twist in world axes.

```bash
ros2 launch laser_usv_px4_api api.launch.py
```

To verify receipt on PX4, run `listener vehicle_visual_odometry` in the PX4 shell.
When PX4 SITL and ROS both use Gazebo's clock, set `UXRCE_DDS_SYNCT=0` on SITL so the
DDS client uses those timestamps directly. To fuse the received data, enable the desired
external odometry measurements with `EKF2_EV_CTRL`.
