# LASER USV PX4 API

This API serves as the communication bridge between the autopilot hardware and the high/low-level control systems on the companion computer, managing time synchronization and reference frame conversions.

-   **Subscribed Topics:**
    - `/rahcm/actuator_motors`: Used to send normalized commands directly to USV's motors.
    - `/<namespace>/px4_api/external_odometry` (`nav_msgs/msg/Odometry`) accepts odometry from an external source.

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

## PX4 topics on hardware

Set `NAMESPACE` to the robot namespace and start the API with the system clock.
The hardware launch defaults to `/fmu/in/...` and `/fmu/out/...`.

```bash
ros2 launch laser_usv_px4_api api.launch.py use_sim_time:=false
```

Simulation defaults to `/<namespace>/fmu/...`. Set `px4_namespace` to override the PX4 DDS
namespace in either mode. The API's ROS topics and services use `NAMESPACE`.

## External odometry

Publish `nav_msgs/msg/Odometry` on `/<namespace>/px4_api/external_odometry`. The input pose
uses an ENU world frame and an FLU body frame. The API converts the data to NED and FRD
and publishes `px4_msgs/msg/VehicleOdometry` to `fmu/in/vehicle_visual_odometry` under the
configured PX4 DDS namespace. The API converts the measurement stamp to microseconds and
uses its clock at receipt for an empty stamp. On hardware, keep the source and the DDS
agent on synchronized clocks.

Set `external_odometry_topic` to select a different source. The API expects twist in the
FLU child frame by default. Set `external_odometry_twist_in_world_frame:=true` if the
source expresses twist in world ENU.

To verify receipt on PX4, run `listener vehicle_visual_odometry` in the PX4 shell.
When PX4 SITL and ROS both use Gazebo's clock, set `UXRCE_DDS_SYNCT=0` on SITL so the
DDS client uses those timestamps directly. To fuse the received data, enable the desired
external odometry measurements with `EKF2_EV_CTRL`.
