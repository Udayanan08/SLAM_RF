# Rover pose graph (ROS 2 Humble, GTSAM iSAM2, C++)

| Package | Runs on | Contents |
|---|---|---|
| `rover_pose_graph` | Jetson | pose graph node, config, VO launch, simulator |
| `rover_pose_graph_viz` | remote computer | RViz launch and layout, no GTSAM needed |

## 1. Build

Jetson:

    cd ~/ros2_ws/src        # copy both packages here
    sudo apt install ros-humble-gtsam ros-humble-rtabmap-odom ros-humble-realsense2-camera
    cd .. && colcon build --packages-select rover_pose_graph && source install/setup.bash

Remote computer:

    colcon build --packages-select rover_pose_graph_viz && source install/setup.bash

## 2. Try it without the rover

Use a ROS_DOMAIN_ID that the rover does not use.

    ros2 launch rover_pose_graph pose_graph.launch.py
    ros2 run rover_pose_graph sim_rover.py --ros-args -p duration:=100.0
    ros2 launch rover_pose_graph_viz view.launch.py

The simulator prints wheel and pose graph errors when it finishes. Restart the node between runs.

## 3. Check these on the rover first

    ros2 topic type /r1a001/wheel_odom          # must be nav_msgs/msg/Odometry
    ros2 topic echo --once /r1a001/wheel_odom   # stamp close to `date +%s`? child_frame_id?
    ros2 topic echo --once /imu/data            # quaternion filled in? frame_id?
    ros2 run tf2_ros tf2_echo odom base_link    # exists, published by the EKF only
    ros2 run tf2_ros tf2_echo base_link <imu frame_id>
    ros2 run tf2_ros tf2_echo map odom          # must NOT exist yet

- Wrong stamps from the wheel controller: set `wheel_odom.stamp_on_arrival: true`.
- Empty IMU quaternion: set `imu.use: "gyro"` and keep the rover still for 2 s at start.
- Another base frame, e.g. `base_footprint`: change `base_frame`, and `base_frame:=` for the VO.

## 4. Run on the rover

    ros2 launch rover_pose_graph vo.launch.py camera_tf:=true x:=0.20 z:=0.25   # measured mounting
    ros2 launch rover_pose_graph pose_graph.launch.py

Leave `camera_tf` out if robot_description already contains `camera_link`. Add `camera:=false` if
the RealSense driver is already running. Do not run a second node that publishes `map -> odom`
(rtabmap SLAM, slam_toolbox, AMCL) with `publish_tf: true` here.

Remote computer, same network and same ROS_DOMAIN_ID (and RMW) as the rover:

    ros2 launch rover_pose_graph_viz view.launch.py

## 5. Configuration

Everything is in `config/pose_graph.yaml`. Own copy: `pose_graph.launch.py config:=/path/my.yaml`.

- `mode: "2d"` or `"3d"` is the only switch between flat ground and full 6-DoF.
- Each measurement is a named block with `enabled`, `type`, `topic` and noise. To add one, add its
  name to `sources` and write a block. No C++ change is needed for the four types.
- Do not enable `filtered_odom` together with `wheel_odom` and `imu`: it already contains them.

For RF later: publish PoseWithCovarianceStamped in the `map` frame on `/rf/position`, then set
`rf_position.enabled: true`, `init_source: "rf_position"`, `prior_trans_sigma: 1.0` and
`prior_rot_sigma: 3.0`. Heading is then found from motion, so set `initial_pose` yaw roughly if you can.
Raw ranges or angles (TOA, AOA) need a new factor.

## 6. Outputs

| Topic | Type | Meaning |
|---|---|---|
| `/pose_graph/nodes` | PoseArray | all optimised nodes |
| `/pose_graph/path` | Path | the same nodes, with their time stamps |
| `/pose_graph/markers` | MarkerArray | nodes, edges coloured per source, absolute fixes; red = gap |
| `/pose_graph/odometry` | Odometry | newest node with covariance |
| TF `map -> odom` | | correction on top of the EKF |

## 7. How it works

A node is created every 0.25 m or 0.2 rad. Each odometry source adds its own between-factor
between consecutive nodes, the IMU adds a relative rotation (and tilt in 3D), and absolute sources
add a pose or position factor. Late data is matched by time stamp. If the first odometry stops, the
next one takes over. If all are lost, a loose gap edge keeps the graph connected.

With wheel, VO and IMU only, the graph has no loop closures: drift is reduced, not removed. It
becomes bounded once an absolute source is enabled.
