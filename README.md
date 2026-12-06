# norlab_icp_mapper_ros
A bridge between norlab_icp_mapper and ROS.

## lio-bench branch
Built for the LIO Bench's offline Stretch-ICP Method. Differences from `continuous_trajectory`:
- Each scan is processed as it arrives, its end being its last point's time (upstream waits for the next scan's header). Per-point time is the float64 absolute `timestamp` field; the cloud's x, y, z must be float32 and its optional intensity any numeric type.
- The robot frame is the IMU's: `imu_to_lidar` is the only extrinsic and there is no TF, no libpointmatcher_ros and no map, load or save service.
- Each scan is answered on `icp_odom` (the IMU frame's pose at the scan's last point) and `registered_scan` (the filtered scan deskewed into the map frame), both stamped at the scan's last point.
- `end_in` (std_msgs/Empty) shuts the node down.

## Dependencies
This branch of norlab_icp_mapper_ros requires gtsam to function. In order to install this dependency, follow these steps:
```bash
cd ~/repos
git clone git@github.com:borglab/gtsam.git
cd gtsam
mkdir build
cd build
cmake -DGTSAM_USE_SYSTEM_EIGEN=ON ..
make -j 6
sudo make install
```

## Node Parameters
|               Name                |                                                 Description                                                 |         Possible values          |                       Default Value                        |
|:---------------------------------:|:-----------------------------------------------------------------------------------------------------------:|:--------------------------------:|:----------------------------------------------------------:|
|            robot_frame            |                                        Frame centered on the robot.                                         |            Any string            |                        "base_link"                         |
|       initial_map_file_name       |                           Path of the file from which the initial map is loaded.                            |          Any file path           |                             ""                             |
|        initial_robot_pose         | Transformation matrix in homogeneous coordinates describing the initial pose of the robot in the map frame. |  Any matrix of dimension 3 or 4  | "[[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]]" |
|            icp_config             |                         Path of the file containing the libpointmatcher icp config.                         |          Any file path           |                             ""                             |
|       input_filters_config        |                    Path of the file containing the filters applied to the sensor points.                    |          Any file path           |                             ""                             |
|      map_post_filters_config      |                Path of the file containing the filters applied to the map after the update.                 |          Any file path           |                             ""                             |
|       map_update_condition        |                                          Condition for map update.                                          | {"overlap", "delay", "distance"} |                         "overlap"                          |
|        map_update_overlap         |                    Overlap between sensor and map points under which the map is updated.                    |              [0, 1]              |                            0.9                             |
|         map_update_delay          |                   Delay since last map update over which the map is updated (in seconds).                   |              [0, ∞)              |                            1.0                             |
|        map_update_distance        |             Euclidean distance from last map update over which the map is updated (in meters).              |              [0, ∞)              |                            0.5                             |
|         map_publish_rate          |      Rate at which the map is published (in Hertz). It can be slower depending on the map update rate.      |              (0, ∞)              |                            10.0                            |
|        map_tf_publish_rate        |                              Rate at which the map tf is published (in Hertz).                              |              (0, ∞)              |                            10.0                            |
|           max_idle_time           |                       Delay to wait being idle before shutting down ROS (in seconds).                       |              [0, ∞)              |                            10.0                            |
|        min_dist_new_point         |        Distance from current map points under which a new point is not added to the map (in meters).        |              [0, ∞)              |                            0.03                            |
|         sensor_max_range          |                             Maximum reading distance of the laser (in meters).                              |              [0, ∞)              |                            80.0                            |
|           prior_dynamic           |                                A priori probability of points being dynamic.                                |              [0, 1]              |                            0.6                             |
|         threshold_dynamic         |                       Probability at which a point is considered permanently dynamic.                       |              [0, 1]              |                            0.9                             |
|          beam_half_angle          |                     Half angle of the cones formed by the sensor laser beams (in rad).                      |             [0, π/2]             |                            0.01                            |
|             epsilon_a             |                                 Error proportional to the sensor distance.                                  |              [0, ∞)              |                            0.01                            |
|             epsilon_d             |                                Fix error on the sensor distance (in meters).                                |              [0, ∞)              |                            0.01                            |
|               alpha               |                       Probability of staying static given that the point was static.                        |              [0, 1]              |                            0.8                             |
|               beta                |                      Probability of staying dynamic given that the point was dynamic.                       |              [0, 1]              |                            0.99                            |
|               is_3D               |                       true when a 3D sensor is used, false when a 2D sensor is used.                        |          {true, false}           |                            true                            |
|       compute_prob_dynamic        |          true when computation of probability of points being dynamic is wanted, false otherwise.           |          {true, false}           |                           false                            |
|            is_mapping             |                  true when map updates are wanted, false when only localization is wanted.                  |          {true, false}           |                            true                            |
|   save_map_cells_on_hard_drive    |      true when map cell storage on hard drive is wanted, false when map cell storage in RAM is wanted.      |          {true, false}           |                            true                            |
| publish_tfs_between_registrations |      When false, the map tf is published only after registration. Otherwise with map_tf_publish_rate.       |          {true, false}           |                            true                            |
|           imu_to_lidar            |         Transformation matrix in homogeneous coordinates to convert from imu to lidar coordinates.          |    Any matrix of dimension 4     | "[[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]]" |


## Node Topics
|      Name       |                                    Description                                    |
| :-------------: | :-------------------------------------------------------------------------------: |
|     imu_in      |                     Topic from which the IMU messages are retrieved.               |
|    points_in    |                    Topic from which the input points are retrieved.                |
|     end_in      |                       Topic on which the node is told to shut down.                |
|    icp_odom     |            Topic in which the IMU frame's pose at each scan's last point is published.    |
| registered_scan | Topic in which each filtered scan, deskewed into the map frame, is published. |


