# Ignition Gazebo point cloud converter

VGD simulation enables `mid360` in `config/simulation/nav2_params.yaml`. The default converter mode for other launches still publishes Velodyne-compatible PointCloud2.

## MID360 approximation

The implementation follows the dense GPU depth image and time-varying ray selection approach described in [WUST-RM/wust_nav_sim](https://github.com/WUST-RM/wust_nav_sim/blob/bf796743b0cdff82dace0a7a713b12de833e13a9/src/cs_robot_description/src/sim_livox.cpp). The VGD pattern is an approximation with four simulated channels. It does not use a calibrated Livox firing table.

* The ROS bridge exposes the organized 1875 × 128 depth image on `livox/lidar` in the robot namespace. It has 0…360 degree azimuth and −7…52 degree elevation. It is an intermediate image, unsuitable for evaluating the final scan density.
* The converter selects measured XYZ samples on a continuous rosette, rejecting duplicate pixels within each slice and invalid ranges. The nominal budget is 200000 candidate rays per simulated second, capped at 5000 per 25 ms in the simulation profile. Missing returns and duplicate pixels reduce the valid count.
* The 80 Hz sensor normally supplies two depth snapshots per 40 Hz packet (standalone defaults are eight at 10 Hz). Full packets publish immediately after the last slice. Partial packets wait for the next window. Every point in a slice shares its measured timestamp. Packet timebase is the first slice timestamp in ns. Point offsets are measured differences in ns. A backwards clock jump or a gap over one packet period discards a partial packet.
* Point-LIO consumes `livox/mid360` as livox_ros_driver2/msg/CustomMsg with lidar_type 1 and four lines. Visualize `registered_scan` for the processed cloud. Keep the sensor update rate equal to frame_rate × slices_per_frame.

The denser GPU depth stream increases rendering and ROS bridge load. Simulated time and wall time can differ substantially.

## Simulation profile

[Livox MID-360 specifications](https://www.livoxtech.com/cn/mid-360/specs) give two range benchmarks at 100 klx. The GPU depth image extends to 70 m. Set `scene_reflectivity_pct` to 80 for 70 m (default) or 10 for 40 m. This is a uniform scene assumption. The reported reflectivity is a synthetic label. The sensor minimum range is 0.1 m. Point-LIO separately excludes the nearest 0.5 m for self filtering.

The ROS converter adds independent Gaussian errors once. The simulation sets radial sigma to 1.5 cm at 0.2 m (`range_sigma_near`) and 1 cm at 10 m (`range_sigma_far`). Both parameters use meters. Standalone defaults are 3 cm and 2 cm respectively, with linear interpolation in between and constant values outside. Angular jitter is 0.05 degrees per axis, apart from the underlying pixel quantization. `noise_seed` defaults to 360. This model does not reproduce a calibrated optical response, material-dependent dropout, exact firing times or ambient interference.
