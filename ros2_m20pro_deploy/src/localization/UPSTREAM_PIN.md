# Super-LIO Upstream Pin & M20 Pro Adaptation Notes

- **Upstream Repository**: https://github.com/Liansheng-Wang/Super-LIO
- **Branch**: `ros2`
- **Pinned Commit**: `f89f48dc7aea6cfa262f18e4d03b319e04e0dbd2`
- **License**: GPL-3.0 (see `LICENSE_SUPER_LIO`)
- **Packages Included**: `src/localization/basic`, `src/localization/super_lio`

## Minimal M20 Pro Portability Patches Applied
1. **Optional `livox_ros_driver2` & `glog` (`CMakeLists.txt`, `package.xml`, `logs.h`, `ROSWrapper.*`)**:
   - Replaced unused `pcl_ros` CMake dependency with `pcl_conversions` (actually included in `ROSWrapper.h`).
   - Made `livox_ros_driver2` optional (`HAVE_LIVOX_ROS_DRIVER2`) so M20 Pro (RoboSense RSAIRY) builds cleanly without Livox SDK.
   - Linked `TBB` explicitly and added a standard-stream `LOG(...)` fallback when `glog` is absent (full `glog` is used automatically when installed).
2. **Absolute `lio.map.save_map_dir` support (`ROSWrapper.cpp`, `super_lio.cpp`)**:
   - Paths starting with `/` are kept as persistent absolute paths (e.g. `/ws/data/maps`) instead of prepending source-tree `ROOT`, and directories are created automatically before saving.
3. **M20 RoboSense parser (`LID_TYPE::ROBOSENSE = 8`, `ds.h`, `ROSWrapper.cpp`, `super_lio.cpp`)**:
   - Matches `PointCloud2` fields by name (`x, y, z, intensity`, optional `timestamp`/`time`/`offset_time`/`t`).
   - Safely handles both RoboSense `XYZIRT` (including merged front+rear non-monotonic point timestamps) and pure `XYZI` (graceful `header.stamp` fallback with `offset_time=0.0`), plus `dt` guard in `Propagation_Undistort`.
4. **`/lio/robo/odom` velocity population (`ROSWrapper.cpp`)**:
   - Populates `twist.twist` and `child_frame_id="base_link"` on `/lio/robo/odom`.
5. **M20 Pro Configs & Launch Files**:
   - `super_lio/config/m20_mapping.yaml` & `m20_relocation.yaml`: identity `lidar_imu` (both `/LIDAR/POINTS` and `/IMU` are already in `base_link`), `blind=0.25`, `maxrange=60.0`, `lidar_type=8`.
   - `super_lio/launch/m20_mapping.launch.py` & `m20_relocation.launch.py`: parameterized launch files replacing upstream Livox-hardcoded `relocation.py`.

## M20 mapping startup

Merged returns use the body exclusion box in mapping and relocalization. M20 gravity initialization buffers up to four recent scans inside the stationary IMU interval. The next scan after `Map init done` uses normal propagation. No grade prior is applied.
