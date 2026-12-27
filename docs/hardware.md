# Hardware implementation notes

## Serial manipulation

The OpenMANIPULATOR-X ROS 1 packages and pinned ROBOTIS dependencies retain their original names and layout at the root of this source tree. The original `CMakeLists.txt` symlink is preserved. The serial ILC experiment scripts now live under `experiments/cutting/open_manipulator/`. Historical filenames and corresponding blob hashes are in `source_manifest.csv`.

The gravity compensation and impedance control package (`advanced_robotics_control`) is imported as complementary robot-control infrastructure, not as a claim that every controller was used in the final cutting experiment. The KUKA script is an earlier prototype.

## Two-finger grasping

The `grasp` catkin package is imported from Shreyas's Robot-Grasping repository. It includes:

- `scripts/main_node.py`: historical object-level ILC implementation.
- `scripts/transfer_v1.py`, `transfer_v2.py`, `transfer_v3.py`, `transfer_origin.py`: historical transfer variants.
- `scripts/scale_and_rotate.py`: standalone force/trajectory transformation example.
- `scripts/main_ekf.py`: historical sensor-fusion/control implementation.
- `scripts/aruco_pub.py`: camera-based perception.
- `src/`: Dynamixel motor interfaces and SDK source.

ROS package names and the main node filenames referenced by the original CMake/launch files have been preserved. Some historical launch files reference scripts that are not present in the source snapshot; this cleanup does not fabricate replacements. Several transfer scripts reference original CSV files using historical absolute paths. These data/files and hardware-specific settings must be recovered or supplied before reproducing the original hardware runs.

## Before running

- Review the ROS distribution, catkin build dependencies and any overlapping controller plugin names.
- Confirm the actual motor interfaces, robot configuration, calibration and safety limits.
- Review historical output paths and required input CSVs.
- Run static/ROS checks and dry runs before live hardware execution. No hardware experiment was run for this reorganization.
