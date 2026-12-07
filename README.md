# Cortex Perception Toolkit

**Cortex Perception** is a local desktop tool for inspecting robotics recordings and, in later stages, performing camera and LiDAR calibration. This first slice is a bag viewer. Calibration, review, RGB colorization and exports are not implemented in this repository yet.

## Requirements

- Ubuntu with ROS 2 Jazzy and the rosbag2 MCAP storage plugin.
- `uv` and Python 3.12; an OpenGL-capable desktop and display driver.
- ROS 2 message packages for the topics being viewed (`sensor_msgs`, `rclpy`, `rosbag2_py`).

Python GUI and numerical packages are installed into the repository-local `.venv` using `uv.lock`. ROS packages and the MCAP storage plugin come from the sourced ROS installation. The application does not require a ROS graph, bag playback, `/clock`, TF publishers or RViz for offline viewing.

## Start

```bash
cd /media/abrar/AbrarSSD/cortex-perception-toolkit
source /opt/ros/jazzy/setup.zsh
UV_LINK_MODE=copy uv sync --locked
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 uv run --locked cortex-perception
```

The repo is on the external SSD, which must be mounted. `UV_LINK_MODE=copy` avoids cross-filesystem hardlink warnings.

## Projects and recordings

1. Choose **File → New Project** and select a `.cortex.json` path. The project file stores a name, bag locations, topics and timeline position. Use **File → Open Project** to return later.
2. Choose **File → Add Bag Directory** for a rosbag2 directory containing `metadata.yaml`, or **File → Add MCAP Files** to select one or more individual `.mcap` files. Add more bags to build a chronological sequence. Input files stay where they are.
3. Use the expandable **Project Explorer** to inspect recordings and topics; double-click a recording to seek to its start, or double-click a topic to select it. Select camera and point-cloud topics using the dropdowns as well. The viewer seeks in the recorded files and shows a nearby LiDAR scan and the image with the nearest header timestamp within 50 ms. If no suitable match is found, the image panel says so. The displayed header-time difference is not proof of exposure/sweep synchronization.
4. Use the slider and 0.1-second buttons to navigate, or **Play** and the speed selector to browse. Gaps are shown as gaps; overlapping files are flagged. Timing is best-effort, not lossless real-time playback.
5. Drag left in the 3D view to rotate, drag the middle mouse button to pan, and use the wheel to zoom. The cloud is rendered in its recorded frame, colored by normalized intensity when available; X is red, Y green and Z blue.

Multiple projects may reference exactly the same recordings: project files are independent and no bag files are edited. Current project files use absolute recording paths, so the files must remain available at those paths. No source file is extracted or copied. Compressed `.tar.gz` archives are not directly supported: use previously extracted bag files.

The viewer supports `sensor_msgs/msg/CompressedImage`, `sensor_msgs/msg/Image` with common 8-bit encodings, and `sensor_msgs/msg/PointCloud2` with XYZ fields. Other sensor types and image encodings will be reported or ignored. Point cloud colorization and pose transformations are future work.

You can open a project directly:

```bash
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 uv run --locked cortex-perception /path/to/project.cortex.json
```

## Development

```bash
source /opt/ros/jazzy/setup.zsh
uv run --locked python -m unittest discover -s tests
```

The [architecture draft](docs/architecture-draft.md) describes the planned calibration work. No unvalidated extrinsic transform is included.
