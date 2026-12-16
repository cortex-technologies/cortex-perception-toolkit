# Cortex Perception Toolkit

**Cortex Perception** is a local desktop tool for inspecting robotics recordings and, in later stages, performing camera and LiDAR calibration. The toolkit supports bag inspection and camera intrinsic calibration. An experimental camera–LiDAR plane calibration and RGB point projection workspace is also available.

## Requirements

- Ubuntu with an OpenGL-capable desktop and display driver.
- `uv` and Python 3.12; an OpenGL-capable desktop and display driver.
- No ROS installation or running ROS graph is required for offline bag inspection and calibration.

Python GUI and numerical packages are installed into the repository-local `.venv` using `uv.lock`. Bag reading and ROS-message deserialization use the ROS-independent `rosbags` library. The application does not require a ROS graph, bag playback, `/clock`, TF publishers or RViz for offline viewing.

## Start

```bash
cd /media/abrar/AbrarSSD/cortex-perception-toolkit
uv run cortex-perception
```

The repo is on the external SSD, which must be mounted. On first run, `uv` installs the dependencies automatically.

## Projects and recordings

1. Choose **File → New Project** and enter a name and location. Cortex Perception creates a new project folder containing the `.cortex.json` file and `bags/`, `camera_calibration/`, `images/` and `pointclouds/` subfolders. It will not overwrite an existing folder. Standalone images and point clouds are reserved for future workflows.
2. The project home displays the actual project files in a file explorer. Right-click an item or select it and press Delete to move it to Trash after confirmation. Deleting linked recording files also removes their project links. Use **File → Open Project** or **File → Open Recent** to return later. Recent projects are stored in application settings and can be cleared without deleting projects. Existing project files can be opened in place without creating or moving folders.
3. Choose **Bag Viewer** on the project home. The **Bag Sequence** panel on the right manages recordings and playback order. Use the arrows at the bottom edges to hide or show either side panel. The project files panel hides automatically when opening the viewer; it can also be restored through **View → Project Files**. Return to the home screen with **← Project** or **View → Project Home**.
4. In Bag Sequence, use **+ Add → Bag folder** for a rosbag2 directory or folder containing MCAP files / rosbag2 directories; use **+ Add → MCAP files** for multiple individual files. Input files stay where they are: adding a bag links its existing path and does not automatically copy it into `bags/`. Import displays progress and can be cancelled.
5. Double-click a recording to seek to its start, or double-click a topic to select it. Drag a recording above or below another, or select it and use ↑ / ↓. Remove unlinks a recording from this project only; it does not delete the source. Camera and LiDAR topics are also selectable in dropdowns.
6. Use the slider and 0.1-second buttons to navigate, or **Play** and the speed selector to browse. Playback follows the project list order: recordings are concatenated on a virtual timeline, so gaps and overlaps between their original recording times are not represented as elapsed playback time. Original recording and header timestamps stay unchanged and remain visible. Pairing is restricted to each individual recording, so a pair may be unavailable at a boundary. Timing is best-effort, not lossless real-time playback.
7. Drag left in the 3D view to rotate, drag the middle mouse button to pan, and use the wheel to zoom. The cloud is rendered in its recorded frame, colored by normalized intensity when available; X is red, Y green and Z blue. The nearest camera image must fall within a 50 ms header difference. This difference is not proof of exposure/sweep synchronization.

Multiple projects may reference exactly the same recordings: project files are independent and no bag files are edited. Current project files use absolute recording paths, so the files must remain available at those paths. No source file is extracted or copied. Compressed `.tar.gz` archives are not directly supported: use previously extracted bag files.

The viewer supports `sensor_msgs/msg/CompressedImage`, `sensor_msgs/msg/Image` with common 8-bit encodings, and `sensor_msgs/msg/PointCloud2` with XYZ fields. Other sensor types and image encodings will be reported or ignored. Point cloud colorization and pose transformations are future work.

You can open a project directly:

```bash
uv run cortex-perception /path/to/project.cortex.json
```

## Development

```bash
uv run --locked python -m unittest discover -s tests
```

The [architecture draft](docs/architecture-draft.md) describes the planned calibration work. No unvalidated extrinsic transform is included.

## Camera calibration

Add and order the desired recordings in Bag Viewer, then choose **Camera Calibration** on the project home. Select the image topic, target type and measured board dimensions; checkerboard dimensions are inner corners, while ChArUco dimensions are squares. Select the matching ChArUco dictionary and marker size. Sampling defaults to two images per second across the ordered bag sequence. Sampling a long sequence may take time and store many JPEG images.

If calibration data already exists, sampling asks for confirmation and creates a separate dataset without replacing it. Review each detection and use Keep or Reject; the source bag is never changed. Decisions and sampled images are saved under the project's `camera_calibration/` directory. Open a dataset later with **Open dataset**. Calibration uses all kept detected frames, reserving every fifth as a same-session holdout, and saves `camera_intrinsics.yaml` (ROS format) and `calibration.json` inside the dataset. The comparison preview displays the most recently calculated intrinsics; recalculate after changing decisions. The scores are provisional, and same-session holdout frames do not replace validation with an independent capture.

## Experimental camera–LiDAR calibration

Add the recorded chunks in Bag Viewer, then open **Camera–LiDAR Calibration** from project home. Choose camera and point-cloud topics, load a ROS `plumb_bob` camera intrinsics YAML matching the image resolution, and enter the printed target dimensions and dictionary. Use **Sample project bags** to create a dataset of matched pair references, or **Open dataset** to resume one. If the calibration folder already contains data, sampling asks for confirmation and creates a separate dataset. The original bags remain in place and must be available in the project. Previous/next navigate the sampled pairs; choose **Manual timeline** to browse the sequence directly. Choose a position on the timeline and **Load pair**; pairing uses the closest image header to the nearest cloud within the displayed maximum skew. Missing headers cannot be paired. Header proximity does not prove exposure and scan synchronization.

Shift-drag a rectangle around the board in the LiDAR view. Rotate and repeat to refine; selected points appear blue. **Fit selected plane** highlights inliers red and reports their extent and residual. Verify the fit is the target, then **Keep**; **Reject** and **Unkeep** save non-destructive decisions. Use **Saved reviews** to revisit them. Dataset reviews are stored in `reviews.json` inside each dataset; manual timeline reviews use `lidar_camera_calibration/reviews.json` under the project; bag files are never modified.

Keep at least three substantially different board orientations with the same target, topics and intrinsics. **Solve kept pairs** writes `experimental_extrinsics.json`, mapping LiDAR coordinates into the camera optical frame, and reports a normal condition number (larger indicates poorer orientation diversity). Enable **RGB projection** for a visual check. This plane-only estimate is experimental: inspect individual fits and residuals, capture diverse independent validation data, and do not treat low training error or a plausible projection as proof of accuracy. RGB projection has no occlusion or motion compensation.
