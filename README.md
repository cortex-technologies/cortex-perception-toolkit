# Cortex Perception Toolkit

**Cortex Perception** is a local desktop tool for inspecting robotics recordings and, in later stages, performing camera and LiDAR calibration. The toolkit supports bag inspection and camera intrinsic calibration. An experimental camera–LiDAR plane calibration and RGB point projection workspace is also available.

Tutorial: [How camera-LiDAR calibration works](https://cortex-technologies.github.io/cortex-perception-toolkit/)

## Requirements

- Ubuntu with an OpenGL-capable desktop and display driver.
- `uv` and Python 3.12; an OpenGL-capable desktop and display driver.
- No ROS installation or running ROS graph is required for offline bag inspection and calibration.

Python GUI and numerical packages are installed into the repository-local `.venv` using `uv.lock`. Bag reading and ROS-message deserialization use the ROS-independent `rosbags` library. The application does not require a ROS graph, bag playback, `/clock`, TF publishers or RViz for offline viewing.

## Start

```bash
git clone git@github.com:cortex-technologies/cortex-perception-toolkit.git
cd cortex-perception-toolkit
uv run cortex-perception
```

Press Ctrl+C in the terminal to close the app; it saves and stops cleanly, or asks for a second Ctrl+C while calibration processing is running.

On first run, `uv` installs the dependencies automatically.

## Projects and recordings

1. Choose **File → New project** and enter a name and location. Cortex Perception creates a new project folder containing the `.cortex.json` file and `bags/`, `camera_calibration/`, `lidar_camera_calibration/`, `images/` and `pointclouds/` subfolders. It will not overwrite an existing folder. Standalone images and point clouds are reserved for future workflows.
2. The project home is the welcome page. It shows the project name, three workspace tiles and a recent project list. Select a recent row to reopen a project; rows whose project file no longer exists are shown disabled and marked missing. Use **File → Open recent** for the same list. **File → Close project** (Ctrl+W) saves the project and returns to the empty welcome page. Recent projects are stored in application settings and can be cleared without deleting projects.
3. The project files sidebar shows the actual project folder. Right-click an item or select it and press Delete to move it to Trash after confirmation. Deleting linked recording files also removes their project links. Use **View → Project files** to show or hide the sidebar, or the arrow at its bottom edge.
4. Choose the **Bag viewer** tile. The **Bag sequence** panel on the right manages recordings and playback order. The back button at the top left returns to the project home; the arrow at the bottom-right edge hides or shows the recording panel.
5. In Bag sequence, use **Add → Bag folder** for a rosbag2 directory or folder containing MCAP files / rosbag2 directories; use **Add → MCAP files** for multiple individual files. Input files stay where they are: adding a recording links its existing path and does not automatically copy it into `bags/`. Import displays progress and can be cancelled. Missing recordings stay in the project until you remove them or relink them with Add, so an unmounted drive can return.
6. Double-click a recording to seek to its start, or double-click a topic to select it. Drag a recording above or below another, or select it and use the up and down buttons. The minus button unlinks a recording from this project only; it does not delete the source. Recording rows show their playback order number.
7. Use the track and the step buttons to navigate, or Play and the speed selector to browse. Space plays or pauses; Left and Right step by 0.1 seconds. Playback follows the project list order: recordings are concatenated on a virtual timeline, so gaps and overlaps between their original recording times are not represented as elapsed playback time. Original recording and header timestamps stay unchanged; header times are in the footer and the record times are in its tooltip. Pairing is restricted to each individual recording, so a pair may be unavailable at a boundary. Timing is best-effort, not lossless real-time playback.
8. Drag left in the 3D view to rotate, drag the middle mouse button to pan, and use the wheel to zoom; double-click resets the camera. The camera image zooms with the wheel, pans with a left or middle-button drag, and returns to fit with a double-click. The cloud color selector offers Intensity, Height and Gray. The nearest camera image must fall within a 50 ms header difference. This difference is not proof of exposure/sweep synchronization.

Multiple projects may reference exactly the same recordings: project files are independent and no bag files are edited. Current project files use absolute recording paths, so the files must remain available at those paths. No source file is extracted or copied. Compressed `.tar.gz` archives are not directly supported: use previously extracted bag files.

The viewer supports `sensor_msgs/msg/CompressedImage`, `sensor_msgs/msg/Image` with common 8-bit encodings, and `sensor_msgs/msg/PointCloud2` with XYZ fields. Other sensor types and image encodings will be reported or ignored. Point cloud colorization and pose transformations are future work.

You can open a project directly:

```bash
uv run cortex-perception /path/to/project.cortex.json
```

## Development

```bash
env -u WAYLAND_DISPLAY XDG_SESSION_TYPE=x11 QT_QPA_PLATFORM=xcb xvfb-run -a uv run --locked python -m unittest discover -s tests
```

The [architecture draft](docs/architecture-draft.md) describes the planned calibration work. No unvalidated extrinsic transform is included.

The tutorial lives in `site/` and is published from `main` by the [Pages workflow](.github/workflows/pages.yml). Preview it locally with `uv run python -m http.server --directory site`.

## Resetting settings

A small reset button appears beside any setting you change. Click it to restore the default; its tooltip shows the value. Column and row defaults follow the selected target, and topic defaults in the calibration workspaces follow the topics chosen in the Bag viewer.

## Camera calibration

Add and order the desired recordings in the Bag viewer, then choose the **Camera calibration** tile. Settings live in the inspector on the right. Select the image topic, target type and measured board dimensions; checkerboard dimensions are inner corners, while ChArUco dimensions are squares. Select the matching ChArUco dictionary and marker size. Use **Sample bags** to create a dataset from the ordered recordings at the chosen sample rate, or **Open dataset** to resume one. Sampling a long sequence may take time and store many JPEG images.

If calibration data already exists, sampling asks for confirmation and creates a separate dataset without replacing it. The frame list shows a colored dot for the decision; the two image views show the detected corners and the undistorted image from the latest calibration. Use **Keep** or **Reject**, or press K or R; Left and Right, or the step buttons, move between frames. Keep is disabled for frames where the target was not found. The line under the images summarizes the frame; the source path, record time and hint are in its tooltip. Decisions and sampled images are saved under the project's `camera_calibration/` directory. **Calibrate kept frames** uses all kept detected frames, reserving every fifth as a same-session holdout, and saves `camera_intrinsics.yaml` (ROS format) and `calibration.json` inside the dataset. The comparison preview displays the most recently calculated intrinsics; recalculate after changing decisions. The scores are provisional, and same-session holdout frames do not replace validation with an independent capture.

## Experimental camera-LiDAR calibration

Add the recorded chunks in the Bag viewer, then choose the **Camera-LiDAR calibration** tile. Choose camera and point-cloud topics, load a ROS `plumb_bob` camera intrinsics YAML matching the image resolution, and enter the printed target dimensions and dictionary. Use **Sample bags** to create a dataset of matched pair references, or **Open dataset** to resume one. If the calibration folder already contains data, sampling asks for confirmation and creates a separate dataset. The original recordings remain in place and must be available in the project. Previous and next navigate the sampled pairs using the pair filter: **All pairs**, **Not rejected** (default), **Unreviewed** or **Kept**. Dragging the track still reaches every pair. The status line also shows how many pairs are kept, to review and rejected. When a dataset opens without loaded intrinsics, the most common saved intrinsics path is loaded automatically if that file still matches its saved hash; intrinsics you already loaded are never replaced. Choose **Browse timeline** to close the dataset and pick pairs by time. In timeline mode choose a position on the track and **Load pair**; pairing uses the closest image header to the nearest cloud within the displayed maximum skew. Missing headers cannot be paired. Header proximity does not prove exposure and scan synchronization. Use the reset button beside **Load intrinsics** to remove the loaded intrinsics from the session.

The bottom row shows the open pair's saved state: **Kept**, **Rejected** or **Unreviewed**. A saved note appears after the state in the status line and in the badge tooltip. The hint under the cloud starts with the next step and always shows the mouse controls. Hold Shift and drag with the left mouse button to draw a rectangle around the board in the LiDAR view. Rotate and repeat to refine; selected points appear blue. Hold Ctrl and Shift while dragging with the left mouse button to remove selected points inside the box from the selection and fitted plane, for example a hand or clothing. Removed points stay excluded until you clear the selection. **Fit plane** highlights inliers red and reports the point count, error and size above the view. Verify the fit is the target, then **Keep** or **Reject**; **Reset** marks the pair unreviewed. **Keep** is disabled when a kept pair is unchanged and becomes available again after a refit. Keyboard shortcuts are F (fit), C (clear), K (keep), R (reject) and U (reset), and a shortcut does nothing while its button is disabled. **Plane fit** in the inspector sets how far a point may lie from the plane. The track colors each pair by its saved decision. Use the **Reviewed** list to revisit a review. Dataset reviews are stored in `reviews.json` inside each dataset; timeline reviews use `lidar_camera_calibration/reviews.json` under the project; recording files are never modified.

The camera image is straightened with the loaded intrinsics, while board corners are still found on the original image and converted into the rectified view. The outermost edge of the photo is cropped when it is straightened. Uncheck **Rectify image** to show the original image; detection and the saved calibration are unchanged either way. Zoom the camera image with the wheel, move it by dragging with the left or middle mouse button, and double-click to fit it again; the buttons at its top right do the same.

When a fitted plane is much larger than the printed target, the caption above the cloud turns amber and starts with "Larger than the board". Keeping such a pair or solving with one asks for confirmation first, since a wall or other background would spoil the calibration. **Sheet width** is the full width of the printed sheet or panel along the pattern columns; the pattern must be centered on it. When the board edges are found, the caption reports how many LiDAR rows crossed them, the edge points are shown in gold on the cloud, and the solve uses both the board planes and the side edges. Set **Sheet width** to 0 to ignore the edges. The caption also turns amber and starts with "Not the board?" when the fitted plane and the board seen by the camera are at clearly different distances. After solving, the app lists pairs that disagree with the rest; check or reject them and solve again. Keep at least three substantially different board orientations with the same target, topics, intrinsics and sheet width. **Solve kept pairs** writes `experimental_extrinsics.json`, mapping LiDAR coordinates into the camera optical frame, and reports a normal condition number (larger indicates poorer orientation diversity). Enable **Color points from camera** for a visual check. This calibration estimate is experimental: inspect individual fits and residuals, capture diverse independent validation data, and do not treat low training error or a plausible projection as proof of accuracy. RGB projection has no occlusion or motion compensation.

## License

Copyright (C) 2026 Cortex Technologies.

Cortex Perception is free software under the [GNU General Public License](LICENSE), version 3 or any later version. You may use it for any purpose, including commercially. If you distribute it or a modified version of it, you must give the recipients the source code under the same license. It comes with no warranty.
