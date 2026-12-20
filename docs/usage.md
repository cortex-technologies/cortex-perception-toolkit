# Usage

Cortex Perception is a desktop app for inspecting ROS 2 recordings, calibrating camera intrinsics, and running experimental camera to LiDAR calibration. It reads recordings with the ROS-independent `rosbags` library. A ROS installation, ROS graph, bag playback, `/clock`, TF publishers and RViz are not needed.

Dependencies are installed into the repository-local `.venv` from `uv.lock`.

## Running

You need an Ubuntu desktop with an OpenGL-capable display driver, `uv`, and Python 3.12.

```bash
git clone https://github.com/cortex-technologies/cortex-perception-toolkit.git
cd cortex-perception-toolkit
uv run cortex-perception
```

The first run installs the dependencies. Open a project directly with:

```bash
uv run cortex-perception /path/to/project.cortex.json
```

Press Ctrl+C in the terminal to close the app. It saves and stops cleanly, or asks for a second Ctrl+C while calibration processing is running.

## Projects and recordings

1. Choose **File > New project** (Ctrl+N) and enter a name and location. Cortex Perception creates a new project folder containing the `.cortex.json` file and the `bags/`, `camera_calibration/`, `lidar_camera_calibration/`, `images/` and `pointclouds/` subfolders. It will not overwrite an existing folder. Standalone images and point clouds are reserved for future workflows.
2. The project home is the welcome page. It shows the project name, three workspace tiles and a recent project list. Select a recent row to reopen a project; rows whose project file no longer exists are disabled and marked missing. Use **File > Open recent** for the same list. **File > Close project** (Ctrl+W) saves the project and returns to the empty welcome page. Recent projects are stored in application settings and can be cleared without deleting projects.
3. The project files sidebar shows the actual project folder. Right-click an item or select it and press Delete to move it to Trash after confirmation. Deleting linked recording files also removes their project links. Use **View > Project files** to show or hide the sidebar, or the arrow at its bottom edge.
4. Choose the **Bag viewer** tile. The **Bag sequence** panel on the right manages recordings and playback order. The back button at the top left returns to the project home; the arrow at the bottom-right edge hides or shows the recording panel.
5. In Bag sequence, use **Add > Bag folder** for a rosbag2 directory or a folder containing MCAP files or rosbag2 directories, or **Add > MCAP files** for multiple individual files. Input files stay where they are: adding a recording links its existing path and does not copy it into `bags/`. Import shows progress and can be cancelled. Missing recordings stay in the project until you remove them or relink them with Add, so an unmounted drive can return.
6. Double-click a recording to seek to its start, or double-click a topic to select it. Drag a recording above or below another, or select it and use the up and down buttons. The minus button unlinks a recording from this project only; it does not delete the source. Recording rows show their playback order number.
7. Use the track and step buttons to navigate, or **Play** and the speed selector (0.25x, 0.5x, 1x) to browse. Space plays or pauses; Left and Right step by 0.1 seconds. Playback follows the project list order: recordings are concatenated on a virtual timeline, so gaps and overlaps between their original recording times are not shown as elapsed playback time. Original recording and header timestamps stay unchanged; header times are in the footer and record times are in its tooltip. Pairing is restricted to each individual recording, so a pair may be unavailable at a boundary. Timing is best-effort, not lossless real-time playback.
8. Drag left in the 3D view to rotate, drag the middle mouse button to pan, and use the wheel to zoom; double-click resets the camera. The camera image zooms with the wheel, pans with a left or middle-button drag, and returns to fit with a double-click. The cloud color selector offers Intensity, Height and Gray. The nearest camera image must fall within a 50 ms header difference. This difference is not proof of exposure or sweep synchronization.

Multiple projects may reference the same recordings: project files are independent and no bag files are edited. Project files use absolute recording paths, so the files must remain available at those paths. No source file is extracted or copied. Compressed `.tar.gz` archives are not directly supported; use previously extracted bag files.

The viewer supports `sensor_msgs/msg/CompressedImage`, `sensor_msgs/msg/Image` with the `bgr8`, `rgb8`, `mono8`, `bgra8` and `rgba8` encodings, and `sensor_msgs/msg/PointCloud2` with XYZ fields. Optional `intensity` supplies point colors, and optional `ring` is used to find board edges. Other sensor types and image encodings are reported or ignored.

## Resetting settings

A small reset button appears beside any setting you change. Click it to restore the default; its tooltip shows the value. Column and row defaults follow the selected target, and topic defaults in the calibration workspaces follow the topics chosen in the Bag viewer.

## Camera calibration

Add and order the desired recordings in the Bag viewer, then choose the **Camera calibration** tile. Settings live in the inspector on the right.

- **Target**: Select the target type, columns, rows, square size, and for ChArUco the marker size and dictionary. Checkerboard counts are inner corners; ChArUco counts are squares. Measure the printed size.
- **Dataset**: Select the image topic and sample rate, then use **Sample bags** to create a dataset from the ordered recordings, or **Open dataset** to resume one. Sampling a long sequence may take time and store many JPEG images. The image resolution must stay the same within a sequence.
- If calibration data already exists, sampling asks for confirmation and creates a separate dataset without replacing it. Datasets are saved under the project's `camera_calibration/` directory.

The frame list shows a colored dot for each decision. The two image views show the detected corners and the undistorted image from the latest calibration. Use **Keep** or **Reject**, or press K or R; Left and Right, or the step buttons, move between frames. Keep is disabled for frames where the target was not found. The line under the images summarizes the frame; the source path, record time and hint are in its tooltip. Decisions and sampled images are saved in that directory.

**Calibrate kept frames** uses all kept detected frames and reserves every fifth as a same-session holdout. It needs at least 10 kept detected views and saves `camera_intrinsics.yaml` (ROS `plumb_bob` format) and `calibration.json` inside the dataset. The comparison preview displays the most recently calculated intrinsics; calibrate again after changing decisions. The scores are provisional, and same-session holdout frames do not replace validation with an independent capture.

## Camera-LiDAR calibration

Camera to LiDAR calibration is experimental. Use the **Camera-LiDAR calibration** tile after adding the recorded chunks in the Bag viewer.

### Dataset and pairing

- **Camera** and **LiDAR**: Choose the image and point-cloud topics. These are fixed while a dataset is open.
- **Max skew**: Pairing uses the closest image header to the nearest cloud within this limit. Missing headers cannot be paired. Header proximity does not prove exposure and scan synchronization.
- **Sample rate**: Used when **Sample bags** creates a dataset of matched pair references. If the calibration folder already contains data, sampling asks for confirmation and creates a separate dataset. The original recordings remain in place and must be available in the project.
- **Open dataset** resumes a saved dataset. **Browse timeline** closes the dataset and picks pairs by time: choose a position on the track and click **Load pair**. In timeline mode the camera topic, LiDAR topic and skew limit can be edited.
- **Previous** and **Next** navigate sampled pairs using the pair filter: **All pairs**, **Not rejected** (default), **Unreviewed** or **Kept**. Dragging the track still reaches every pair. In timeline mode they step back or forward by 0.5 seconds.
- The status line shows how many pairs are kept, to review and rejected. The track colors each pair by its saved decision. Use the **Reviewed** list to revisit a review. Dataset reviews are stored in `reviews.json` inside each dataset; timeline reviews use `lidar_camera_calibration/reviews.json` under the project. Recording files are never modified.

### Target, intrinsics and camera view

Enter the printed target dimensions and dictionary. **Plane fit** sets how far a point may lie from the fitted board plane. **Sheet width** is the full width of the printed sheet or panel along the pattern columns; the pattern must be centered on it. Set **Sheet width** to 0 to ignore the edges.

Use **Load intrinsics** to load a ROS `plumb_bob` camera intrinsics YAML matching the image resolution. Use the reset button beside **Load intrinsics** to remove the loaded intrinsics from the session. When a dataset opens without loaded intrinsics, the most common saved intrinsics path is loaded automatically if that file still matches its saved hash. Intrinsics you already loaded are never replaced.

The camera image is straightened with the loaded intrinsics, while board corners are still found on the original image and converted into the rectified view. The outermost edge of the photo is cropped when it is straightened. Uncheck **Rectify image** to show the original image; detection and the saved calibration are unchanged either way. Zoom the camera image with the wheel, move it by dragging with the left or middle mouse button, and double-click to fit it again; the buttons at its top right do the same.

### Reviewing a pair

The bottom row shows the open pair's saved state: **Kept**, **Rejected** or **Unreviewed**. A saved note appears after the state in the status line and in the badge tooltip. The hint under the cloud starts with the next step and always shows the mouse controls.

- Hold Shift and drag with the left mouse button to draw a rectangle around the board in the LiDAR view. Rotate and repeat to refine; selected points appear blue.
- Hold Ctrl and Shift while dragging with the left mouse button to remove selected points inside the box from the selection and fitted plane, for example a hand or clothing. Removed points stay excluded until you clear the selection. A box with no selected points only updates the status line; removing the whole selection is refused with a warning to use Clear.
- Press **Fit plane** (F) to highlight inliers red and report the point count, error and size above the view. The size is measured as the sides of the minimum-area rectangle around the inliers on the plane. A selected point inside the **Plane fit** distance of the plane is an inlier.
- When a fitted plane is much larger than the printed target, the caption above the cloud turns amber and starts with "Larger than the board". Keeping such a pair or solving with one asks for confirmation first, since a wall or other background would spoil the calibration. The caption also turns amber and starts with "Not the board?" when the fitted plane and the board seen by the camera are at clearly different distances.
- When the board edges are found, the caption reports how many LiDAR rows crossed them, the edge points are shown in gold on the cloud, and the solve uses both the board planes and the side edges. A row that ends on a removed point is not used as an edge.

Verify the fit is the target, then use **Keep** or **Reject**; **Reset** marks the pair unreviewed. **Keep** is disabled when a kept pair is unchanged and becomes available again after a refit. If a plane was fitted, removing points refits it; if the refit fails, the removal is kept, the plane and edges are cleared, and a warning is shown. Keyboard shortcuts are F (fit), C (clear), K (keep), R (reject) and U (reset); a shortcut does nothing while its button is disabled.

### Live result and readout

The transform is recalculated whenever the kept pairs change: keeping a pair, rejecting or resetting a kept pair, keeping a pair again after a refit, and opening a dataset or timeline with reviews. Live updates use the same solver and checks as **Solve kept pairs**, but never open a dialog or write a file. Only **Solve kept pairs** writes `experimental_extrinsics.json`.

The **Transform** section shows a compact readout under the kept label:

- `3 kept · 3 views · 3 tilts` (for example) counts the kept pairs, their views and clearly different board tilts. Pairs with the same board normal within 8 degrees and board centre within 15 cm count as one view; duplicate views share weight so repeated copies pull as much as one pair. At least three clearly different tilts are needed.
- **This pair** shows the tilt, distance, sideways error and edge error in pixels for the selected pair, using the current unsaved fit. It says in the result or not in the result yet, and notes Same view as pair 12 when a fitted unkept pair falls in an existing view.
- **Last change** compares the new result with the previous live result: rotation change in degrees and movement of the point 2 m in front of the camera in millimetres.
- Without a result, the readout gives the reason, such as fewer than 3 kept pairs or how many clearly different tilts were found.
- When kept planes are larger than the board, the live result still includes them and shows a warning text. The **Solve kept pairs** button asks for confirmation before solving them.

The colour checkboxes keep their state while a result exists. When there is no result, **Color points from camera** and **Show projection** are unticked and disabled, with a tooltip explaining why. No error limits are validated yet, so the readout does not mark numbers as good or bad.

### Show projection

Tick **Show projection** in the camera view header to draw the result on the camera image. Fitted board points are small red dots; LiDAR edge points and fitted edge lines are gold; paper edges from the camera board pose are thin cyan lines. The overlay uses the displayed image's intrinsics and distortion, so it stays aligned with **Rectify image** on or off. Points behind the camera or outside the image are skipped. Zoom and pan are kept when the checkbox is toggled or the pair changes. If the pair has no fitted plane, the caption asks you to fit the board first.

### Solving and checking

Keep at least three pairs with clearly different board tilts and the same target, camera and LiDAR topics, intrinsics and sheet width. **Solve kept pairs** writes `experimental_extrinsics.json` in the open dataset, or in `lidar_camera_calibration/` for timeline reviews. It maps LiDAR coordinates into the camera optical frame with `p_camera_optical = rotation @ p_lidar + translation_m` and reports a normal condition number; a larger condition number indicates poorer orientation diversity.

After using **Solve kept pairs**, the app lists pairs that disagree with the rest. Check their selection, or reject them and solve again. Enable **Color points from camera** to colour the point cloud from the camera image as a visual check.

This calibration estimate is experimental: inspect individual fits and residuals, capture diverse independent validation data, and do not treat low training error or a plausible projection as proof of accuracy. RGB projection has no occlusion or motion compensation.

## Shortcuts

| Where | Action | Key |
| --- | --- | --- |
| Project | New project / Open project | Ctrl+N / Ctrl+O |
| Project | Save project / Close project / Exit | Ctrl+S / Ctrl+W / Ctrl+Q |
| Project files | Move selected item to Trash | Delete |
| Bag viewer | Play or pause | Space |
| Bag viewer | Step back / forward 0.1 s | Left / Right |
| Camera calibration | Keep / Reject | K / R |
| Camera calibration | Previous / next frame | Left / Right |
| Camera-LiDAR calibration | Select points in a box | Shift + left-drag |
| Camera-LiDAR calibration | Remove selected points in a box | Ctrl + Shift + left-drag |
| Camera-LiDAR calibration | Fit plane / Clear selection | F / C |
| Camera-LiDAR calibration | Keep / Reject / Reset | K / R / U |
| Camera-LiDAR calibration | Previous / next pair, or back / forward 0.5 s in timeline mode | Left / Right |

## Limits

- Supported messages are `sensor_msgs/msg/CompressedImage`, `sensor_msgs/msg/Image` (`bgr8`, `rgb8`, `mono8`, `bgra8`, `rgba8`) and `sensor_msgs/msg/PointCloud2` with XYZ fields. Optional `intensity` is used for colors and optional `ring` for board edges. Other sensor types and image encodings are reported or ignored.
- Compressed `.tar.gz` archives are not directly supported; extract them first.
- Project files use absolute recording paths and version 1. Multiple projects can reference the same recordings. No source file is extracted, copied or modified.
- Playback timing is best-effort, not lossless real-time playback. The nearest camera image must fall within a 50 ms header difference in the Bag viewer. Close header times do not prove that sensors were synchronized.
- Camera calibration holdout frames come from the same session and do not replace an independent capture.
- Camera-LiDAR calibration is experimental and has no accepted transform or ROS TF/URDF export. Only **Solve kept pairs** exports the solved transform as `experimental_extrinsics.json`; the live result in the panel is not saved automatically. RGB projection and Show projection have no occlusion or motion compensation.
- Standalone images and point clouds in the `images/` and `pointclouds/` project folders are reserved for future workflows.
