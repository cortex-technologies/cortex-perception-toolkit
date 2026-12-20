# Cortex Perception Toolkit

Cortex Perception is a desktop app for looking at robot recordings (ROS 2 bags), calibrating a camera, and calibrating a camera to a LiDAR with a printed board. For camera to LiDAR, you pick the board in the point cloud, check the plane fit, and decide which pairs to keep; the app does the maths. No ROS installation is needed.

[![Camera-LiDAR calibration demo: select the board, fit a plane, cut out stray points and keep the pair](docs/media/camera-lidar-demo.gif)](https://cortex-technologies.github.io/cortex-perception-toolkit/media/camera-lidar-demo.mp4)

Sped up; click for the full video.

## Status

Camera to LiDAR calibration is experimental. Check the result against separate recordings before you use it.

## Install and run

You need an Ubuntu desktop with OpenGL and `uv`.

```bash
git clone https://github.com/cortex-technologies/cortex-perception-toolkit.git
cd cortex-perception-toolkit
uv run cortex-perception
```

The first run installs the dependencies into `.venv`.

## Calibrate camera to LiDAR

1. Add recordings in the Bag viewer, then open the **Camera-LiDAR calibration** tile. Choose the Camera and LiDAR topics, click **Load intrinsics**, and set the target, **Plane fit**, and **Sheet width**.
2. Click **Sample bags** to make pairs, or **Browse timeline** and **Load pair**. Use **Open dataset** to resume a dataset.
3. Hold Shift and left-drag around the board in the point cloud. Drag again to refine the selection.
4. Press **Fit plane** (F). Red points should cover only the board. If a hand or clothing is included, hold Ctrl + Shift and left-drag around it to remove it from the selection and fit.
5. Click **Keep** (K) for a good pair, **Reject** (R), or **Reset** (U). Use **Clear** (C) to start the selection again.
6. Keep at least three pairs with clearly different board tilts, then click **Solve kept pairs**. Check pairs that disagree with the rest, reject bad ones, and solve again.
7. The result updates as you keep, reject, or reset pairs. Turn on **Show projection** to check the fitted board, LiDAR edges and paper edges on the camera image, or **Color points from camera** to colour the cloud. Check the result against separate recordings before you use it.

## Links

- [How camera-LiDAR calibration works](https://cortex-technologies.github.io/cortex-perception-toolkit/)
- [Usage guide](docs/usage.md)
- [Development guide](docs/development.md)

## License

Cortex Perception is free software under the GPL-3.0-or-later license. Copyright (C) 2026 Cortex Technologies.
