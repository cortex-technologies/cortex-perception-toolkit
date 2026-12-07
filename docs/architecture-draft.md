# Cortex Perception Toolkit — architecture draft

Status: proposed architecture for discussion; no calibration implementation is validated by this document.

## Intent

A desktop application named **Cortex Perception** for direct inspection of recorded ROS 2 sensor data, camera intrinsic calibration, and camera–LiDAR extrinsic calibration. The repository is `cortex-technologies/cortex-perception-toolkit`. Work locally on the external SSD. The existing camera calibration review and its intrinsic outputs remain available and are migrated or wrapped without changing their calibration behavior unexpectedly.

A user can select one or more ROS 2 bag directories or MCAP files, browse a combined timeline, inspect each camera–LiDAR pairing, fit a manually chosen LiDAR plane, keep or reject observations non-destructively, estimate and validate extrinsics, and inspect RGB projection. Camera intrinsic YAML can be imported; missing CameraInfo or TF should not prevent manual configuration. The bag contents are never modified by review operations.

## Proposed components

1. **Qt desktop shell**: project management, bag picker, sensor/topic selection, timeline, image view, hardware-accelerated 3D view, intrinsic/extrinsic workspaces, calibration result and review panels.
2. **Bag source adapters**: ROS 2 MCAP and rosbag2 directory input first, including split recordings and separately selected recordings. Read on demand; don't concatenate, extract or rewrite the bags. Support metadata and index gaps explicitly. Identify overlapping recordings, different schemas and duplicate messages without silently collapsing them. Compressed `.tar.gz` archives are not directly seekable bags; selecting one should explain that it must first be extracted, never silently extract it.
3. **Timeline and pairing engine**: index recording timestamps for random access and source navigation; keep message header timestamps separately. Show source file and timestamps, nearest pair, skew, clock-domain assumptions and per-point timing where present. Adjustable tolerance and camera–LiDAR time offset, no reuse/choice hidden from the user. Handle recording gaps, overlaps, out-of-order messages, absent headers and seek/loop discontinuities. Cache derived indexes under a project or user cache, never inside input bags.
4. **Rendering and selection**: use a GPU-backed Qt 3D widget with camera controls, full cloud by default, adjustable point size, height/intensity/ring/RGB modes, 2D and 3D selection, selection refinement and plane inliers. Benchmark existing pyqtgraph OpenGL and a Qt-embedded VTK renderer on actual 230,400-point scans before committing to a backend; render responsiveness and selection correctness on this machine decide. Keep a rendering interface so the solver and review state are independent of the viewer.
5. **Calibration domain**: preserve the existing OpenCV pinhole checkerboard/ChArUco intrinsics workflow; load validated ROS CameraInfo/YAML and explicitly check camera resolution and distortion model. Estimate camera-side board pose and show detection, reprojection residual, plane normal, coverage and tilt. Fit selected LiDAR points using RANSAC plus refined plane statistics. Distinguish finite board selection from an infinite plane.
6. **Extrinsic solver and diagnostics**: multiple target poses and consistently oriented planes; explicit transform `p_camera_optical = R p_lidar + t`. Treat the current closed-form plane-only solution as experimental; report degeneracy, training vs held-out observations, per-pose normal/plane residuals, repeatability and evidence of time skew. Do not present a colorful overlay or in-sample residual as proof of calibration. Include independent cross-checks as possible later milestones.
7. **Project store**: versioned human-readable project config plus sidecar observation data (potentially SQLite for indexes and large selections). Store bag identity, topic/schema, record and header timestamps, exact point indices, full or reproducible fit settings, keep/reject/unreviewed, notes, intrinsics identity, solver provenance and output direction. Decisions are reversible and save atomically. Verify source identity before restoring indices; relocation must be supported without confusing files. Accepted, rejected and unreviewed data stay in the original recordings. Results exports are separate and explicit.
8. **RGB projection**: support both cloud-on-image overlay and camera color on 3D points, raw versus rectified image models, no implicit RGB before intrinsics and extrinsics are supplied, and gray/uncolored points outside overlap. Show timing skew; a LiDAR sweep is not instantaneous. Explicitly identify missing occlusion handling and motion compensation; do not represent the provisional transform as validated. Add depth-aware occlusion handling as a later measured improvement.

## Data path

`bag files → topic/time index → selected image + cloud → camera detection and user-selected plane → reviewed observations → solver and diagnostics → projection and export`

The GUI handles playback/seek and review. CPU-heavy decoding and detection run outside the UI thread; all Qt widget and GL operations remain on their proper thread. Bounded caches, cancellation and stale-request protection prevent large bags and fast scrubbing from locking the interface or showing an older result as current.

## Alternatives considered

- **Qt + pyqtgraph OpenGL:** proven on our current machine, existing selection code is reusable; custom picking and large-cloud features will need care.
- **Qt + VTK:** mature scientific visualization and picking, official Qt embedding; adds packaging size and must be tested with our GPU, Qt version and point selection.
- **Embed RViz / ROS graph:** mature ROS visualization and TF tools, but makes bag inspection dependent on graph, clock, QoS and TF behavior that caused us trouble. Offer ROS integration as a later adapter rather than a prerequisite for offline viewing.
- **Browser / WebGL:** usable for visualization and packaging, but substantial reimplementation and native local file integration is required for the existing desktop calibration workflow.

Recommended first slice: Qt desktop + a thin renderer abstraction, benchmark pyqtgraph vs VTK, and a direct bag adapter. The final renderer should be selected based on measured performance and picking reliability, not a claim that one is universally best.

## Staged delivery

1. **Foundation and input** — establish reproducible `uv` environment, source/logo assets, direct MCAP/rosbag inspection, timestamp/source index, and multi-bag timeline with no calibration writes.
2. **Viewer** — Qt camera panel, accelerated 3D cloud, full cloud, topic selectors, frame navigation, timestamp diagnostics, actual GPU performance checks.
3. **Non-destructive review** — keep/reject state per pair, stable source identity, plane selection and saving, fit and quality diagnostics, reopening projects.
4. **Intrinsics integration** — port/wrap current intrinsic review unchanged in behavior, load existing ROS calibration YAML, test original/rectified preview.
5. **Extrinsics and projection** — port experimental solver behind clear validation, robust diagnostics, held-out views, both cloud-on-image and image-on-cloud projections.
6. **ROS integration and distribution** — explicit TF/URDF export, optional live ROS topics, packaging, documentation and public contribution readiness after cross-validation.

## Acceptance and validation

- Selecting two or more real bag files traverses them chronologically, preserving gaps and reporting overlaps; no changes to source file digests.
- Every displayed image/cloud pair shows both header and recorded times and source identity; seek and nearest matching are tested against synthetic known timestamps, missing data and looping/clock jumps.
- Keep/reject, point selection and plane fit survive restart; rejection never modifies or deletes raw bag messages.
- Full scan and selected point colors are correct, navigation is responsive on the target machine, and selecting a plane does not silently choose the background. Compare 3D picking against the stored original indices.
- Existing intrinsic outputs and the held-out behavior are not silently replaced. Test resolution mismatches and common YAML conventions.
- Synthetic ground-truth transformations and independent held-out real observations are used before declaring an extrinsic valid. Report time skew and ambiguous cases, never auto-publish unverified TF.
- RGB projection tests cover distortion, transform direction, camera field of view, color channels and known synthetic geometry. Explicitly test non-overlap and occlusions.

## Sources

- ROS bag playback and multi-bag ordering: https://github.com/ros2/rosbag2
- MCAP indexed access: https://mcap.dev/reference
- VTK Qt embedding: https://github.com/Kitware/VTK/blob/master/Wrapping/Python/vtkmodules/qt/QVTKRenderWindowInteractor.py
- PCL RANSAC planes: https://github.com/PointCloudLibrary/pcl/blob/master/doc/tutorials/content/planar_segmentation.rst
- Open3D plane fitting: https://www.open3d.org/docs/release/tutorial/geometry/pointcloud.html
- ROS 2 camera calibration: https://github.com/ros-perception/image_pipeline/blob/rolling/camera_calibration/doc/tutorial_mono.rst
- Existing target-based ROS 2 calibration: https://github.com/FraunhoferIOSB/multisensor_calibration
- Targetless independent comparison: https://github.com/koide3/direct_visual_lidar_calibration
- Logo assets: https://cortextech.dev/static/images/logo-dark.png and https://cortextech.dev/static/images/logo.png
