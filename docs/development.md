# Development

Run the full test suite under a virtual X server from the repository root:

```bash
env -u WAYLAND_DISPLAY QT_QPA_PLATFORM=xcb PYOPENGL_PLATFORM=glx xvfb-run -a -s "-screen 0 1920x1080x24" uv run python -m unittest discover -s tests
```

The [architecture draft](architecture-draft.md) describes the planned calibration work. No unvalidated extrinsic transform is included.

The tutorial lives in `site/` and is published from `main` by the [Pages workflow](../.github/workflows/pages.yml). The same workflow publishes the full demo video, `site/media/camera-lidar-demo.mp4`, which the README links from `docs/media/camera-lidar-demo.gif`. Preview the tutorial locally from the repository root with:

```bash
uv run python -m http.server --directory site
```
