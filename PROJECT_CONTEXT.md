# PROJECT_CONTEXT — MEC356 Lab 4 (Face or Box Detection)

## Objective and scope
Lab 4 of MEC356 (Design of Mechatronic Systems): a ROS 2 Jazzy package with an
Image Publisher Node (`/image_raw`) and a Detection Node (`/image_with_detection`,
`/raw_detection`), custom `BBox.msg` / `BBoxArray.msg`, OpenCV detection of faces
or boxes, README, screenshots/video, and the bonus `geometry_msgs/Pose` estimate.
Submission: link to a GitHub repository (same pattern as Lab 3:
`Oselazab/MEC356-Lab4-Project`).

## File index (relative to this folder)
- `README.md` — handout checklist, results, build/run, design notes, verification.
- `src/mec356_vision/` — the ROS 2 package (`ament_cmake`, Python nodes).
  - `msg/BBox.msg`, `msg/BBoxArray.msg` — custom messages.
  - `scripts/image_publisher`, `scripts/detection_node`, `scripts/detection_recorder`.
  - `scripts/vision_core.py` — OpenCV/NumPy logic, no ROS imports (unit-tested).
  - `launch/lab4.launch.py`, `config/lab4.rviz`.
  - `models/haarcascade_frontalface_default.xml` — OpenCV cascade (Intel licence header kept).
  - `media/boxes_demo.mp4` — default input; regenerate with `tools/dev/make_demo_video.py`.
  - `test/test_vision_core.py` — 21 pytest cases (also run by `colcon test`).
- `tools/ci/detection_check.py` — end-to-end topic check; `--record` saves rqt/RViz screenshots + MP4.
- `tools/webcam_mjpeg_server.py` — Windows webcam → MJPEG HTTP stream for WSL.
- `.github/workflows/lab4-check.yml`, `lab4-visual.yml` — CI (mirrors Lab 3's two workflows).
- `docs/demo/` — screenshots (`rqt-rviz-*.png`, `annotated-*.png`), `rqt-rviz-demo.mp4/.gif`,
  `raw_detection_echo.txt`.

## Key decisions
- One `ament_cmake` package holds messages + Python scripts (same layout as Lab 3's `mec356_arm`).
- `BBox` = handout fields `x y w h` (top-left corner, pixels) + bonus `geometry_msgs/Pose pose`.
  `/raw_detection` uses `BBoxArray` (header copied from the image, `BBox[] boxes`),
  published every frame even when empty.
- No `cv_bridge`: NumPy conversion in `vision_core.py` (bgr8/rgb8/mono8/bgra8/rgba8).
- Faces: Haar cascade, `min_neighbors=8` (5 gave a shirt-logo false positive in 35% of
  frames of a test clip, 8 gave 5%). Boxes: Canny + external contours + 4 convex corners
  + rectangularity ≥ 0.8. NMS also removes nested boxes.
- Default mode is `box` with a synthetic, deterministic demo video, so the repo runs
  and CI checks without a camera and without third-party face footage.
- Detection node subscribes RELIABLE keep-last 2: best-effort with Fast DDS gave 8 Hz
  on 640x480 frames vs 30 Hz reliable.
- Pose: pinhole model, intrinsics from `/camera_info` (publisher builds it from `hfov_deg`,
  60° default), real width 0.15 m face / 0.10 m box, orientation = in-image rotation about z.
- Commits are authored only by Osama (no co-author or trailer lines). The generated media files carry embedded Content Credentials metadata; Osama chose to publish them as is.

## Status
- Published: https://github.com/Oselazab/MEC356-Lab4-Project (public, `main`). Commits authored
  only by Osama. `rendered-demo` branch is published by the render workflow.
- Verified in a RoboStack ROS 2 Jazzy environment and in CI (`ros:jazzy-ros-base`):
  `colcon build`, `colcon test`, `detection_check.py` (all topics ~30 Hz, 2–3 boxes per frame),
  rqt_image_view + RViz2 renders, face mode via file and via the MJPEG stream helper.
- CI pin: the plain-Python unit-test job pins `opencv-python-headless<5`, because OpenCV 5.x
  pip wheels have no `cv2.CascadeClassifier` (Ubuntu 24.04 ships OpenCV 4.6).
- Not tested here: a physical webcam (no camera in the cloud sandbox) — test with
  `mode:=face source:=0` on native Ubuntu or the Windows stream helper in WSL.

## Next steps
1. Confirm both workflows are green after the CI pin commit.
2. Optionally add a webcam face screenshot to `docs/demo/` and the Results table.
3. Submit https://github.com/Oselazab/MEC356-Lab4-Project through the course form.
