<div align="center">

# Face or Box Detection with Image Topics

**MEC356 · Design of Mechatronic Systems · Lab 4**

A ROS 2 image pipeline: one node publishes video frames, a second node finds faces or boxes with OpenCV, draws them, and publishes the boxes as a custom message, with an estimated 3D pose for each one.

![ROS 2 Jazzy](https://img.shields.io/badge/ROS_2-Jazzy-22314E?style=flat-square)
![Ubuntu 24.04](https://img.shields.io/badge/Ubuntu-24.04-E95420?style=flat-square)
![Python](https://img.shields.io/badge/Language-Python-3776AB?style=flat-square)
![OpenCV](https://img.shields.io/badge/Vision-OpenCV-5C3EE8?style=flat-square)
![Pose bonus](https://img.shields.io/badge/Bonus-geometry__msgs%2FPose-5C2D91?style=flat-square)
[![Lab 4 verification](https://github.com/Oselazab/MEC356-Lab4-Project/actions/workflows/lab4-check.yml/badge.svg)](https://github.com/Oselazab/MEC356-Lab4-Project/actions/workflows/lab4-check.yml)
[![Lab 4 rendered demo](https://github.com/Oselazab/MEC356-Lab4-Project/actions/workflows/lab4-visual.yml/badge.svg)](https://github.com/Oselazab/MEC356-Lab4-Project/actions/workflows/lab4-visual.yml)

[Handout checklist](#handout-checklist) · [Results](#results) · [Quick start](#quick-start) · [Webcam and face mode](#webcam-and-face-mode) · [Topics and messages](#topics-and-messages) · [How detection works](#how-detection-works) · [Pose bonus](#pose-bonus) · [Verification](#verification)

![rqt_image_view (left) and RViz2 (right) while both nodes run](docs/demo/rqt-rviz-demo.gif)

<sub>rqt_image_view on `/image_with_detection` (left) and RViz2 (right): the annotated image, the camera frame, and one cube per detected box placed at its estimated pose. Rendered automatically by the [rendered demo workflow](.github/workflows/lab4-visual.yml).</sub>

</div>

## Team

| Team member | Student ID |
| --- | --- |
| Osama Medhat | 2304156 |
| Ziad Mohamed | 2304154 |
| Anas Mohamed | 2304149 |

## Handout checklist

Every item in section 5 of the Lab 4 handout, with where it is implemented and how it was checked.

| Handout item | Implementation | Evidence |
| --- | --- | --- |
| ☑ Complete ROS 2 package that builds with `colcon build` | [`src/mec356_vision`](src/mec356_vision), Python nodes in an `ament_cmake` package (needed to generate messages) | Built from a clean `ros:jazzy-ros-base` container by [Lab 4 verification](.github/workflows/lab4-check.yml) |
| ☑ Image Publisher Node | [`scripts/image_publisher`](src/mec356_vision/scripts/image_publisher): video file, webcam index or stream URL → `/image_raw` | CI measures `/image_raw` at 30 Hz |
| ☑ Detection Node | [`scripts/detection_node`](src/mec356_vision/scripts/detection_node): `/image_raw` → `/image_with_detection` + `/raw_detection` | CI checks both outputs, frame size and box contents |
| ☑ Custom `BBox.msg` (and the `BBox[]` array message) in `msg/` | [`msg/BBox.msg`](src/mec356_vision/msg/BBox.msg) with `x y w h` (+ pose), [`msg/BBoxArray.msg`](src/mec356_vision/msg/BBoxArray.msg) with `header` + `BBox[] boxes` | CI prints `ros2 interface show` for both |
| ☑ OpenCV detection, any model | Faces: OpenCV Haar cascade. Boxes: quadrilateral contour detector. See [How detection works](#how-detection-works) | 21 unit tests in [`test_vision_core.py`](src/mec356_vision/test/test_vision_core.py) |
| ☑ Standard topic names `/image_raw`, `/image_with_detection`, `/raw_detection` | Exactly these names, see [Topics and messages](#topics-and-messages) | `ros2 topic list` in CI |
| ☑ Run both nodes, view in `rqt_image_view` or RViz2 | [`launch/lab4.launch.py`](src/mec356_vision/launch/lab4.launch.py) starts both plus `rqt_image_view` (`viewer:=rviz` for RViz2) | [Results](#results): screenshots of both viewers |
| ☑ `/raw_detection` publishes box coordinates in real time | Published for every frame, also when empty | [`raw_detection_echo.txt`](docs/demo/raw_detection_echo.txt): `ros2 topic echo` + `ros2 topic hz` at 30 Hz |
| ☑ README with build and run instructions | This file | |
| ☑ Screenshots or a short video | [`docs/demo`](docs/demo): 3 screenshots, an MP4 and a GIF of both viewers, 2 annotated frames | Re-rendered on every push |
| ☑ (Bonus) Estimated `geometry_msgs/Pose` of the detected object | `pose` field in every `BBox`, also on `/detection_poses` and as RViz2 markers | [Pose bonus](#pose-bonus), unit tested |

## Results

Box mode on the demo video. Each box gets its pixel rectangle (orange), its rotated outline (magenta), and its estimated range `z` from the camera.

| rqt_image_view and RViz2, 3 boxes | rqt_image_view and RViz2, 2 boxes |
| --- | --- |
| [![Viewers](docs/demo/rqt-rviz-1.png)](docs/demo/rqt-rviz-1.png) | [![Viewers](docs/demo/rqt-rviz-2.png)](docs/demo/rqt-rviz-2.png) |
| **`/image_with_detection` frame** | **`/image_with_detection` frame** |
| [![Annotated](docs/demo/annotated-1.png)](docs/demo/annotated-1.png) | [![Annotated](docs/demo/annotated-2.png)](docs/demo/annotated-2.png) |

[Full screen video (MP4)](docs/demo/rqt-rviz-demo.mp4) · [`/raw_detection` echo and rate](docs/demo/raw_detection_echo.txt)

The red disc is a distractor: it is a closed contour but not a quadrilateral, so it is never reported. The box in the lower left moves towards the camera and back, and its range goes from 0.55 m down to 0.36 m and back.

## System overview

```mermaid
flowchart LR
    SRC["Video file / webcam / MJPEG stream"] --> PUB[image_publisher]
    PUB -->|"/image_raw<br/>sensor_msgs/Image"| DET[detection_node]
    PUB -->|"/camera_info"| DET
    DET -->|"/image_with_detection<br/>sensor_msgs/Image"| VIEW["rqt_image_view / RViz2"]
    DET -->|"/raw_detection<br/>mec356_vision/BBoxArray"| ANY[any subscriber]
    DET -->|"/detection_poses, /detection_markers"| RVIZ[RViz2]
```

## Quick start

Use Ubuntu 24.04 with ROS 2 Jazzy. On Windows with WSL, build inside the Ubuntu filesystem, not on the Google Drive path.

```bash
source /opt/ros/jazzy/setup.bash
git clone https://github.com/Oselazab/MEC356-Lab4-Project.git ~/mec356_lab4_ws
cd ~/mec356_lab4_ws
sudo apt update
sudo apt install python3-colcon-common-extensions python3-rosdep
rosdep update
rosdep install --from-paths src --ignore-src -y
colcon build --symlink-install
source install/setup.bash
ros2 launch mec356_vision lab4.launch.py
```

The launch starts the image publisher on the demo video shipped with the package, the detection node in box mode, and `rqt_image_view` already set to `/image_with_detection`. Use `viewer:=rviz` to open RViz2 instead (annotated image, camera frame and 3D markers), or `viewer:=none` for no window.

To run the two nodes by hand, in two terminals:

```bash
ros2 run mec356_vision image_publisher --ros-args -p source:=$HOME/face.mp4
ros2 run mec356_vision detection_node --ros-args -p mode:=face
```

Then, in a third terminal:

```bash
ros2 run rqt_image_view rqt_image_view /image_with_detection
ros2 topic echo /raw_detection
ros2 topic hz /raw_detection
```

### Launch arguments

| Argument | Default | Meaning |
| --- | --- | --- |
| `mode` | `box` | `face` or `box` |
| `source` | demo video | video file, camera index (`0`), or stream URL |
| `fps` | `0` | publish rate, `0` = the video's own rate |
| `loop` | `true` | restart a video file at its end |
| `width`, `height` | `0` | resize frames before publishing, `0` = native |
| `hfov_deg` | `60` | camera horizontal field of view, for `/camera_info` and the pose |
| `real_width_m` | `0` | real object width for the range, `0` = 0.15 m (face) or 0.10 m (box) |
| `viewer` | `rqt` | `rqt`, `rviz` or `none` |
| `record` | `false` | also save `detections.csv`, `detection.mp4` and snapshots into `output_dir` |

## Webcam and face mode

On native Ubuntu, use the webcam directly:

```bash
ros2 launch mec356_vision lab4.launch.py mode:=face source:=0
```

WSL 2 does not see USB webcams by default. Instead of passing the camera through with `usbipd`, stream it from Windows with the helper script and read the stream in WSL:

```powershell
# Windows PowerShell, in the cloned repository
pip install opencv-python
python tools\webcam_mjpeg_server.py --camera 0 --port 8080
```

```bash
# WSL
WIN_HOST=$(ip route show default | awk '{print $3}')   # or localhost with mirrored networking
ros2 launch mec356_vision lab4.launch.py mode:=face source:=http://$WIN_HOST:8080/stream.mjpg
```

Allow Python through the Windows firewall on private networks when Windows asks. The script also accepts `--source face.mp4` to test the stream without a camera. If the camera or stream drops out, the image publisher keeps retrying every second instead of exiting.

## Topics and messages

| Topic | Type | Publisher | Purpose |
| --- | --- | --- | --- |
| `/image_raw` | `sensor_msgs/Image` (`bgr8`) | `image_publisher` | Input frames from video file or camera |
| `/camera_info` | `sensor_msgs/CameraInfo` | `image_publisher` | Pinhole intrinsics from `hfov_deg`, used for the pose |
| `/image_with_detection` | `sensor_msgs/Image` (`bgr8`) | `detection_node` | Annotated image with bounding boxes |
| `/raw_detection` | `mec356_vision/BBoxArray` | `detection_node` | List of detected bounding boxes |
| `/detection_poses` | `geometry_msgs/PoseArray` | `detection_node` | Bonus: the same poses, for RViz2 |
| `/detection_markers` | `visualization_msgs/MarkerArray` | `detection_node` | Bonus: a cube or sphere per object |

`BBox.msg` keeps the four fields from section 2 of the handout and adds the optional pose:

```
float64 x                 # top-left corner, pixels
float64 y
float64 w                 # width and height, pixels
float64 h
geometry_msgs/Pose pose   # bonus: camera optical frame, metres
```

`BBoxArray.msg` is the array message on `/raw_detection`. Its header copies the stamp and `frame_id` of the source image, so every list of boxes can be matched to its frame:

```
std_msgs/Header header
BBox[] boxes
```

`/raw_detection` is published for every frame, even when nothing is detected, so a subscriber can tell "no object" apart from "node stopped".

Images are converted with NumPy in [`vision_core.py`](src/mec356_vision/scripts/vision_core.py), so `cv_bridge` is not needed. The detection node accepts `bgr8`, `rgb8`, `mono8`, `bgra8` and `rgba8`, which covers cameras that publish RGB. It subscribes reliably and keeps only the newest 2 frames: with Fast DDS, a best-effort subscription dropped about 3 out of 4 full-size frames in our tests (8 Hz instead of 30 Hz), while a reliable one kept the full rate without queueing old frames.

## How detection works

All OpenCV code is in [`vision_core.py`](src/mec356_vision/scripts/vision_core.py), which has no ROS imports, so it is tested on its own.

**Faces (`mode:=face`).** OpenCV's Viola-Jones Haar cascade `haarcascade_frontalface_default.xml`, shipped in [`models/`](src/mec356_vision/models) so it works without `opencv-data`. The frame is converted to grey and histogram-equalised, then `detectMultiScale3` returns the boxes with a confidence weight. `min_neighbors` is 8 rather than OpenCV's 3: on a test clip, 5 still gave a false face on a shirt logo in 35% of frames, while 8 cut that to 5% and kept every real face.

**Boxes (`mode:=box`).** Boxes are found as closed four-cornered shapes:

1. Grey, 5×5 Gaussian blur, Canny edges, then a morphological close to join broken edges.
2. External contours only, so tape and print on a box don't count as more boxes.
3. Keep a contour if its area is between 0.4% and 60% of the image, its polygon approximation has 4 convex corners, it fills at least 80% of its minimum-area rectangle, and that rectangle's aspect ratio is at most 4.
4. Report the axis-aligned box (the `BBox`) and also the rotated rectangle, whose angle gives the box's in-image rotation.

Overlapping results from either detector are merged by non-maximum suppression, which also removes a box nested inside another. The box detector expects boxes that contrast with the background. A box partly outside the frame is not reported until it is fully in view, because its outline is not closed.

## Pose bonus

Each `BBox.pose` is an estimate in the camera optical frame (x right, y down, z forward, metres), from the pinhole model and the known size of the object:

$$z = \frac{f_x \, W_{real}}{w_{px}}, \qquad x = \frac{(u - c_x)\, z}{f_x}, \qquad y = \frac{(v - c_y)\, z}{f_y}$$

- $f_x, f_y, c_x, c_y$ come from `/camera_info`. The image publisher fills it from `hfov_deg` (60° default, typical of a laptop webcam). With a calibrated camera, publish its real `CameraInfo` instead.
- $W_{real}$ is 0.15 m for a face (average adult face width) and 0.10 m for a box. Change it with `real_width_m`.
- For a box, $w_{px}$ is the long side of the rotated rectangle, so the range does not jump when the box turns in the image.
- $(u, v)$ is the centre of the box in pixels.
- Orientation is a rotation about the optical axis by the box's in-image angle. For faces it is identity, because a frontal detector only finds faces turned towards the camera.

This is a monocular estimate: it assumes the object faces the camera and has the assumed size. The launch file places `camera_optical_frame` 0.5 m above `world` with a static transform, so RViz2 shows each detection as a cube (box) or sphere (face) in front of the camera.

## Verification

| Check | Result |
| --- | --- |
| Unit tests ([`test_vision_core.py`](src/mec356_vision/test/test_vision_core.py)): image conversion for 5 encodings and padded rows, camera model, pose maths, NMS, box angle, box detector on synthetic scenes (3 boxes found, circle, triangle and line rejected), face cascade, and all 360 frames of the demo video | 21 passed, also as `colcon test` |
| [`detection_check.py`](tools/ci/detection_check.py) on the demo video: all three topics publish, frame size and encoding kept, 2 to 3 boxes per frame, every box inside the image with a positive range | `/image_raw` 30.0 Hz, `/image_with_detection` 29.8 Hz, `/raw_detection` 29.6 Hz, boxes found in 559/559 messages |
| Face mode on a test clip and through the Windows MJPEG stream helper | One face per frame at about 15 Hz in the CI container; faster on a laptop |

Run the checks yourself from the workspace:

```bash
python3 -m pytest -v src/mec356_vision/test
colcon test && colcon test-result --verbose
python3 tools/ci/detection_check.py                       # box mode, demo video
python3 tools/ci/detection_check.py --mode face --source ~/face.mp4
```

The demo video is generated by [`tools/dev/make_demo_video.py`](tools/dev/make_demo_video.py) and is deterministic, so the tests can rely on its contents.

## Repository layout

```
src/mec356_vision/
  msg/BBox.msg, msg/BBoxArray.msg      custom messages
  scripts/image_publisher              Image Publisher Node
  scripts/detection_node               Detection Node
  scripts/detection_recorder           saves CSV, video and snapshots (record:=true)
  scripts/vision_core.py               OpenCV detection, conversion, pose (no ROS)
  launch/lab4.launch.py                both nodes + viewer
  config/lab4.rviz                     RViz2 layout
  models/                              Haar face cascade (OpenCV, Intel licence)
  media/boxes_demo.mp4                 default input video
  test/test_vision_core.py             unit tests
tools/ci/detection_check.py            end-to-end topic check and screen recording
tools/webcam_mjpeg_server.py           Windows webcam → MJPEG stream for WSL
tools/dev/make_demo_video.py           regenerates the demo video
docs/demo/                             screenshots, video, topic echo
```
