# Dynamic Object Tracking with a PX150 Robotic Arm

<p align="center">
  <img src="assets/demo.gif" width="90%" alt="PX150 arm following an object in real time"/>
</p>

<p align="center">
  <b>ROS 2 Humble</b> &nbsp;•&nbsp; <b>YOLOv8</b> &nbsp;•&nbsp; <b>ArUco</b> &nbsp;•&nbsp; <b>Interbotix PincherX-150</b> &nbsp;•&nbsp; <b>Logitech HD webcam</b>
</p>

A 5-DOF PincherX-150 arm that watches a tabletop through an overhead camera and follows whatever object you put in front of it. YOLOv8 detects the object, ArUco markers give the scene a shared coordinate frame, and the arm keeps its gripper hovering above the target as it moves around. If the object disappears for 3 seconds, the arm goes home and then to sleep, and it wakes back up as soon as something new shows up.

Because the detector is a COCO-pretrained YOLOv8 model, the arm follows everyday objects (phones, bottles, scissors) without any retraining.

▶️ [Full demo video](assets/demo.mp4)

---

## Setup

<table>
  <tr>
    <td width="40%" align="center"><img src="assets/setup.png" width="100%"/><br/><sub>PX150 on the table with the webcam mounted overhead</sub></td>
    <td width="60%">
      <ul>
        <li><b>Arm:</b> Interbotix PincherX-150, 5 DOF, DYNAMIXEL servos</li>
        <li><b>Camera:</b> Logitech HD webcam, fixed above the workspace looking down</li>
        <li><b>Intrinsics:</b> calibrated with a 9x6 checkerboard using OpenCV</li>
        <li><b>Markers:</b> ArUco <code>DICT_4X4_50</code>, 5 cm</li>
        <li><b>Software:</b> Ubuntu 22.04, ROS 2 Humble, Python, Ultralytics YOLOv8</li>
      </ul>
    </td>
  </tr>
</table>

---

## How it works

```mermaid
flowchart LR
    CAM[Overhead Webcam] --> AR[aruco_detection_node]
    AR -- "/camera/image_raw" --> YOLO[yolo_detection_node]
    YOLO -- "/detected_object/center_point" --> AR
    AR -- "/object_pose" --> ARM[arm_control_node]
    ARM -- "Interbotix IK" --> PX[PX150 Arm]
    AR -. "/end_effector_pose" .-> VIS[Workspace view]
```

1. **See.** The ArUco node grabs frames from the webcam, publishes them on `/camera/image_raw`, and finds the markers in the scene.
2. **Detect.** The YOLOv8 node runs on every frame, drops classes we don't care about (person, tv, backpack and a few others), and publishes the pixel center of the first valid detection.
3. **Locate.** The ArUco node takes that pixel and expresses it in a workspace frame anchored on the origin marker: translate to the marker's center, then rotate by the marker's orientation.
4. **Move.** The arm controller maps the workspace point into the arm's base frame, clamps it to the PX150's reach (0.30 m), and asks the Interbotix IK solver to put the gripper 10 cm above it.
5. **Rest.** No target for 3 seconds sends the arm to its home pose and then to sleep. A new detection wakes it up.

### Markers

| ID | Role |
|---|---|
| 5 | Workspace origin. Its center and orientation define the 2D workspace frame. |
| 9 | Mounted on the end effector, so the camera can see where the gripper actually is. |
| 12 | Fallback target. Used only when YOLO has no detection. |

<table>
  <tr>
    <td align="center"><img src="assets/ee_tracking.png" width="100%"/><br/><sub>End effector (ID 9) located relative to the origin (ID 5)</sub></td>
    <td align="center"><img src="assets/object_tracking.png" width="100%"/><br/><sub>YOLO target located in the same frame</sub></td>
  </tr>
  <tr>
    <td align="center"><img src="assets/detect_phone.png" width="100%"/><br/><sub>Detecting a phone</sub></td>
    <td align="center"><img src="assets/detect_bottle.png" width="100%"/><br/><sub>Detecting a bottle</sub></td>
  </tr>
</table>

### Tracking in action

<p align="center">
  <img src="assets/tracking_1.png" width="49%"/>
  <img src="assets/tracking_2.png" width="49%"/>
  <img src="assets/tracking_3.png" width="49%"/>
  <img src="assets/tracking_4.png" width="49%"/>
</p>
<p align="center"><sub>Scissors moved to different spots in the workspace. Left in each pair: workspace view. Right: YOLOv8 view.</sub></p>

---

## Packages

| Package | What it does |
|---|---|
| `px150_camera_operations` | Checkerboard intrinsics calibration, ArUco detection, workspace frame transform, live workspace visualization |
| `px150_object_detection` | YOLOv8 detection with class filtering, publishes the target's center point and an annotated image |
| `px150_arm_control` | Maps targets to arm coordinates, enforces reach limits, handles hover, home and sleep behavior |
| `px150_camera_feed` | Standalone camera publisher used for early testing |

### Topics

| Topic | Type | Published by |
|---|---|---|
| `/camera/image_raw` | `sensor_msgs/Image` | aruco_detection_node |
| `/detected_object/center_point` | `geometry_msgs/PointStamped` | yolo_detection_node |
| `/object_detections/image` | `sensor_msgs/Image` | yolo_detection_node |
| `/object_pose` | `geometry_msgs/PoseStamped` | aruco_detection_node |
| `/end_effector_pose` | `geometry_msgs/PoseStamped` | aruco_detection_node |
| `/aruco_tag_poses` | `geometry_msgs/PoseArray` | aruco_detection_node |

---

## Running it

Requires ROS 2 Humble, the [Interbotix X-Series arm packages](https://docs.trossenrobotics.com/interbotix_xsarms_docs/), and `pip install ultralytics opencv-contrib-python`.

```bash
# Build
cd ~/px150_ws
colcon build
source install/setup.bash

# Terminal 1: bring up the arm driver
ros2 launch interbotix_xsarm_control xsarm_control.launch.py robot_model:=px150

# Terminal 2: camera + ArUco workspace node
ros2 run px150_camera_operations aruco_detection_node

# Terminal 3: YOLOv8 detector (weights download automatically on first run)
ros2 run px150_object_detection yolo_detection_node --ros-args -p model_path:=yolov8n.pt

# Terminal 4: arm controller
ros2 run px150_arm_control arm_control_node
```

The camera device index is set in the nodes (`cv2.VideoCapture(4)`). Change it to match your webcam (`ls /dev/video*`).

---

## What changed along the way

- **3D poses to a 2D workspace frame.** The first version estimated full 6-DOF marker poses and built a TF tree from four workspace corner markers. Since the target always moves on the table, the final version uses a single origin marker and a planar frame, which was simpler and steadier. The early TF tree is below.
- **YOLOv8 large to nano.** The large model added noticeable lag, so we moved to the nano variant, which was fast enough to keep up with a moving object.
- **YOLO first, ArUco as backup.** YOLO detections drive the arm, and the ID 12 marker only takes over when YOLO has nothing.

<p align="center"><img src="assets/tf_tree.png" width="70%"/><br/><sub>TF tree from the early 3D version</sub></p>

---

## Limitations and next steps

- **Pixel to robot mapping is hand-tuned.** The workspace frame is in pixels, and the conversion to meters uses a fixed scale and offsets tuned on our setup. A proper hand-eye calibration would make it portable.
- **Planar only.** The target is assumed to stay on the table. A depth camera would allow real 3D tracking.
- **One target at a time.** The arm follows the first valid YOLO detection.
- **No motion prediction.** Adding a Kalman filter on the target position would cut lag on faster motion.
- **Track only, no grasp.** Catching or picking up the moving object is the natural next step.

---

## Team

Built for CS 5335 Robotic Science and Systems at Northeastern University (Spring 2025) by Deelip Kumar Gummadidala, Rian Archie Fernandes, Jugal Paresh Paleja and Anish Yalavarthi.

I built most of the system together with one teammate: camera calibration, the ArUco workspace frame, the YOLOv8 detection node, arm control, and integrating and testing everything on the real arm.
