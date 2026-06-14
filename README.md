# ROS2 Perception Pipeline — Camera/Lidar Obstacle Detection with Autonomous Stop

A ROS2 perception pipeline that runs a YOLO object detector on a camera (or
lidar) stream, publishes machine-readable detections, visualizes them in RViz,
**continuously measures latency (FPS / inference / end-to-end)**, and drives an
**autonomous obstacle-stop controller with a detection watchdog** that fails
safe when detections are delayed or lost.

It runs on a bare laptop with a webcam today, and scales up to Gazebo
simulation, a real depth camera (RealSense / OAK-D), and **Jetson + TensorRT**
without code changes — only parameters.

> Built around NVIDIA Jetson / GPU deployment in mind: the detector backend is
> selected purely by the model file extension (`.pt` → PyTorch, `.onnx` → ONNX
> Runtime, `.engine` → TensorRT), so the same node runs accelerated on a Jetson.

---

## Demo

> _Add a GIF here once recorded:_ `docs/demo.gif`
> Walk a person / push a box into the camera's central corridor → the
> `safety_state` flips to **STOP** and `/cmd_vel` drops to zero. Cover the
> camera or kill the detector → state flips to **FAILSAFE** within
> `detection_timeout`.

---

## Architecture

```mermaid
flowchart LR
    CAM[camera_node<br/>webcam / video / Gazebo] -->|sensor_msgs/Image| DET[detector_node<br/>YOLO · ONNX · TensorRT]
    DET -->|vision_msgs/Detection2DArray| SAF[safety_node<br/>watchdog + state machine]
    DET -->|Image annotated| RV[RViz]
    DET -->|fps / inference_ms / e2e_ms| MON[(latency topics)]
    SAF -->|geometry_msgs/Twist| CMD[/cmd_vel/]
    SAF -->|std_msgs/Bool| ES[/emergency_stop/]
    SAF -->|MarkerArray| RV
    LID[lidar_obstacle_node<br/>optional] -->|Bool| SAF
```

### Nodes & topics

| Node | Subscribes | Publishes |
|------|------------|-----------|
| `camera_node` | — | `image` (`sensor_msgs/Image`) |
| `detector_node` | `image` | `/perception/detections` (`vision_msgs/Detection2DArray`), `/perception/image_annotated`, `/perception/fps`, `/perception/inference_ms`, `/perception/e2e_ms`, `/perception/metrics` |
| `safety_node` | `/perception/detections` | `/cmd_vel`, `/emergency_stop`, `/perception/safety_state`, `/perception/markers` |
| `lidar_obstacle_node` *(optional)* | `points` (`sensor_msgs/PointCloud2`) | `/perception/lidar_obstacle` |

---

## Quickstart (laptop + webcam, CPU)

Requires ROS2 Humble (Ubuntu 22.04). Jazzy works too; field names target
`vision_msgs` 4.x.

```bash
# 1. system deps
sudo apt install ros-humble-vision-msgs ros-humble-cv-bridge \
                 ros-humble-sensor-msgs-py ros-humble-rviz2

# 2. python deps (detector)
pip install ultralytics opencv-python    # yolov8n weights auto-download on first run

# 3. build
mkdir -p ~/perception_ws/src
cp -r perception_pipeline ~/perception_ws/src/
cd ~/perception_ws
colcon build --symlink-install
source install/setup.bash

# 4. run everything + RViz
ros2 launch perception_pipeline sim.launch.py
```

Watch the safety state live:

```bash
ros2 topic echo /perception/safety_state
ros2 topic echo /cmd_vel
ros2 topic echo /perception/metrics      # {"fps": .., "inference_ms": .., "e2e_ms": ..}
```

No webcam? Drive it from a video clip instead:

```bash
ros2 launch perception_pipeline sim.launch.py source:=video video_path:=/path/to/clip.mp4
```

---

## Run modes

| Goal | Command |
|------|---------|
| Webcam (default) | `ros2 launch perception_pipeline perception.launch.py` |
| Video file | `... perception.launch.py source:=video video_path:=clip.mp4` |
| Image folder | set `source:=folder image_dir:=...` in `config/params.yaml` |
| Existing camera topic (Gazebo/RealSense) | `... perception.launch.py use_camera:=false image_topic:=/camera/color/image_raw` |
| GPU (PyTorch) | `... device:=cuda` |
| Jetson TensorRT | export once, then `... model:=yolov8n.engine device:=0` |

### Building the TensorRT engine on a Jetson

```bash
# run this ON the Jetson — engines are not portable across GPUs
yolo export model=yolov8n.pt format=engine half=True device=0
# then launch with model:=yolov8n.engine
```

---

## Latency measurement

The detector tracks three numbers (see `latency.py`) and publishes them every
frame:

- **FPS** — sliding-window throughput of frames actually processed.
- **inference_ms** — model forward pass only (EMA-smoothed).
- **e2e_ms** — capture timestamp → detection published. This is the number a
  controller cares about: it includes transport and queueing, not just the GPU.

`camera_node` stamps every frame at capture time, so `e2e_ms` is honest even
across machine/transport boundaries.

## Fail-safe behaviour

`safety_node` runs its decision on a fixed timer rather than on the detection
callback, so the watchdog still fires when messages **stop arriving**:

- **GO** — detections fresh, corridor clear → forward `cmd_vel`.
- **STOP** — a qualifying obstacle (a configured class such as `person`, *or*
  any object large enough by area fraction) sits in the central corridor →
  zero `cmd_vel` + `emergency_stop = true`.
- **FAILSAFE** — no detection received within `detection_timeout` (crashed
  detector, dropped camera, transport back-pressure) → treated as STOP. We never
  assume the world is clear just because we've gone blind.

The decision logic is a pure, unit-tested function (`safety_logic.py`,
`test/test_logic.py`) — no ROS2 needed to run the tests:

```bash
cd perception_pipeline && pytest -q     # 8 passing
```

---

## Limitations (be ready to defend these in an interview)

- COCO YOLO has a `person` class but **no cone/box class** — the size-based
  fallback handles generic large objects; train a custom model for true
  cone/box class detection.
- Markers are drawn in the image plane for quick confirmation, not metric 3D.
  Real 3D obstacle positions need depth back-projection (RealSense/OAK) or the
  lidar path.
- `forward_speed` on `/cmd_vel` is a demo convenience; wire `emergency_stop`
  into your robot's base controller for real use.

## Roadmap

- [ ] Depth back-projection → publish `vision_msgs/Detection3DArray` in `base_link`
- [ ] Fuse camera + lidar e-stop in `safety_node`
- [ ] NVIDIA Isaac ROS DNN inference node as an alternative detector backend
- [ ] Record `docs/demo.gif`

## License

MIT — see [LICENSE](LICENSE).
