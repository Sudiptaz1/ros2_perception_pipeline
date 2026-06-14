# Design Notes

Short notes on *why* the pipeline is shaped this way — useful to skim before an
interview where you'll be asked to defend the design.

## Why three nodes instead of one

Separation of concerns and independent failure domains:

- `camera_node` is the only node that knows about the image *source*. Swapping a
  webcam for Gazebo or a RealSense changes nothing downstream — you just don't
  run it and remap the detector's input.
- `detector_node` is the only node that knows about the *model*. PyTorch vs ONNX
  vs TensorRT is a parameter, not a code path.
- `safety_node` is the only node that makes *decisions*. It is small, pure-logic,
  and unit-tested. A robot reviewer can audit safety behaviour without reading
  any ML code.

## Why the watchdog runs on a timer, not the detection callback

If the safety decision only ran when a detection arrived, then "no detections"
(the most dangerous case — crashed detector, unplugged camera) would mean the
decision *never updates* and the last command (possibly GO) sticks. Running on a
fixed-rate timer means absence of input is itself an input: stale → FAILSAFE.

## Why measure end-to-end latency, not just inference time

Inference time flatters the GPU. A controller cares about how old its world model
is by the time it acts, which includes serialization, DDS transport, and queue
depth. We stamp at capture and measure to publish, so `e2e_ms` reflects reality.

## Why a size-based STOP fallback

COCO YOLO can see a `person` but has no `cone`/`box` class. Rather than claim
class detection we don't have, any sufficiently large object in the central
corridor triggers STOP regardless of class. This is honest and still safe; a
custom-trained model upgrades it to true class-aware stopping.

## Coordinate / message choices

- `vision_msgs/Detection2DArray` is the ROS2 standard for 2D detections —
  interoperable with other perception tooling.
- `/cmd_vel` (`geometry_msgs/Twist`) + `/emergency_stop` (`std_msgs/Bool`) are
  the idiomatic actuation outputs; nav stacks and most base controllers consume
  them directly.
- Markers are published in the camera frame in image-plane coordinates for quick
  visual confirmation. True 3D requires depth back-projection (roadmap).

## Scaling to Jetson

`yolo export ... format=engine` produces a TensorRT engine **for the specific
GPU it is built on** — engines are not portable, so build on the Jetson. Set
`model:=yolov8n.engine device:=0`. NVIDIA Isaac ROS offers hardware-accelerated
DNN inference nodes as a drop-in alternative detector backend (roadmap item).
