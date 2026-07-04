# ROS2 Racing Car - Autonomous Racing System

A ROS2-based autonomous racing car system with computer vision capabilities, including lane detection, obstacle avoidance, QR code recognition, and vision-language model integration.

## System Architecture

```
                ┌──────────────────────────────────────────┐
                │            Camera (NV12/JPEG)            │
                └──────────────┬───────────────────────────┘
                               │
              ┌────────────────┼────────────────────┐
              ▼                ▼                     ▼
     ┌──────────────┐  ┌──────────────┐  ┌──────────────────┐
     │ QR Code      │  │ YOLOv5       │  │ ResNet Track     │
     │ Detection    │  │ Obstacle     │  │ Detection        │
     │ (zbar)       │  │ Detection    │  │ (go/back/s/n)    │
     └──────┬───────┘  └──────┬───────┘  └────────┬─────────┘
            │                 │                    │
            ▼                 ▼                    ▼
     ┌──────────────┐  ┌──────────────┐  ┌──────────────────┐
     │              │  │ /racing_     │  │ /racing_track_   │
     │/qrcode_number│  │ obstacle_    │  │ center_detection_│
     │              │  │ detection    │  │ (go/back/s/n)    │
     └──────┬───────┘  └──────┬───────┘  └────────┬─────────┘
            │                 │                    │
            ▼                 ▼                    ▼
     ┌──────────────────────────────────────────────────────┐
     │              Control Layer (Python/C++)              │
     │  control_yolo → /cmd_vel_yolo                        │
     │  control_resnet → /cmd_vel_resnet                    │
     │  control_master → /cmd_vel (final output)            │
     └──────────────────────┬───────────────────────────────┘
                            │
                            ▼
                     ┌──────────────┐
                     │  Chassis     │
                     │  (cmd_vel)   │
                     └──────────────┘
```

## Package Overview

| Package | Language | Description |
|---------|----------|-------------|
| `control` | Python | Master controller, line following, YOLO-based obstacle avoidance |
| `racing_control` | C++ | Alternative chassis controller with obstacle filtering |
| `racing_obstacle_detection_yolo` | C++ | YOLOv5-based obstacle detection (cones, stop signs, QR codes) |
| `racing_track_detection_resnet_go` | C++ | ResNet-based track center detection - forward direction |
| `racing_track_detection_resnet_back` | C++ | ResNet-based track center detection - backward direction |
| `racing_track_detection_resnet_s` | C++ | ResNet-based track center detection - S-curve mode |
| `racing_track_detection_resnet_n` | C++ | ResNet-based track center detection - N-curve mode |
| `qrcode` | C++ | QR code recognition using zbar (NV12 input) |
| `qrcode_1080p_720p` | Python | QR code recognition using pyzbar (JPEG input) |
| `vision_language_model` | Python | Person detection + VLM API integration |
| `origincar` | Mixed | Base car drivers, descriptions, and message definitions |

## Modules Detail

### 1. Control (Python)

Three nodes working together to produce final velocity commands:

- **control_master**: Central coordinator. Subscribes to `/cmd_vel_yolo` (obstacle avoidance) and `/cmd_vel_resnet` (line following), publishes final `/cmd_vel`. Handles QR code triggered avoidance maneuvers and emergency stop (P-signal).

- **control_resnet**: Line following controller. Subscribes to 4 track detection topics (`go/back/s/n`) and switches between them based on QR code commands. Uses PD-like control with configurable `kp_line` and `v_line`.

- **control_yolo**: Obstacle avoidance controller. Processes YOLO detection results for cones (`zt`), stop signs (`p`), and QR codes. Determines avoidance direction and publishes `/cmd_vel_yolo`.

### 2. Racing Control (C++)

Alternative implementation of the control layer:
- Filters obstacles by type and confidence
- Handles stop sign detection with configurable `y_stop_p` threshold
- Implements line following with bias compensation
- Supports sign-based mode switching via `/sign4return`

### 3. YOLOv5 Obstacle Detection (C++)

Horizon Robotics BPU-accelerated YOLOv5 inference:
- Input: NV12 image (shared memory or ROS topic)
- Output: `/racing_obstacle_detection` with detected targets
- Default classes: `construction_cone`
- Configurable via JSON config file (model path, anchors, class names)

### 4. ResNet Track Detection (C++)

Four identical nodes with different topic names for multi-mode track following:
- Each node crops the input image (default: 119-479 vertical range)
- ResNet model predicts track center coordinates
- Output: normalized coordinates published to respective topics

### 5. QR Code Recognition

Two implementations:
- **C++ (zbar)**: Processes NV12 images directly, publishes Int32 (3=clockwise, 4=counter-clockwise)
- **Python (pyzbar)**: Processes JPEG images with YOLO-guided ROI cropping

### 6. Vision Language Model (Python)

- Detects persons via YOLO results
- Crops and compresses the ROI region
- Sends to external VLM API for description
- Configurable via ROS2 parameters or environment variables:
  - `vlm_api_key` / `VLM_API_KEY`
  - `vlm_base_url` / `VLM_BASE_URL`
  - `vlm_model` / `VLM_MODEL`

## ROS2 Topics

### Subscribed Topics
| Topic | Type | Description |
|-------|------|-------------|
| `/hbmem_img` | `HbmMsg1080P` | NV12 image from shared memory |
| `/jpeg_img` | `CompressedImage` | JPEG compressed image |
| `/racing_obstacle_detection` | `PerceptionTargets` | YOLO detection results |
| `/racing_track_center_detection_go` | `PerceptionTargets` | Track center - forward |
| `/racing_track_center_detection_back` | `PerceptionTargets` | Track center - backward |
| `/racing_track_center_detection_s` | `PerceptionTargets` | Track center - S mode |
| `/racing_track_center_detection_n` | `PerceptionTargets` | Track center - N mode |
| `/qrcode_number` | `Int32` | QR code recognition result |
| `/sign4return` | `Int32` | Mode switching signal |

### Published Topics
| Topic | Type | Description |
|-------|------|-------------|
| `/cmd_vel` | `Twist` | Final velocity command |
| `/cmd_vel_yolo` | `Twist` | YOLO avoidance velocity |
| `/cmd_vel_resnet` | `Twist` | Line following velocity |
| `/p` | `Int32` | Stop signal (1=stop) |
| `/avoid_ing` | `Int32` | Avoidance in progress flag |
| `/vision_language_model` | `String` | VLM description result |

## Quick Start

```bash
# Build
colcon build --packages-select control racing_control racing_obstacle_detection_yolo

# Launch control stack
ros2 launch control control.launch.py

# Launch track detection (forward mode)
ros2 launch racing_track_detection_resnet_go racing_track_detection_resnet.launch.py

# Launch obstacle detection
ros2 run racing_obstacle_detection_yolo racing_obstacle_detection_yolo
```

## Configuration

Key parameters can be set via launch files or dynamically:

```bash
# Adjust line following parameters
ros2 param set /control_resnet kp_line 0.008
ros2 param set /control_resnet v_line 1.0

# Set VLM API credentials
ros2 param set /person_vision_language_node vlm_api_key "your-key"
ros2 param set /person_vision_language_node vlm_base_url "https://api.example.com/v1"
```

## License

Apache-2.0

## Acknowledgments

- Horizon Robotics for BPU DNN runtime
- YOLOv5 by Ultralytics
- zbar and pyzbar for QR code decoding