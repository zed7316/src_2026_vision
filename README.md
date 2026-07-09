# ROS2 Racing Car - Autonomous Racing System

A ROS2-based autonomous racing car system with computer vision capabilities, including lane detection, obstacle avoidance, QR code recognition, and vision-language model integration.

## System Architecture

```
              ┌──────────────────────────────────────────┐
              │            Camera (NV12/JPEG)            │
              └──────────────┬───────────────────────────┘
                             │
              ┌──────────────┼──────────────────────┐
              ▼              ▼                      ▼
     ┌──────────────┐  ┌──────────────┐  ┌──────────────────┐
     │ QR Code      │  │ YOLOv5       │  │ ResNet Track     │
     │ Detection    │  │ Obstacle     │  │ Detection        │
     │ (zbar)       │  │ Detection    │  │ (go/back/s/n)    │
     └──────┬───────┘  └──────┬───────┘  └────────┬─────────┘
            │                 │                   │
            ▼                 ▼                   ▼
     ┌──────────────┐  ┌──────────────┐  ┌──────────────────┐
     │              │  │ /racing_     │  │ /racing_track_   │
     │/qrcode_number│  │ obstacle_    │  │ center_detection_│
     │              │  │ detection    │  │ (go/back/s/n)    │
     └──────┬───────┘  └──────┬───────┘  └────────┬─────────┘
            │                 │                   │
            ▼                 ▼                   ▼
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

## License

Apache-2.0

## Acknowledgments

- Horizon Robotics for BPU DNN runtime
- YOLOv5 by Ultralytics
- zbar and pyzbar for QR code decoding
