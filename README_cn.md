# ROS2 赛车 - 自动驾驶竞速系统

一个基于 ROS2 的自动驾驶赛车系统，集成了计算机视觉能力，包括**赛道检测、障碍物避让、二维码识别以及视觉大模型（VLM）集成**。

---

# 系统架构

```text
                ┌──────────────────────────────────────────┐
                │            摄像头 (NV12/JPEG)            │
                └──────────────┬───────────────────────────┘
                               │
              ┌────────────────┼────────────────────┐
              ▼                ▼                     ▼
     ┌──────────────┐  ┌──────────────┐  ┌──────────────────┐
     │ 二维码识别    │  │ YOLOv5障碍物 │  │ ResNet赛道检测    │
     │ (zbar)       │  │ 检测         │  │ (前进/后退/S/N)  │
     └──────┬───────┘  └──────┬───────┘  └────────┬─────────┘
            │                 │                    │
            ▼                 ▼                    ▼
     ┌──────────────┐  ┌──────────────┐  ┌──────────────────┐
     │/qrcode_number│  │/racing_      │  │/racing_track_    │
     │              │  │obstacle_     │  │center_detection_ │
     │              │  │detection     │  │(go/back/s/n)     │
     └──────┬───────┘  └──────┬───────┘  └────────┬─────────┘
            │                 │                    │
            ▼                 ▼                    ▼
     ┌──────────────────────────────────────────────────────┐
     │                控制层 (Python/C++)                   │
     │ control_yolo   → /cmd_vel_yolo                      │
     │ control_resnet → /cmd_vel_resnet                    │
     │ control_master → /cmd_vel (最终输出)                 │
     └──────────────────────┬───────────────────────────────┘
                            │
                            ▼
                     ┌──────────────┐
                     │   底盘控制    │
                     │ (cmd_vel)    │
                     └──────────────┘
```

---

# 软件包概览

| 软件包 | 语言 | 功能说明 |
|---------|------|----------|
| `control` | Python | 主控制器、循迹控制、基于 YOLO 的避障控制 |
| `racing_control` | C++ | 底盘控制器（另一套实现），带障碍物过滤 |
| `racing_obstacle_detection_yolo` | C++ | 基于 YOLOv5 的障碍物检测（锥桶、停车牌、二维码等） |
| `racing_track_detection_resnet_go` | C++ | ResNet 赛道中心检测（前进模式） |
| `racing_track_detection_resnet_back` | C++ | ResNet 赛道中心检测（倒车模式） |
| `racing_track_detection_resnet_s` | C++ | ResNet 赛道中心检测 顺时针 |
| `racing_track_detection_resnet_n` | C++ | ResNet 赛道中心检测逆时针 |
| `qrcode` | C++ | 基于 zbar 的二维码识别（NV12 图像） |
| `qrcode_1080p_720p` | Python | 基于 pyzbar 的二维码识别（JPEG 图像） |
| `vision_language_model` | Python | 行人检测 + 视觉大模型（VLM）接口 |
| `origincar` | 混合 | 小车底层驱动、消息定义及描述文件 |

---

# ROS2 Topics

## 订阅 Topic

| Topic | 类型 | 说明 |
|--------|------|------|
| `/hbmem_img` | `HbmMsg1080P` | 共享内存 NV12 图像 |
| `/jpeg_img` | `CompressedImage` | JPEG 图像 |
| `/racing_obstacle_detection` | `PerceptionTargets` | YOLO 检测结果 |
| `/racing_track_center_detection_go` | `PerceptionTargets` | go |
| `/racing_track_center_detection_back` | `PerceptionTargets` | back |
| `/racing_track_center_detection_s` | `PerceptionTargets` | 顺时针 |
| `/racing_track_center_detection_n` | `PerceptionTargets` | 逆时针 |
| `/qrcode_number` | `Int32` | 二维码识别结果 |
| `/sign4return` | `Int32` | 模式切换信号 |

---

## 发布 Topic

| Topic | 类型 | 说明 |
|--------|------|------|
| `/cmd_vel` | `Twist` | 最终速度控制 |
| `/cmd_vel_yolo` | `Twist` | YOLO 避障控制 |
| `/cmd_vel_resnet` | `Twist` | 循迹控制 |
| `/p` | `Int32` | 停车信号（1=停车） |
| `/avoid_ing` | `Int32` | 避障状态 |
| `/vision_language_model` | `String` | VLM 图像描述 |

---

# 开源许可证

Apache-2.0

---

# 致谢

- Horizon Robotics（旭日机器人）BPU DNN Runtime
- YOLOv5（Ultralytics）
- zbar
- pyzbar（二维码识别）
