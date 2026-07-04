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
| `racing_track_detection_resnet_s` | C++ | ResNet 赛道中心检测（S 弯模式） |
| `racing_track_detection_resnet_n` | C++ | ResNet 赛道中心检测（N 弯模式） |
| `qrcode` | C++ | 基于 zbar 的二维码识别（NV12 图像） |
| `qrcode_1080p_720p` | Python | 基于 pyzbar 的二维码识别（JPEG 图像） |
| `vision_language_model` | Python | 行人检测 + 视觉大模型（VLM）接口 |
| `origincar` | 混合 | 小车底层驱动、消息定义及描述文件 |

---

# 模块说明

## 1. Control（Python）

由三个节点协同工作，共同输出最终速度控制命令。

### control_master

中央控制节点。

功能：

- 订阅 `/cmd_vel_yolo`（避障控制）
- 订阅 `/cmd_vel_resnet`（循迹控制）
- 发布最终 `/cmd_vel`
- 根据二维码控制避障动作
- 接收停车信号（P 信号）实现紧急停车

---

### control_resnet

赛道循迹控制节点。

功能：

- 订阅四种赛道检测结果：
  - go
  - back
  - s
  - n
- 根据二维码自动切换对应模式
- 使用类似 PD 控制算法进行循迹

主要参数：

- `kp_line`
- `v_line`

---

### control_yolo

YOLO 避障控制节点。

负责处理：

- 锥桶（zt）
- 停车牌（p）
- 二维码

输出：

- 避障方向
- `/cmd_vel_yolo`

---

## 2. Racing Control（C++）

控制层的另一套实现。

主要功能：

- 根据类别及置信度过滤障碍物
- 根据 `y_stop_p` 判断停车牌
- 带偏置补偿的循迹控制
- 支持 `/sign4return` 模式切换

---

## 3. YOLOv5 障碍物检测（C++）

基于 Horizon Robotics BPU 加速推理。

输入：

- NV12 图像（共享内存或 ROS Topic）

输出：

- `/racing_obstacle_detection`

默认检测类别：

- construction_cone（交通锥）

配置文件可设置：

- 模型路径
- Anchor
- 类别名称

---

## 4. ResNet 赛道检测（C++）

共有四个节点，仅 Topic 名称不同，用于不同赛道模式。

每个节点完成：

1. 裁剪输入图像（默认 119~479 行）
2. 使用 ResNet 推理赛道中心
3. 输出归一化坐标

---

## 5. 二维码识别

提供两种实现方式。

### C++（zbar）

特点：

- 直接处理 NV12 图像
- 发布 Int32

编码定义：

```
3 = 顺时针
4 = 逆时针
```

---

### Python（pyzbar）

特点：

- 处理 JPEG 图像
- 利用 YOLO 检测结果裁剪 ROI
- 再进行二维码识别

---

## 6. Vision Language Model（视觉大模型）

功能：

- 根据 YOLO 检测行人
- 裁剪 ROI
- 压缩图片
- 调用外部 VLM API
- 返回图像描述

支持参数：

- `vlm_api_key`
- `VLM_API_KEY`

- `vlm_base_url`
- `VLM_BASE_URL`

- `vlm_model`
- `VLM_MODEL`

---

# ROS2 Topics

## 订阅 Topic

| Topic | 类型 | 说明 |
|--------|------|------|
| `/hbmem_img` | `HbmMsg1080P` | 共享内存 NV12 图像 |
| `/jpeg_img` | `CompressedImage` | JPEG 图像 |
| `/racing_obstacle_detection` | `PerceptionTargets` | YOLO 检测结果 |
| `/racing_track_center_detection_go` | `PerceptionTargets` | 前进赛道中心 |
| `/racing_track_center_detection_back` | `PerceptionTargets` | 后退赛道中心 |
| `/racing_track_center_detection_s` | `PerceptionTargets` | S 弯赛道中心 |
| `/racing_track_center_detection_n` | `PerceptionTargets` | N 弯赛道中心 |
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

# 快速开始

## 编译

```bash
colcon build --packages-select control racing_control racing_obstacle_detection_yolo
```

---

## 启动控制系统

```bash
ros2 launch control control.launch.py
```

---

## 启动赛道检测（前进模式）

```bash
ros2 launch racing_track_detection_resnet_go racing_track_detection_resnet.launch.py
```

---

## 启动 YOLO 障碍物检测

```bash
ros2 run racing_obstacle_detection_yolo racing_obstacle_detection_yolo
```

---

# 参数配置

可以通过 Launch 文件或动态参数修改。

例如：

## 修改循迹参数

```bash
ros2 param set /control_resnet kp_line 0.008
ros2 param set /control_resnet v_line 1.0
```

---

## 设置 VLM API

```bash
ros2 param set /person_vision_language_node vlm_api_key "your-key"

ros2 param set /person_vision_language_node vlm_base_url "https://api.example.com/v1"
```

---

# 开源许可证

Apache-2.0

---

# 致谢

- Horizon Robotics（旭日机器人）BPU DNN Runtime
- YOLOv5（Ultralytics）
- zbar
- pyzbar（二维码识别）