# px4-ros2-vla-bridge

PX4 ROS 2 VLA flight control validation workspace.

![PX4-ROS2-VLA bridge architecture](images/architecture.svg)

研究工作區：以 Vision-Language-Action (VLA) / VLM 步進控制為核心，透過 ROS 2 與 PX4 offboard 介面進行 SITL 模擬與實機飛控驗證。

> ⚠️ 飛行相關操作務必先完成 SITL 驗證，並遵循 `src/px4_vla_bridge/docs/` 的安全檢查清單。

## 實機與模擬照片

![UAV hardware and communication architecture](images/uav-hardware.jpg)

*UAV 硬體與通訊架構：Jetson Orin NX、Cube Orange+、TELEM1 + Micro XRCE-DDS、前向 USB 相機。*

| ROS 2 節點圖 | 系統流程 |
| --- | --- |
| ![ROS 2 node graph](images/ros2-node-graph.jpg) | ![System flow](images/system-flow.jpg) |

| Isaac Sim 模擬 | 深度避障 |
| --- | --- |
| ![Isaac Sim simulation](images/isaac-sim.jpg) | ![Depth-based obstacle avoidance](images/depth-obstacle.jpg) |

## 架構概覽

```text
VLM / VLA step decision
        │  (step command / waypoint)
        ▼
px4_vla_bridge (ROS 2)
  ├─ vlm_step_controller   步進控制、狀態機、安全門檻
  ├─ phase1_bridge         PX4 offboard 橋接
  └─ legacy_*              既有指令／遙測相容層
        │  (uXRCE-DDS / MAVLink)
        ▼
PX4 Autopilot (SITL 或實機)
```

## 目錄結構

| 路徑 | 說明 |
| --- | --- |
| `src/px4_vla_bridge/` | 主要 ROS 2 套件（ament_python） |
| `src/px4_vla_bridge/px4_vla_bridge/` | Python 模組：bridge、VLM step controller、waypoint、start gate、legacy 相容層 |
| `src/px4_vla_bridge/config/` | 參數設定：SITL / physical / physical-VLM / vlm_step_controller 等 profile |
| `src/px4_vla_bridge/launch/` | Launch 檔（bridge、VLM step、legacy） |
| `src/px4_vla_bridge/docs/` | 架構、操作手冊、實機檢查清單、Phase 1 驗證紀錄 |
| `src/px4_vla_bridge/test/` | 單元測試（schema、state、controller、waypoint 等） |
| `deploy/systemd/` | systemd 服務單元（agent / bridge / uxrce） |
| `tools/` | SITL 與實機輔助腳本 |
| `images/` | 架構示意圖 |

詳細節點、topic 與參數說明請見套件文件：[`src/px4_vla_bridge/README.md`](src/px4_vla_bridge/README.md)

## 快速開始

前置需求：ROS 2、PX4 SITL（或實機）、uXRCE-DDS Agent。實際版本與環境請以 `docs/` 操作手冊為準。

```bash
# 建置
colcon build --packages-select px4_vla_bridge
source install/setup.bash

# 啟動（範例，profile 依 config/ 選擇 SITL 或 physical）
ros2 launch px4_vla_bridge vlm_step.launch.py
```

## 測試

```bash
colcon test --packages-select px4_vla_bridge
colcon test-result --verbose
```

## 安全與敏感資訊

- 切勿提交密鑰、憑證、`.env` 或個人設定；`.gitignore` 已忽略 `.env*`、`*.pem`、`*.key`、`credentials.json`、`secrets/` 等。
- 實機飛行前請完成 `src/px4_vla_bridge/docs/` 中的 physical checklist，並確認 offboard 安全門檻（start gate）與失效保護設定。

## 授權

Apache License 2.0，見 [`LICENSE`](LICENSE)。

## Optimization notes (2026-12-27)
- Added `validation.py`: rejects bool/NaN/inf numeric inputs.
- `WaypointTarget` validates finite fields; `horizontal_distance_m` rejects NaN.
- `StabilityGate` requires a positive int cycle count; dataclasses use `slots=True`.
- Pure-logic tests: 267 passed. ROS-dependent tests require rclpy/px4_msgs.
