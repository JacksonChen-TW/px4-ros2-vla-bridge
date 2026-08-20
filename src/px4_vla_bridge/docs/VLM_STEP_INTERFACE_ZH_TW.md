# VLM 單步飛控介面

## 1. 目的

本文件定義 VLM 程式與 PX4 VLM 單步飛控 Controller 之間的 ROS 2 介面。

目前支援的避障動作如下：

- `forward`（前進）
- `left`（向左）
- `right`（向右）
- `end`（結束避障並返回任務模式）

每一筆移動指令都代表一次相對於機身方向的水平移動：

- 移動距離：1 公尺
- 標稱速度：每秒 1 公尺
- 高度：維持不變
- 航向：維持不變

每一個單步動作完成後，Controller 會在 Offboard 模式下維持固定位置懸停。VLM 必須先等待飛控回傳單步完成狀態，才能擷取下一張影像並發布下一筆指令。

## 2. 目前測試範圍

目前這套 Controller 的目標，是驗證 VLM 引導的單步避障飛行是否可行。

目前測試範圍包括：

1. PX4 已解鎖，並從 `AUTO.MISSION` 模式開始。
2. 請求啟動 VLM Session。
3. 從 `AUTO.MISSION` 切換至 Offboard 模式。
4. 在 VLM 執行推論期間維持固定位置懸停。
5. 執行一筆單步移動指令。
6. 完成移動後再次維持固定位置懸停。
7. 重複以上流程，直到 VLM 發布 `end`。
8. 切回 `AUTO.MISSION`。

下列項目仍需等待實體 PX4 硬體恢復後進行驗證：

- 切回 `AUTO.MISSION` 後，實際 Mission item 的續飛行為
- 真實飛機的單步移動精度
- 真實 estimator 與位置 setpoint 的容許誤差
- RC 人工接管與 PX4 Offboard-loss 行為
- Jetson 上的 TELEM1 與 Micro XRCE-DDS 通訊

## 3. ROS 2 介面

| 方向 | 名稱 | 型別 | 功能 |
|---|---|---|---|
| 操作者到 Controller | `/vlm/start_session` | `std_srvs/srv/Trigger` | 啟動 Offboard VLM Session |
| VLM 到 Controller | `/vlm/result` | `std_msgs/msg/String` | 以 JSON 格式發布一筆 VLM 指令 |
| Controller 到 VLM | `/vlm/step_status` | `std_msgs/msg/String` | 回報指令完成或失敗 |
| Controller 到 VLM | `/vlm/controller_status` | `std_msgs/msg/String` | 發布目前 Controller 狀態快照 |

VLM 相關 topics 使用 Reliable、Volatile 的 ROS 2 QoS，History depth 為 10。

## 4. Controller 狀態

| 狀態 | 說明 |
|---|---|
| `MISSION` | 預期 PX4 目前處於 `AUTO.MISSION` |
| `REQUEST_OFFBOARD` | Controller 正在預先串流 setpoint，並請求切換至 Offboard |
| `WAITING_VLM` | 飛機正在 Offboard 固定位置懸停，可接受 VLM 的下一筆決策 |
| `EXECUTING_STEP` | Controller 正在執行一筆移動指令 |
| `REQUEST_MISSION` | Controller 已收到 `end`，正在請求切回 `AUTO.MISSION` |
| `ERROR` | Controller 發生執行期間的安全或控制錯誤 |

正常狀態流程如下：

```text
MISSION
-> REQUEST_OFFBOARD
-> WAITING_VLM
-> EXECUTING_STEP
-> WAITING_VLM
-> REQUEST_MISSION
-> MISSION
```

## 5. 啟動 VLM Session

操作者或任務協調程式使用以下 service 啟動 Session：

```bash
ros2 service call \
  /vlm/start_session \
  std_srvs/srv/Trigger \
  "{}"
```

Controller 只有在下列條件全部成立時才會接受 Session：

- `execution_enabled=true`
- Controller 狀態為 `MISSION`
- PX4 telemetry 有效且未過期
- 飛機已解鎖
- PX4 處於 `AUTO.MISSION`

成功回覆範例：

```text
success: true
message: VLM session accepted. Wait for controller state WAITING_VLM.
```

Service 回覆成功後，VLM 不可立刻開始推論。VLM 必須等待 `/vlm/controller_status` 出現：

```json
{
  "state": "WAITING_VLM",
  "ready_for_vlm": true
}
```

## 6. VLM 取像與推論時機

VLM 必須遵守以下握手流程：

1. 等待 `ready_for_vlm=true`。
2. 丟棄進入 `WAITING_VLM` 以前取得的舊畫面。
3. 擷取一張最新影像。
4. 執行一次 VLM 推論。
5. 發布一筆單步動作指令。
6. 等待相同 `command_id` 的 `/vlm/step_status`。
7. 收到 `completed` 後，再次等待 `ready_for_vlm=true`。
8. 擷取下一張最新影像並重複流程。

VLM 在 `EXECUTING_STEP` 期間不可連續發布新的動作指令，也不可使用飛機移動期間取得的舊影像作為下一次推論輸入。

## 7. VLM 指令格式

Topic：

```text
/vlm/result
```

型別：

```text
std_msgs/msg/String
```

JSON 格式：

```json
{
  "command_id": 1,
  "suggested_move": "right"
}
```

欄位規則：

- `command_id` 必須是大於零的整數。
- `suggested_move` 必須是以下其中之一：
  - `forward`
  - `left`
  - `right`
  - `end`
- JSON 可以包含其他 VLM 欄位，但 Controller 會忽略未使用的欄位。

指令範例：

```json
{"command_id":1,"suggested_move":"forward"}
```

```json
{"command_id":2,"suggested_move":"left"}
```

```json
{"command_id":3,"suggested_move":"right"}
```

```json
{"command_id":4,"suggested_move":"end"}
```

## 8. command_id 規則

VLM 必須使用持續遞增的 `command_id`：

```text
1, 2, 3, 4, ...
```

Controller 的重送與衝突處理規則如下：

| 情況 | Controller 行為 |
|---|---|
| 相同 active ID、相同動作 | 視為重送，不會再次移動 |
| 已完成 ID、相同動作 | 重新發布快取的狀態 |
| 相同 ID、不同動作 | 回覆 `command_id_conflict` |
| ID 小於或等於最近接受的 ID | 回覆 `stale_command_id` |

Controller 會保留最近 32 筆指令狀態。

在同一個 Controller Session 中，VLM 程式重新啟動後不可把 `command_id` 重設為 1；必須延續大於最近已接受 ID 的值。
