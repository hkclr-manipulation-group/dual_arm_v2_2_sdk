# Dual Arm V2.2 控制 API 参考

**版本**：基于 `control_api_draft_20260902v1`，合并 2026 年新接口  
**命名空间**：`dual_arm_v2_2_sdk`  
**头文件**：

- C++：[`cpp/include/control_api.h`](../cpp/include/control_api.h)
- C：[`c/include/dual_arm_control_api.h`](../c/include/dual_arm_control_api.h)

**配置路径**：构造时传入 `cuarm_configuration/dual_v2_2` 目录（含 `config.yaml`）。

**Python**：同一套 `ControlApi`，见 [第 14 节](#14-python)。

---

## 1. 概述

SDK 通过 UDP 与 `rt_control` 通信：

- 从 `panel.ip:port` 接收关节/系统状态
- 向 `rt_control.ip:port` 发送运动与夹爪指令

**单位约定**：

- 关节角度、速度、限位：**弧度（rad）**
- 夹爪 position / speed / force：**归一化整数**（见第 10 节）

**关节组与向量顺序**：

| `Group` | 对应机械臂索引 | 关节数（典型 dual_v2_2） | 向量顺序 |
|---------|----------------|--------------------------|----------|
| `LEFT_ARM` | arm 0 | 7 | 左臂 7 关节 |
| `HEAD` | arm 1 | 2 | 头部 2 关节 |
| `RIGHT_ARM` | arm 2 | 7 | 右臂 7 关节 |
| `ALL` | 0 + 1 + 2 | 16 | **左(7) + 头(2) + 右(7)** |
| `ELEVATOR` | — | — | **暂不支持** |

---

## 2. 公共类型

### 2.1 `Group`

```cpp
enum class Group : uint8_t {
    ALL = 1,
    LEFT_ARM = 2,
    RIGHT_ARM = 3,
    HEAD = 4,
    ELEVATOR = 5,
};
```

C 对应：`dual_arm_group_t`（`DUAL_ARM_GROUP_*`）。

### 2.2 `RetCode`

| 值 | 名称 | 含义 |
|----|------|------|
| `0` | `SUCCESS` | 成功 |
| `1` | `CONTROLLER_ERROR` | 控制器拒绝；参数错误或机械臂状态异常 |
| `-1` | `SEND_FAILED` | UDP 发送失败 |
| `-2` | `RECEIVE_FAILED` | 未收到有效状态或接收失败 |
| `-3` | `PARSE_FAILED` | 返回值解析失败 |
| `-4` | `TIMEOUT` | 等待控制器确认或运动到位超时（低跟随 `move_joint` / `move_line` / 阻塞夹爪） |
| `-5` | `TARGET_OUT_OF_RANGE` | 关节软限位或平面墙检查失败 |
| `-6` | `LINEAR_PATH_FAILED` | MoveL 的目标或路径采样点逆运动学求解失败 |

C 对应：`dual_arm_ret_code_t`（`DUAL_ARM_RET_*`）。  
辅助函数：`dual_arm_ret_code_name()`、`dual_arm_control_api_last_error()`。

### 2.3 `State`（单关节使能状态）

| 值 | 名称 | 含义 |
|----|------|------|
| `0` | `SHUTDOWN` | 未使能 |
| `1` | `OPERATIONAL` | 已使能 |
| `2` | `ERROR` | 系统错误 |

`get_group_state` 按组内关节顺序返回与关节数相同长度的 `State` 向量。

---

## 3. 对象生命周期

### C++

```cpp
explicit ControlApi(const std::string& config_prefix_path);
~ControlApi();  // 自动 stop_dual_arm_streaming()、stop_dual_arm_tool_line_auto_flush()
```

### C

```c
dual_arm_control_api_t* dual_arm_control_api_create(const char* config_prefix_path);
void dual_arm_control_api_destroy(dual_arm_control_api_t* api);
```

**注意**：首次调用运动/读状态前，应等待 `get_joint()` 返回 `SUCCESS`（表示已收到 `rt_control` 状态）。

---

## 4. 组使能

### `set_group`

```cpp
RetCode set_group(Group group, bool enable);
```

| 参数 | 说明 |
|------|------|
| `group` | 目标组（`ALL` / `LEFT_ARM` / `RIGHT_ARM` / `HEAD`） |
| `enable` | `true` 使能远程控制；`false` 关闭 |

使能时会下发 settings 包，并以**当前反馈位姿**作为首帧目标，避免零位指令。

C：`dual_arm_set_group(api, group, enable)`（`enable` 为 `int` 0/1）。

---

## 5. 关节运动：`move_joint`（单次发包）

```cpp
RetCode move_joint(Group group,
                   const std::vector<float>& joints,
                   bool follow = false,
                   uint8_t trajectory_mode = 0,
                   uint16_t radio = 0,
                   uint16_t speed_ratio = 0);
```

| 参数 | 说明 |
|------|------|
| `group` | 目标组 |
| `joints` | 目标关节角（rad），长度须等于该组关节总数 |
| `follow` | `true` 高跟随；`false` 低跟随（quintic 单点） |
| `trajectory_mode` | 仅 `follow=true` 时有效，见下表 |
| `radio` | 曲线拟合 / 滤波平滑系数 |
| `speed_ratio` | 仅 `follow=false` 时有效。`0` 使用 100% 关节速度软限位；`1..100` 按百分比缩放该限位。大于 100 返回 `CONTROLLER_ERROR`。高跟随忽略此参数 |

**行为**：

- 未选中的 arm 组保持**当前反馈位姿**（`hold_unselected_groups`）
- `follow=true`：**非阻塞**，发包后立即返回，调用方须维持 **≤10 ms** 发包周期。高跟随没有“这一段走完”的事件，不能阻塞到位。`speed_ratio` 不改变线上的速度比例（仍为 1）
- `follow=false`：先等控制器 ACK（约 200 ms），再阻塞到各指令关节反馈与目标差 **≤ 0.5°** 且连续 3 次（20 ms 采样）。30 s 内未到位返回 `TIMEOUT`；跟踪故障或 `system_state == kError` 返回 `CONTROLLER_ERROR`。计划时长仍是 `config.yaml` 的 `panel.general.acc_time`；`speed_ratio` 只降低允许的峰值速度。路程大、`acc_time` 放不下时，规划器按缩放后的软限位把时间拉长

### 高跟随模式映射

| `follow` | `trajectory_mode` | rt_control 模式 | 插值 | `radio` 范围与作用 |
|----------|-------------------|-----------------|------|-------------------|
| `false` | — | `kSinglePoint` | `kQuintic` | 低跟随。时长为 `config.yaml` 的 `acc_time`；峰值速度上限为软限位 × `speed_ratio/100`（`speed_ratio=0` 即 ×1） |
| `true` | `0` | `kSinglePoint` | `kDirect` | 完全透传 |
| `true` | `1` | `kSinglePoint` | `kQuintic` | **0..100**，越大曲线拟合越平滑（acc_time ≈ 10 ms..1.01 s） |
| `true` | `2` | `kRawSinglePoint` | `kNone` + 低通 | **0..999**，截止频率对数映射 20 Hz..1 Hz |

滤波截止频率：

```text
cutoff_hz = 20 * (1/20)^(radio/999)
```

C：`dual_arm_move_joint(api, group, joints, joint_count, follow, trajectory_mode, radio, speed_ratio)`。高跟随传 `speed_ratio = 0`。

---

## 5.1 笛卡尔直线：`move_line`（MoveL / `kTaskLine`）

```cpp
RetCode move_line(Group group,
                  const std::vector<float>& target_tool_pose,
                  uint16_t speed_ratio = 50,
                  float acc_time = 0.0f);

std::tuple<RetCode, std::vector<float>> get_tool_pose(Group group) const;
```

| 参数 | 说明 |
|------|------|
| `group` | `LEFT_ARM` / `RIGHT_ARM` / `ALL`（`HEAD` 不支持） |
| `target_tool_pose` | 每臂 7 个数：`x,y,z`（m）+ `qw,qx,qy,qz`；单臂 7 个，`ALL` 为左 7 + 右 7，共 14 个 |
| `speed_ratio` | 0..100，映射到 `interpolation_speed_ratio` |
| `acc_time` | 加速时间（s）；0 表示用 `config.yaml` 默认值 |

**行为**（与 `dual_arm_sdk` 的 `moveToolLine` 一致）：

- 从 `PlannerState::ToolPose` 读当前位姿，计算相对增量写入 `TaskCmdDeg`
- 未参与运动的 arm：`TaskCmdDeg = 0`（保持不动）
- `motion_type = kTaskLine`。控制器 ACK 之后继续阻塞，直到各指令臂末端与目标的位置差 **≤ 0.5 mm**、姿态差 **≤ 0.1°**，并连续 3 次（20 ms 采样）。30 s 内未到位返回 `TIMEOUT`。跟踪故障或 `system_state == kError` 返回 `CONTROLLER_ERROR`
- **关节 streaming 或 Tool MoveL auto flush 激活时**返回 `CONTROLLER_ERROR`
- MoveL 任一采样点越过配置的平面墙，返回 `TARGET_OUT_OF_RANGE (-5)`；逆运动学求解失败，返回 `LINEAR_PATH_FAILED (-6)`。SDK 收到规划失败后立即返回，不等待 30 秒。

C：

- `dual_arm_move_line(api, group, pose, pose_count, speed_ratio, acc_time)`
- `dual_arm_get_tool_pose(api, group, out_pose, capacity, &count)`

示例：`examples/cpp/test_move_line.cpp`、`examples/c/test_move_line.c`。

### 末端位姿目标：`move_pose`（`kTask`）

`move_pose(group, target_tool_pose, speed_ratio=50, acc_time=0.0)` 提供 C++ 和 Python 接口，参数格式与 `move_line` 相同。RT 先计算目标 TCP 位姿的终点逆解，再做关节空间插值，因此 TCP 的运动路径可能是曲线。速度比例作用于关节速度上限。接口阻塞等待实际 TCP 到位，终点逆解失败时返回 `TARGET_OUT_OF_RANGE`。

C 接口为 `dual_arm_move_pose(api, group, pose, pose_count, speed_ratio, acc_time)`。单臂的 `pose_count` 为 7，`DUAL_ARM_GROUP_ALL` 为 14，按左臂、右臂顺序排列。终点逆解失败时返回 `DUAL_ARM_RET_TARGET_OUT_OF_RANGE`。

---

## 5.2 独立双臂 MoveL：缓存 + 合包（低跟随）

与第 5.1 节 `move_line` 相同的 `kTaskLine` + quintic，但这里只阻塞到控制器 ACK，不等末端到位。`move_line` 本身会等到位。目标按**左/右分别写入 SDK 缓存**，再合并为**一个 UDP 包**里的左右 `TaskCmd`。适用于「不想一次构造 `ALL` 的 14 维向量、又希望左右在同一时刻各走一条直线」的场景。

**位姿格式**（与 `get_tool_pose` / `move_line` 一致，每臂 7 个数）：

```text
x, y, z (m), qw, qx, qy, qz
```

**使用前建议**：

- 使能 `LEFT_ARM`、`RIGHT_ARM`；MoveL 执行期间建议 **`set_group(HEAD, false)`**（与 `test_move_line` 一致）。
- `acc_time` 建议显式传入（如 `3.0f`）；传 `0` 会使用 `config.yaml` 里 `panel.general.acc_time`（可能偏大）。
- 与 **关节** `start_dual_arm_streaming` **互斥**：一方激活时，另一方 `start_*` 返回 `CONTROLLER_ERROR`。

两种用法二选一：**手动 flush**（无后台线程）或 **auto flush**（后台 coalesce + 阻塞下发）。

### 5.2.1 `set_left_tool_line_target` / `set_right_tool_line_target`

```cpp
RetCode set_left_tool_line_target(const std::vector<float>& tool_pose);   // 7 floats
RetCode set_right_tool_line_target(const std::vector<float>& tool_pose);  // 7 floats
```

| 项 | 说明 |
|----|------|
| 作用 | 仅更新 SDK 内 **Tool 目标 cache**（arm 0 / arm 2），**不发送** UDP |
| 长度 | 必须为 7；否则 `CONTROLLER_ERROR` |
| 未收到状态 | `RECEIVE_FAILED` |

在 **auto flush 已启动** 时，每次 set 成功会唤醒后台线程；在 `coalesce_ms` 窗口内连续 set 左、右，通常会被 **合并为一次** MoveL。

C：`dual_arm_set_left_tool_line_target` / `dual_arm_set_right_tool_line_target`（`tool_pose` 指针 + `pose_count==7`）。

### 5.2.2 `flush_tool_line_command`（手动合包，无后台线程）

```cpp
RetCode flush_tool_line_command(uint16_t speed_ratio = 50, float acc_time = 0.0f);
```

| 项 | 说明 |
|----|------|
| 作用 | 用当前 cache 计算左右 Task 增量，发 **一包** MoveL，**阻塞**等待 ACK |
| 前提 | **未**调用 `start_dual_arm_tool_line_auto_flush`；若 auto flush 在跑，返回 `CONTROLLER_ERROR` |
| 未 dirty 的臂 | **反馈 hold**（用当前 `ToolPose` 作目标，增量≈0，该臂不动） |

典型顺序：

```cpp
api.set_left_tool_line_target(left_pose);
api.set_right_tool_line_target(right_pose);
api.flush_tool_line_command(25, 3.0f);
```

等价于一次 `move_line(Group::ALL, 左7+右7, …)` 的合包效果，但目标可在两次 set 之间分别计算。

### 5.2.3 `reset_tool_line_target_cache`

```cpp
void reset_tool_line_target_cache();
```

清空 Tool cache 有效标志与 dirty 标记；下次 set / flush / start auto flush 前会从 **当前反馈** 重新初始化 cache。手动 flush 流程中若需丢弃旧目标，可先 reset 再 set。

C：`dual_arm_reset_tool_line_target_cache`。

### 5.2.4 `start_dual_arm_tool_line_auto_flush`

```cpp
RetCode start_dual_arm_tool_line_auto_flush(uint16_t speed_ratio = 50,
                                            float acc_time = 0.0f,
                                            int coalesce_ms = 10);
```

| 参数 | 说明 |
|------|------|
| `speed_ratio` | 0..100，同 `move_line` |
| `acc_time` | 加速时间（s）；0 → config 默认 |
| `coalesce_ms` | 0..500；收到 set 通知后额外等待，便于连续 `set_left` + `set_right` 合成 **一发**；默认 10 ms |

**行为**：

- 启动后台线程；之后每次 `set_left/right_tool_line_target` 触发 coalesce，再调用 `send_task_with_ack`（**低跟随、阻塞到该包 ACK**，不是末端到位）。
- 本周期 **未 set 的左/右臂**：**sticky**——保持 cache 中上次目标（与关节 streaming 类似，而非 flush 的 feedback hold）。
- 首次启动会从反馈同步 cache；与关节 streaming 或重复 start 互斥时返回 `CONTROLLER_ERROR`。

C：`dual_arm_start_dual_arm_tool_line_auto_flush(api, speed_ratio, acc_time, coalesce_ms)`。

### 5.2.5 `stop_dual_arm_tool_line_auto_flush` / `is_dual_arm_tool_line_auto_flush`

```cpp
void stop_dual_arm_tool_line_auto_flush();
bool is_dual_arm_tool_line_auto_flush() const;
```

停止后台线程；析构 `ControlApi` 时自动调用。`is_dual_arm_tool_line_auto_flush()` 为 `true` 表示 auto flush 线程在运行。

C：`dual_arm_stop_dual_arm_tool_line_auto_flush`、`dual_arm_is_dual_arm_tool_line_auto_flush`（返回 0/1）。

### 5.2.6 典型用法（auto flush，推荐）

与 `examples/cpp/dual_arm_independent_move_line.cpp` 一致：

```cpp
// 1. 使能 L/R，关 HEAD，可选 set_joint_max_speed
api.start_dual_arm_tool_line_auto_flush(25, 3.0f, 15);

// 2. 去程：连续 set，SDK 合并为一包 MoveL（阻塞直到 ack 完成）
api.set_left_tool_line_target(left_target);
api.set_right_tool_line_target(right_target);
// 应用层可用 get_tool_pose 轮询到位，或等待下一段 set 前上一段已在 auto flush 内阻塞完成

// 3. 回程：再 set 一次
api.set_left_tool_line_target(left_start);
api.set_right_tool_line_target(right_start);

api.stop_dual_arm_tool_line_auto_flush();
```

**注意**：auto flush 在 `send_task_with_ack` 期间会占住 SDK 下发路径；下一段 set 会在上一段 ACK 完成后才被处理（coalesce 只合并**同一次触发窗口**内的左右 set，不排队多段运动）。

### 5.2.7 与 `move_line` / 关节 API 对比

| 方式 | 如何指定左右目标 | 发包 | 未更新臂 |
|------|------------------|------|----------|
| `move_line(ALL, 14)` | 一次向量 | 1 包，阻塞 ACK | 头/非目标臂 Task=0 |
| `set_*` + `flush_tool_line_command` | 分两次 set | 1 包，阻塞 ACK | **反馈 hold** |
| `set_*` + **auto flush** | 分两次 set（可异步写目标） | coalesce 后 1 包，阻塞 ACK | **sticky** 上次 cache |
| `move_line(LEFT/RIGHT, 7)` | 单臂 | 1 包，只动一臂 | 另一臂 Task=0 |

**互斥**：auto flush 激活时不可用 `move_line`、`move_joint`、`flush_joint_command`、`flush_tool_line_command`（返回 `CONTROLLER_ERROR`）。

---

## 6. 关节运动：合并发包（Coalesced Flush）

适用于**同一控制周期内**更新左/右（或头）目标，**只发一个 UDP 包**。

### 6.1 `set_joint_target`

```cpp
RetCode set_joint_target(Group group, const std::vector<float>& joints);
```

仅更新 SDK 内部 **joint target cache**，**不发送** UDP。

### 6.2 `flush_joint_command`

```cpp
RetCode flush_joint_command(bool follow = false,
                            uint8_t trajectory_mode = 0,
                            uint16_t radio = 0);
```

将 cache 写入 `JointCmd` 并发送一包。参数语义同 `move_joint` 的 `follow/trajectory_mode/radio`。

**未在本周期 `set_joint_target` 的 arm**（`arm_target_dirty[arm]==false`）：flush 时用**当前反馈位姿**填充（feedback hold）。

### 6.3 `reset_joint_target_cache`

```cpp
void reset_joint_target_cache();
```

清空 cache 有效标志与 dirty 标记；下次 flush 前会从反馈重新初始化 cache。

### 典型用法（100 Hz 双臂）

```cpp
api.set_joint_target(Group::LEFT_ARM,  left_joints);
api.set_joint_target(Group::RIGHT_ARM, right_joints);
api.flush_joint_command(true, 2, 999);  // 每 10 ms 一次
```

示例：`examples/cpp/test_dual_arm_100hz_follow.cpp` 模式 **`both-flush`**。

C：`dual_arm_set_joint_target`、`dual_arm_flush_joint_command`、`dual_arm_reset_joint_target_cache`。

---

## 7. 关节运动：独立双臂 Streaming

适用于**左/右在不同线程或异步循环**中各自更新目标；SDK 内部线程按固定频率发包，**无需用户每周期 flush**。

### 7.1 `set_left_joint_target` / `set_right_joint_target`

```cpp
RetCode set_left_joint_target(const std::vector<float>& joints);   // 7 rad
RetCode set_right_joint_target(const std::vector<float>& joints);  // 7 rad
```

仅更新对应臂 cache，不发送。

### 7.2 `start_dual_arm_streaming`

```cpp
RetCode start_dual_arm_streaming(bool follow = true,
                                 uint8_t trajectory_mode = 2,
                                 uint16_t radio = 999,
                                 int hz = 100);
```

| 参数 | 默认 | 说明 |
|------|------|------|
| `follow` | `true` | 高跟随 |
| `trajectory_mode` | `2` | 推荐滤波模式 |
| `radio` | `999` | 滤波平滑（最柔） |
| `hz` | `100` | 内部发送频率（1..1000） |

启动前会从当前反馈初始化 cache。若已在 streaming，返回 `CONTROLLER_ERROR`。

### 7.3 `stop_dual_arm_streaming` / `is_dual_arm_streaming`

```cpp
void stop_dual_arm_streaming();
bool is_dual_arm_streaming() const;
```

析构时自动 `stop`。

### 与 Coalesced Flush 的行为差异

| 场景 | Coalesced Flush | Independent Streaming |
|------|-----------------|------------------------|
| 本周期未更新的左/右臂 | **反馈 hold** | **保持上次目标**（sticky） |
| 头部未更新 | 反馈 hold | 反馈 hold |
| 发包方式 | 用户调用 `flush_joint_command` | SDK 内部线程 `@hz` |
| 典型场景 | 单线程 100 Hz 同步双臂 | 双臂异步任务（如抓蓝莓） |

示例：`test_dual_arm_100hz_follow` 模式 **`both-stream`**。

C：`dual_arm_set_left_joint_target`、`dual_arm_set_right_joint_target`、`dual_arm_start_dual_arm_streaming`、`dual_arm_stop_dual_arm_streaming`、`dual_arm_is_dual_arm_streaming`。

---

## 8. 状态读取

### 8.1 `get_joint`

```cpp
std::tuple<RetCode, std::vector<float>> get_joint(Group group) const;
```

返回当前关节角（rad）。

### 8.2 `get_joint_velocity`

```cpp
std::tuple<RetCode, std::vector<float>> get_joint_velocity(Group group) const;
```

返回当前关节角速度（rad/s）。

### 8.3 `get_group_state`

```cpp
std::tuple<RetCode, std::vector<State>> get_group_state(Group group) const;
```

C：`dual_arm_get_joint`、`dual_arm_get_joint_velocity`、`dual_arm_get_group_state`。

---

## 9. 关节限位与速度

### 9.1 `set_joint_max_speed`

```cpp
std::vector<float> set_joint_max_speed(Group group,
                                       const std::vector<float>& joint_limit);
```

设置关节最大速度（rad/s，取绝对值），下发至 `rt_control`。成功返回原 `limits`；失败返回空向量。

### 9.2 `set_joint_max_acc`（暂未下发）

```cpp
std::vector<float> set_joint_max_acc(Group group,
                                     const std::vector<float>& joint_limit);
```

**当前仅 SDK 本地缓存**，不发送到 `rt_control`。  
加速度限位请在 `config.yaml` → `robot.arm[].safety.joint_soft_limit.acceleration` 配置。

### 9.3 `get_joint_max_limit` / `get_joint_min_limit`

```cpp
std::vector<float> get_joint_max_limit(Group group) const;
std::vector<float> get_joint_min_limit(Group group) const;
```

返回算法软限位（rad）。

---

## 9.4 示教模式（重力补偿拖动）

```cpp
RetCode start_teach_mode(bool gravity_comp = true);
RetCode stop_teach_mode();
```

- `gravity_comp == true`：力矩模式 + `motion_type = kControlAlgorithm` + `control_algorithm = kGravity`，由 RT 做重力补偿，便于手拖采点。
- `gravity_comp == false`：力矩模式、零力矩，臂在重力下自由下垂。
- 进入/退出前会自动停止关节与 MoveL 流式发送。
- 需在 `robot.arm[].force_control.gravity` 中配置有效 `ratio` / `kd`。
- 采点与回放示例：`examples/cpp| c/teach_and_playback` → `teach_replay`（同一 `teach_points.txt` 格式，单位为度）。

C API：`dual_arm_start_teach_mode(api, gravity_comp)`、`dual_arm_stop_teach_mode(api)`。

---

## 10. 夹爪 API

路径：`SDK → UDP → rt_control → CAN → RMD V4`

`LEFT_ARM` → `gripperL`，`RIGHT_ARM` → `gripperR`。

### 10.1 归一化量纲

| 量 | 范围 | 物理映射 |
|----|------|----------|
| `position` | 0..1000 | 张开(0) .. 闭合(1000) |
| `speed` | 1..1000 | 0.36 .. 360 deg/s |
| `force` | 1..1000 | 0.001 .. 1.0 Nm |

宏定义见 [`cpp/include/gripper_config.h`](../cpp/include/gripper_config.h)。

### 10.2 `set_gripper_config`

```cpp
RetCode set_gripper_config(Group group,
                           uint16_t speed,
                           uint16_t force,
                           bool block,
                           int timeout);
```

| 参数 | 说明 |
|------|------|
| `group` | 仅 `LEFT_ARM` / `RIGHT_ARM` |
| `speed` | 1..1000 |
| `force` | 1..1000 |
| `block` | `true` 阻塞至到位或超时；`false` 非阻塞 |
| `timeout` | 阻塞模式等待秒数（须 > 0） |

### 10.3 `set_gripper_position`

```cpp
RetCode set_gripper_position(Group group,
                             uint16_t position,
                             bool block,
                             int timeout);
```

`position`：0..1000。

### 10.4 `get_gripper_state`

```cpp
std::tuple<RetCode, std::unordered_map<std::string, uint16_t>>
get_gripper_state(Group group) const;
```

返回字段示例：`position`、`force`、`speed`（均为 uint16_t）。

C 结构体：`dual_arm_gripper_state_t { position, force, speed }` + `dual_arm_get_gripper_state`。

---

## 11. API 选用指南

```text
单次点位 / 低跟随规划     → move_joint(follow=false)
高跟随单臂循环            → move_joint(follow=true, ...) 每 ≤10ms
双臂同步 100Hz 单线程     → set_joint_target(L/R) + flush_joint_command
双臂异步独立更新          → start_dual_arm_streaming + set_left/right_joint_target
笛卡尔 MoveL 一次写 14 维 → move_line(ALL, ...)
笛卡尔 左右分别设目标     → set_left/right_tool_line_target + auto flush（或 flush_tool_line_command）
```

| 模式 | 发包 | 未更新臂行为 | 用户周期要求 |
|------|------|--------------|--------------|
| `move_joint` 单组 | 立即 1 包 | 其他组 feedback hold | 低跟随阻塞至到位；高跟随 ≤10 ms |
| `both-flush` | 用户 flush 1 包 | 未 dirty 臂 feedback hold | 高跟随 ≤10 ms |
| `both-stream` | SDK `@hz` | 左/右 sticky 上次目标 | 仅更新目标，无 flush |
| Tool `flush_tool_line` | 用户 flush 1 包 | 未 dirty 臂 feedback hold | 低跟随，阻塞 ACK |
| Tool `auto flush` | set 触发，coalesce 1 包 | 左/右 sticky cache | 低跟随，段间阻塞 ACK |

---

## 12. C API 对照表（节选）

| C++ | C |
|-----|---|
| `ControlApi(path)` | `dual_arm_control_api_create(path)` |
| `set_group` | `dual_arm_set_group` |
| `move_joint` | `dual_arm_move_joint` |
| `move_line` / `get_tool_pose` | `dual_arm_move_line` / `dual_arm_get_tool_pose` |
| `set_left/right_tool_line_target` | `dual_arm_set_left/right_tool_line_target` |
| `flush_tool_line_command` | `dual_arm_flush_tool_line_command` |
| `reset_tool_line_target_cache` | `dual_arm_reset_tool_line_target_cache` |
| `start/stop_dual_arm_tool_line_auto_flush` | `dual_arm_start/stop_dual_arm_tool_line_auto_flush` |
| `is_dual_arm_tool_line_auto_flush` | `dual_arm_is_dual_arm_tool_line_auto_flush` |
| `set_joint_target` | `dual_arm_set_joint_target` |
| `flush_joint_command` | `dual_arm_flush_joint_command` |
| `set_left_joint_target` | `dual_arm_set_left_joint_target` |
| `set_right_joint_target` | `dual_arm_set_right_joint_target` |
| `start_dual_arm_streaming` | `dual_arm_start_dual_arm_streaming` |
| `stop_dual_arm_streaming` | `dual_arm_stop_dual_arm_streaming` |
| `is_dual_arm_streaming` | `dual_arm_is_dual_arm_streaming` |
| `get_joint` | `dual_arm_get_joint` |
| `get_joint_velocity` | `dual_arm_get_joint_velocity` |
| `set_gripper_*` / `get_gripper_state` | `dual_arm_set_gripper_*` / `dual_arm_get_gripper_state` |

---

## 13. 相对草案 docx 的变更摘要

| 项目 | 草案 | 当前实现 |
|------|------|----------|
| 合并双臂发包 | 无 | `set_joint_target` + `flush_joint_command` |
| 独立双臂 streaming | 无 | `set_left/right_joint_target` + `start/stop_dual_arm_streaming` |
| 独立双臂 MoveL 合包 | 无 | `set_left/right_tool_line_target` + `flush_tool_line_command` / `start_dual_arm_tool_line_auto_flush` |
| 笛卡尔 MoveL | 草案未单列 | `move_line` + `get_tool_pose` |
| 关节速度 | 无 | `get_joint_velocity` |
| 夹爪量纲 | 范围 `???` | 0..1000 及物理映射已定义 |
| `set_joint_max_acc` | 与 max_speed 类似 | **仅本地缓存，未下发** |
| `State::ERROR` | 草案省略 | 已实现 |

---

## 14. Python

Python 模块 `dual_arm_v2_2_sdk` 用 pybind11 绑定本页的 C++ `ControlApi`。方法名和参数与 C++ 相同，调用前不需要再包一层。

创建实例时可同时传入三个关键字参数覆盖该实例的电机模式。例如 `sdk.ControlApi(config, actuator_mode="Velocity", movej_actuator_mode="Velocity", movel_actuator_mode="Position")` 让 MovePose 和非跟随 MoveJ 使用速度环，MoveL 使用位置环。仅传配置目录时沿用 YAML 设置。

```python
import dual_arm_v2_2_sdk as sdk

api = sdk.ControlApi("/path/to/cuarm_configuration/dual_v2_2")  # 含 config.yaml 的目录
api.set_group(sdk.Group.LEFT_ARM, True)
code, joints = api.get_joint(sdk.Group.LEFT_ARM)   # (RetCode, list[float])，单位 rad
code, pose = api.get_tool_pose(sdk.Group.LEFT_ARM) # 7 个数：x, y, z, qw, qx, qy, qz
api.move_joint(sdk.Group.LEFT_ARM, joints, False, 0, 0, 30)  # speed_ratio = 30
```

| C++ | Python |
|-----|--------|
| `std::vector<float>` | `list[float]` |
| `std::tuple<RetCode, std::vector<...>>` | `(RetCode, list)` |
| `get_gripper_state` 的 `unordered_map` | `(RetCode, dict)` |
| `Group` / `RetCode` / `State` | `sdk.Group` / `sdk.RetCode` / `sdk.State` |

阻塞调用（`move_joint(follow=False)`、`move_line`、夹爪阻塞、示教）会放开 GIL。`set_joint_max_acc` 没有导出：它只写 SDK 本地缓存，加速度请改 `config.yaml`。

`move_line_with_proximity(group, proximity, speed_ratio=50, acc_time=0.0)` 使用 `sdk.TcpProximity()`。设置 `pose`、`distance_m`、`angle_rad` 和 `on_near` 后，满足接近条件时回调会收到实测的 7 个关节角。回调应尽快返回，避免在回调中调用 SDK 命令。

`move_line_with_tolerance(group, target_tool_pose, position_tolerance_m, orientation_tolerance_rad, speed_ratio=50, acc_time=0.0, proximity=None)` 为单臂 MoveL 设置本次到位容差。连续 3 帧新反馈同时满足位置和姿态容差后返回成功。可选的 `proximity` 独立控制接近通知。

`move_joint_with_tolerance(group, joints, trajectory_mode, radio, speed_ratio, tolerance_rad, proximity=None)` 接受以弧度为单位的关节到位容差，以及可选的 TCP 接近回调配置。

构建与安装见 [`python/README.md`](../python/README.md)。示例：

```bash
PYTHONPATH=build/python python3 examples/python/go_home.py
PYTHONPATH=build/python python3 examples/python/move_line.py
PYTHONPATH=build/python python3 examples/python/teach.py
```
