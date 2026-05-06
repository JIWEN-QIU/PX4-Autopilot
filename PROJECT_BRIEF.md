# PROJECT_BRIEF.md — PX4 Runway Align Project

> Status: Draft v0.1  
> Role: Project background, current diagnosis, and strategic direction.  
> Audience: User, Codex agents, Claude Code, reviewers, and future project collaborators.  
> Primary language: Chinese, with technical terms kept in English.

---

## 1. Project Overview

本项目针对固定翼航模在起飞前 / 起飞初期的低速地面滑跑阶段，使用单目前视相机识别跑道，并根据视觉几何误差调整飞机，使其逐渐对准跑道中轴线与跑道方向。

当前项目不是完整自主起飞系统。

当前目标是：

```text
固定翼从偏离跑道中线或带初始偏航的状态出发，
依靠前视相机识别跑道，
估计 heading_error 和 lateral_error，
生成 steer_cmd，
使飞机在 Gazebo 中低速滑跑时收敛到跑道中轴线并稳定沿跑道方向前进。
```

起飞阶段默认假设：

- 飞机一定在跑道上；
- 飞机初始朝向与跑道方向夹角小于 90 度；
- 初始横向位置可能在左、中、右；
- 初始航向可能偏左、近似居中、偏右；
- 因此任何控制逻辑都不能只针对单一初始场景优化。

---

## 2. Technical Stack

当前项目运行环境：

```text
Ubuntu
ROS Noetic
PX4 SITL
Gazebo Classic
MAVROS
Python
```

主工作目录通常为：

```text
/home/raychill/PX4-Autopilot
```

常用 Gazebo world / plane 模型：

```text
Tools/simulation/gazebo-classic/sitl_gazebo-classic/worlds/grass_runway_3m.world
Tools/simulation/gazebo-classic/sitl_gazebo-classic/models/plane/plane.sdf
```

---

## 3. System Architecture

当前闭环链路：

```text
/front_camera/image_raw
-> runway segmentation model
-> segmentation mask
-> mask geometry post-processing
-> heading_error_deg / lateral_error_runway_half_width / confidence / source fields
-> scripts/runway_ground_align_controller.py
-> /runway_ground_align_controller/steer_cmd
-> scripts/runway_rc_override_bridge.py and/or scripts/runway_ground_motion_assist.py
-> Gazebo fixed-wing low-speed ground alignment
```

核心视觉节点：

```text
scripts/runway_vision_node.py
scripts/runway_inference.py
fixed_wing_vm_bundle_20260416/utils.py
fixed_wing_vm_bundle_20260416/control_interface.py
```

核心控制节点：

```text
scripts/runway_ground_align_controller.py
```

控制输出：

```text
/runway_ground_align_controller/steer_cmd
```

RC / manual control 桥接：

```text
scripts/runway_rc_override_bridge.py
```

Gazebo 地面运动辅助节点：

```text
scripts/runway_ground_motion_assist.py
```

闭环监控与记录：

```text
scripts/runway_closed_loop_monitor.py
scripts/runway_closed_loop_recorder.py
```

主 launch 文件：

```text
launch/runway_ground_align_closed_loop.launch
```

常见闭环日志目录：

```text
fixed_wing_vm_bundle_20260416/outputs/closed_loop_logs/
```

---

## 4. Perception Model Context

项目使用训练好的 runway segmentation model 进行在线推理。

旧模型：

```text
best_old.pt
```

新模型：

```text
best.pt
```

新旧模型结构规模相近，但新模型的静态跑道分割效果明显更好。

旧模型的问题：

- 在部分居中或偏航场景中可能输出明显错误的 `heading_error`；
- mask 质量较差；
- 为了让旧模型也能跑闭环，控制器和几何层逐步加入了许多补丁逻辑。

新模型的问题不是静态识别效果差。

当前核心判断：

```text
新模型本身值得保留。
问题更可能出在旧模型时代为补偿感知缺陷而加入的几何解释逻辑、控制补丁、状态机保护逻辑，
在新模型输出分布变化后变成了负面因素。
```

---

## 5. Important ROS Topics

视觉输入：

```text
/front_camera/image_raw
```

视觉输出：

```text
/runway_vision/interface_valid
/runway_vision/heading_error_deg
/runway_vision/lateral_error_runway_half_width
/runway_vision/confidence
/runway_vision/geometry_source
/runway_vision/lateral_source
/runway_vision/lateral_center_trusted
/runway_vision/near_lateral_zero_suspicious
/runway_vision/far_two_side_support
```

控制器输出：

```text
/runway_ground_align_controller/steer_cmd
```

控制器诊断：

```text
/runway_ground_align_controller/center_hold_active
/runway_ground_align_controller/straight_hold_active
/runway_ground_align_controller/straight_hold_ready
/runway_ground_align_controller/straight_hold_lateral_ready
/runway_ground_align_controller/straight_hold_heading_ready
/runway_ground_align_controller/straight_hold_blocked_startup
/runway_ground_align_controller/straight_hold_blocked_center
/runway_ground_align_controller/hold_blocked_untrusted_lateral
/runway_ground_align_controller/heading_priority_active
/runway_ground_align_controller/convergence_protect_active
/runway_ground_align_controller/sign_flip_blocked
/runway_ground_align_controller/heading_error_used_deg
/runway_ground_align_controller/lateral_error_used
/runway_ground_align_controller/lateral_error_control
/runway_ground_align_controller/steer_cmd_raw
/runway_ground_align_controller/steer_cmd_scaled
/runway_ground_align_controller/steer_cmd_limited
/runway_ground_align_controller/steer_cmd_filtered
```

MAVROS / bridge 相关：

```text
/mavros/manual_control/send
```

Gazebo ground motion assist 诊断：

```text
/runway_ground_motion_assist/active
/runway_ground_motion_assist/startup_boost_active
/runway_ground_motion_assist/startup_boost_armed
/runway_ground_motion_assist/startup_boost_scale
/runway_ground_motion_assist/steer_used
/runway_ground_motion_assist/yaw_rate_cmd_deg_s
/runway_ground_motion_assist/speed_cmd_mps
/runway_ground_motion_assist/speed_scale
```

---

## 6. Test Scenarios

当前固定测试场景有五个：

```text
center
left1
right1
left2
right2
```

大致含义：

- `center`：中间启动；
- `left1`：左偏 + 一种初始航向；
- `right1`：右偏 + 与 left1 对称的初始航向；
- `left2`：左偏 + 另一种初始航向；
- `right2`：right2 是 left2 的对称场景。

每个场景通常采样约 30 秒。

重要原则：

```text
任何修复都不能只针对某一个场景。
如果某个修改解决了 left2，但破坏了 right1，不能视为有效修复。
```

---

## 7. Experiment Groups and Lessons

### 7.1 A Group

A 组基本保留旧模型时期完整补丁逻辑，包括：

```text
startup 期间允许提前 straight_hold
straight_hold_heading_deadband_deg=12.0
straight_hold_lateral_priority=true
heading_priority_untrusted_lateral_sources=trend_extrapolated_border_clipped
```

同时为了连续跑多个场景，把 startup boost 改成：

```text
只由 lateral error 触发
取消 one-shot 限制
```

A 组结论：

```text
center 基本正常。
left1 / right1 最终横向 lat 收敛到 0，但 heading 仍残留约 12-13 度。
right2 也有 heading 残留。
```

主要教训：

```text
旧的 straight_hold / heading deadband 会过早钝化航向修正。
```

---

### 7.2 B Group

B 组是在 A 组基础上关闭 startup early straight_hold 旧补丁，但保留：

```text
heading_priority_untrusted_lateral_sources=trend_extrapolated_border_clipped
```

关键参数方向：

```text
straight_hold_allow_during_startup_near_center=false
straight_hold_heading_deadband_deg=0.0
straight_hold_startup_lateral_sources=
straight_hold_lateral_priority=true
```

B 组是当前保守基线。

B 组结论：

```text
center 正常。
left1 / right1 / right2 明显比 A 组自然。
left1 / right1 heading 残差下降。
但 left2 出现结构性失败，最终 heading 可达约 -51 度。
```

B 组暴露的核心问题：

```text
视觉几何有时把 lateral_error_runway_half_width 估得很小，甚至接近 0；
但 Gazebo 画面看飞机实际上还没有真正对准跑道中线。
```

这会导致：

```text
lat_hw≈0
-> lateral_ready=true
-> straight_hold / center_hold 提前触发
-> heading correction 被压弱
-> 飞机过早直行或留下大 heading 残差
```

---

### 7.3 C Group

C 组在 B 组基础上清空：

```text
heading_priority_untrusted_lateral_sources=
```

目的：

```text
验证旧模型时期针对 trend_extrapolated_border_clipped 的保护是否成为新模型下的负担。
```

C 组结论：

```text
center 略好。
left1 略好。
left2 大幅改善，从 B 组约 -51 度改善到约 -7 度。
right2 略好。
```

副作用：

```text
right1 明显变差，从 B 组约 -0.56 度变成约 -9.82 度。
```

主要教训：

```text
untrusted lateral source 特判不能简单全删；
它会伤害 left2，但对 right1 似乎仍有保护作用。
```

---

### 7.4 C' Group

C' 组试图折中，不完全删除 `trend_extrapolated_border_clipped` 保护，而是放松限制：

```text
heading_priority_untrusted_lateral_ratio=0.8
heading_priority_untrusted_min_lateral_error=0.40
```

结论：

```text
没有同时继承 B 和 C 的优点。
left2 仍明显差。
right1 / left1 也没有明显改善。
```

主要教训：

```text
简单调 ratio / min_lateral_error 不够，不能作为新基线。
```

---

### 7.5 D Group

D 组在 B 组基础上尝试：

```text
straight_hold_lateral_priority=false
straight_hold_heading_deg=4.0
straight_release_heading_deg=8.0
```

目的：

```text
验证是不是 straight_hold 只看 lateral、不看 heading，导致过早进入。
```

Dclean 结论：

```text
left2 有改善。
但 left1 / right1 明显变差。
right2 甚至视觉失效。
```

主要教训：

```text
关闭 straight_hold_lateral_priority 不是通用解，不能作为下一步基线。
```

---

### 7.6 E Group

E 组新增视觉可信度诊断字段：

```text
lateral_center_trusted
near_lateral_zero_suspicious
far_two_side_support
hold_blocked_untrusted_lateral
```

目的：

```text
定位“视觉把 lat_hw 估成 0，但飞机实际还没对准”的假居中问题。
```

E 组尝试打开：

```text
require_lateral_center_trusted_for_hold=true
```

让 `straight_hold` / `center_hold` 只有在 lateral center 被认为可信时才允许进入。

当前已知情况：

```text
E 组开局确实能阻止 B 组那种过早 straight_hold。
left1 / right1 开局 cmd/yaw 比 B 组更积极。
```

但也观察到：

```text
E 组 left1 / right1 后续可能过度或不稳定。
当前 gating 规则太粗，暂时不能作为基线。
```

当前策略：

```text
保留 E 组新增诊断字段。
暂时不默认启用 require_lateral_center_trusted_for_hold。
继续以 B 组为保守基线，结合 C 组结果分析视觉几何误判。
```

---

## 8. Current Root Diagnosis

当前最核心的问题是：

```text
视觉几何有时把 lateral_error_runway_half_width 估得过小，甚至接近 0；
但飞机实际上还没有真正对准跑道中线。
```

这会导致控制器误判：

```text
lat_hw≈0
-> lateral_ready=true
-> straight_hold / center_hold 提前触发
-> heading correction 被压弱
-> heading 残留或场景失败
```

当前最准确的失败模式名称：

```text
false lateral center lock
```

更具体地说：

```text
新模型分割质量提升后，旧控制器仍过度依赖单帧/局部 mask 几何得到的 lateral_error。

在某些初始位姿下，视觉几何会把未真正居中的状态解释为 lat_hw≈0。

由于 B 组采用 lateral-priority straight_hold，且 startup_boost 被改为 lateral-only 后在假居中时不 active，
控制器会过早进入 straight_hold，压弱航向修正，造成 left2 等场景失败。
```

---

## 9. Current Strategic Decision

当前不建议：

```text
直接回退旧模型
直接重写整个控制器
简单恢复 heading-triggered startup_boost
简单关闭 straight_hold_lateral_priority
简单删除 untrusted lateral source 保护
把 E 组粗 gating 直接设为新基线
继续盲目堆增益或状态机补丁
```

当前建议：

```text
保留新模型 best.pt。
保留 B 组作为保守基线。
保留当前 controller 主体、recorder、monitor、reset 工程工具。
优先审计和改进 mask -> lateral_error -> lateral trust -> hold gate 这一层。
```

一句话战略：

```text
真正该重构的不是整个控制器，而是“视觉 lateral 估计可信度 -> 控制状态机准入条件”这一层。
```

---

## 10. Current Key Design Question

当前核心设计问题：

```text
When is lat_hw≈0 trustworthy,
and when is it false lateral center lock?
```

所有近期分析、实验、代码修改建议都应服务于这个问题。

---

## 11. Evidence and Logging Requirements

当前 CSV 已经包含许多关键字段：

```text
head_deg
lat_hw
conf
geom_src
lat_src
lat_center_trusted
zero_lat_susp
far_two_side
hold_blk_lat
straight_hold
straight_lat_ready
straight_head_ready
center_hold
startup_boost
startup_armed
head_prio
conv_protect
cmd
yaw_deg_s
speed_mps
```

但当前 CSV 没有完整 pose。

已有：

```text
yaw_deg_s
speed_mps
```

缺少：

```text
Gazebo pose x/y/yaw
ground-truth lateral offset
ground-truth runway heading error
```

这意味着：

```text
可以根据视觉字段、控制状态和视频判断 false lateral center 的可能性；
但如果没有 pose，就无法精确量化视觉 lateral 与真实 lateral 的偏差。
```

后续 recorder 建议补充：

```text
gazebo_x
gazebo_y
gazebo_yaw_deg
runway_centerline_lateral_distance
runway_heading_error_ground_truth
```

如果暂时不做 ground-truth 几何，至少记录：

```text
model_x
model_y
model_yaw
```

---

## 12. Suggested Codex / Claude Workflow

当前推荐多智能体流程：

```text
Analysis Agent
-> Review Agent
-> Implementation Planner
-> User approval
-> Claude Code / Implementation Agent
-> Validation Reviewer
```

第一轮应为只读审计，不改代码。

Codex 适合负责：

```text
分析逻辑
审查方案
提供实施计划
检查跨场景风险
```

Claude Code 适合负责：

```text
在批准后的实施计划内进行具体代码修改
运行指定检查
报告 diff 与验证结果
```

---

## 13. Current Next Step

下一步建议任务：

```text
Read-only audit of false lateral center lock
```

目标：

```text
审计 false lateral center lock 的实际代码链路。
检查 E 组本地诊断字段是否准确表达了问题。
对比 B-left1 / B-right1 / B-left2 / C-left2 CSV。
提出 2-3 个最小修改候选，但不实施。
每个候选必须评估 center / left1 / right1 / left2 / right2 的误伤风险。
```

Do not start by tuning gains.

Do not start by rewriting the controller.

Do not start by deleting old-model-era protections.

===== END FILE =====
