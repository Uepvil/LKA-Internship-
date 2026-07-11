# 车道保持系统 (LKA) — 修改记录

> 睿驰科技 智能小车实验平台  
> 修改日期: 2026-07-09  
> 本文档记录所有针对实际路测问题的算法和配置修改，每次修改后同步更新。

---

## 修改概览

| 轮次 | 解决的问题 | 涉及文件 |
|------|-----------|----------|
| [第一轮](#第一轮-车道记忆--墙面干扰过滤) | S弯丢线直行、白墙干扰、单侧检测魔法数字 | `config.py`, `lane_detector.py`, `lks_main.py` |
| [第二轮](#第二轮-恢复前轮转向) | 转向模式设为四轮异向，需改回阿克曼 | `config.py` |
| [第三轮](#第三轮-默认阈值更新--位置优选过滤) | 默认阈值固化 + "丩"形分叉口直行 | `config.py`, `lane_detector.py` |
| [第四轮](#第四轮-绿色禁区边缘过滤) | 霍夫管线 + HSV 绿色边缘擦除，解决绿色隔离带场景 | `config.py`, `lane_detector.py` |
| [第五轮](#第五轮-压线重分类--踢脚线加强过滤) | 转弯压线斜率误分类 + 白墙踢脚线加强过滤 | `config.py`, `lane_detector.py` |
| [第六轮](#第六轮-丢线逻辑优化) | 丢线衰减太快弯道冲出 + 单侧推算跳变 | `config.py`, `lane_detector.py` |
| [第七轮](#第七轮-弯道逻辑重构) | C弯单侧漂移 + S弯过渡 + EMA车道宽度 | `lane_detector.py`, `lks_main.py` |

---

## 第一轮: 车道记忆 + 墙面干扰过滤

### 问题描述

1. **S弯丢线时直行**: 找不到车道线时 `error=0.0` → 舵机回中 → 车冲出赛道
2. **黑底白墙干扰**: 墙面-地面交界产生强边缘，被霍夫变换误检为车道线 → 中心线偏移
3. **单侧检测硬编码**: `error = -0.7*px + 65` 和 `error = 0.7*px + 30` 是上任开发者的标定值，不适用

### 修改详情

#### `config.py` — 新增 3 个参数

```python
# ---- 车道记忆 (Lane Memory) ----
ESTIMATED_LANE_WIDTH_PX = 160   # 单侧检测时推算另一侧的像素宽度
NO_LINE_TIMEOUT_FRAMES = 25     # 完全丢线保持转向的最大帧数

# ---- 墙面干扰过滤 ----
WALL_FILTER_SIDE_MARGIN = 20    # 图像两侧忽略宽度（像素）
```

#### `lane_detector.py` — 4 处改动

**① `__init__`: 新增车道宽度记忆**
```python
self._last_lane_width = 0.0           # 最近一次双侧检测到的车道宽度
self._max_lost_frames = config.NO_LINE_TIMEOUT_FRAMES  # 改用配置文件
```

**② 新增 `_wall_filter()` 方法**
- 过滤线段两端都在图像边缘 20px 以内的假车道线
- 配合已有的 `bottom_anchor_filter` 双重排除墙面

**③ `draw_lines()` — 单侧检测改用车道宽度推算**
```
Before:  error = -0.7*px + 65  (left only)   ← 硬编码标定值
         error =  0.7*px + 30  (right only)  ← 左右不对称

After:   estimated_right_x = left_x_err + _last_lane_width   ← 用记忆宽度
         estimated_left_x  = right_x_err - _last_lane_width
         lane_center = (left + right) / 2
         error = middle_x - 10 - lane_center
```

**④ `process()` — 管线增加墙面过滤**
```
角度滤波 → 底部锚点过滤 → [NEW] 墙面侧边过滤 → 车道线拟合
```

#### `lks_main.py` — 自适应平滑

| 状态 | ALPHA | 行为 |
|------|-------|------|
| 车道线正常 (`_lost_frames==0`) | **0.75** | 快速响应弯道 |
| 短暂丢线 (1~10帧) | **0.50** | 稳定保持当前转向 |
| 长期丢线 (>10帧) | **0.35** | 缓慢回中避免抖动 |

```python
# Before:  ALPHA = 0.6  固定值
# After:
lost = detector._lost_frames
if lost == 0:       ALPHA = 0.75
elif lost <= 10:    ALPHA = 0.50
else:               ALPHA = 0.35
```

### 丢线处理流程

```
车道线正常
  ├─ 双侧检测 → 计算偏差 + 更新车道宽度记忆
  ├─ 单侧检测 → 用记忆宽度推算另一侧
  └─ 双侧丢失 ─┐
                ├─ 第 1~25 帧: 保持上次转向角 (指数衰减 0.90^x)
                └─ 第 26 帧起: error → 0，舵机缓慢回中
```

---

## 第二轮: 恢复前轮转向

### 问题描述

`DEFAULT_SCS_MODE` 被设为 `SCS_MODE_4MATIC_DIFF`（四轮异向），导致后轮参与转向，不符合预期。

### 修改详情

#### `config.py` — 1 行

```python
# Before:
DEFAULT_SCS_MODE = SCS_MODE_4MATIC_DIFF     # 四轮异向，最小转弯半径

# After:
DEFAULT_SCS_MODE = SCS_MODE_ACKERMAN        # 阿克曼转向（前轮转向）
```

| 模式 | 值 | 说明 |
|------|-----|------|
| `SCS_MODE_ACKERMAN` | `0x00` | 前轮转向（标准汽车） |
| `SCS_MODE_4MATIC_DIFF` | `0x01` | 四轮异向 |
| `SCS_MODE_4MATIC_SAME` | `0x02` | 四轮同向 |

---

## 第三轮: 默认阈值更新 + 位置优选过滤

### 问题描述

1. **默认阈值偏低**: `BINARY_THRESHOLD=90`, `CANNY_LOW_THRESHOLD=68` 路测效果不佳
2. **"丩"形分叉口**: 车道分叉时中间隔离带产生额外边缘线段，距离历史车道线位置较远但仍通过斜率检验 → 被归入左右线集合并污染中位数拟合 → 车直行冲向隔离带

### 修改详情

#### `config.py` — 3 个改动

| 参数 | 旧值 | 新值 |
|------|------|------|
| `BINARY_THRESHOLD` | 90 | **250** |
| `CANNY_LOW_THRESHOLD` | 68 | **147** |
| `LANE_POSITION_TOLERANCE_PX` (新) | - | **60** |

#### `lane_detector.py` — 3 处改动

**① `__init__`: 新增位置记忆**
```python
self._last_left_x = 0.0             # 最近一次正常左线 x 坐标
self._last_right_x = 0.0            # 最近一次正常右线 x 坐标
```

**② `draw_lines`: 步骤1.5 — 位置优选过滤**

斜率分离后、拟合前，对每侧的候选线段逐一检查:

```
for 每条候选线段 i:
    x_at_ref = (reference_y - intercept[i]) / slope[i]
    if |x_at_ref - _last_left_x| > 60:
        跳过  (分叉口假线, 偏离历史位置太远)
    else:
        保留  (在容差范围内)

if 所有线段都被过滤 → fallback 全部保留 (避免完全丢线)
```

右侧同理。

**③ `draw_lines` 双侧检测: 保存位置**
```python
self._last_lane_width = self.right_x_err - self.left_x_err
self._last_left_x = self.left_x_err    # 新增
self._last_right_x = self.right_x_err  # 新增
```

### 原理

```
正常行驶:                      分叉口场景:
  left≈100  right≈200             left≈100  divider≈150  right≈200
  _last_left_x=100                          ↑ 偏离历史 >60px → 过滤
  _last_right_x=200             过滤后: left≈100  right≈200 ← 正确配对
```

`LANE_POSITION_TOLERANCE_PX = 60` (约 1/3 车道宽度):
- 弯道正常偏移 (20~30px) 在容差内不受影响
- 分叉口新出现的假线 (>60px) 被排除
- 首次运行 `_last_left_x==0` 时跳过过滤, 不影响冷启动

---

## 第四轮: 绿色禁区边缘过滤

### 问题描述

纯 HSV 色彩分割+质心法路测效果极差，不适用。需要回到霍夫变换管线。

绿色隔离带场景的根本问题：隔离带与灰色地面交界产生强边缘，被 Canny + 霍夫变换误检为车道线。纯灰度边缘检测无法区分"车道线边缘"和"隔离带边缘"。

### 解决方案: 霍夫管线 + HSV 绿色边缘擦除

不改动霍夫变换管线本身，只在 Canny 边缘检测之后、ROI 之前插入一步：

```
Canny 边缘图                          清理后的边缘图
┌────────────────────┐               ┌────────────────────┐
│ ░░░░░░░░░░░░░░░░░░ │               │ ░░░░░░░░░░░░░░░░░░ │
│ ░░░░▓▓▓▓▓▓▓▓░░░░░ │   HSV 绿色掩码  │ ░░░░░░░░░░░░░░░░░ │  ← 隔离带边缘被擦除
│ ░░░░▓░░░░░░▓░░░░░ │  ──────────→   │ ░░░░▓░░░░░░▓░░░░░ │  ← 车道线边缘保留
│ ░░░░▓░░░░░░▓░░░░░ │               │ ░░░░▓░░░░░░▓░░░░░ │
│ ░░░░░░░░░░░░░░░░░░ │               │ ░░░░░░░░░░░░░░░░░░ │
└────────────────────┘               └────────────────────┘
```

HSV 只用于生成绿色掩码 → 擦除边缘，后续角度滤波、锚点过滤、墙面过滤、车道记忆、自适应平滑全部保持不变。

### 修改详情

#### `config.py` — 精简为 4 个参数

```python
USE_GREEN_FILTER = True           # 绿色边缘擦除开关
GREEN_HSV_LOW  = (35, 40, 40)     # 绿色 HSV 下界
GREEN_HSV_HIGH = (85, 255, 255)   # 绿色 HSV 上界
GREEN_DILATE_ITERATIONS = 2       # 掩码膨胀轮数
```

移除: 灰/白 HSV 阈值、MORPH_OPEN、MIN_DRIVABLE_AREA 等纯 HSV 管线参数。

#### `lane_detector.py` — process() 恢复为单一霍夫管线

移除了 `_process_hsv()` 和 `_process_hough()` 两个分支方法，恢复为单个 `process()` 方法。

在 Canny 和 ROI 之间插入绿色过滤:

```python
# 3. Canny 边缘检测
edges = self.canny_edge(enhanced)

# 3.5. [可选] 绿色禁区边缘擦除
if config.USE_GREEN_FILTER:
    hsv = cv.cvtColor(frame, cv.COLOR_BGR2HSV)
    green_mask = cv.inRange(hsv, GREEN_HSV_LOW, GREEN_HSV_HIGH)
    green_dilated = cv.dilate(green_mask, kernel, iterations=...)
    edges[green_dilated > 0] = 0   # ← 核心: 擦除禁区内的边缘像素

# 4. ROI → Hough → ... (后续完全不变)
```

结果图像上绿色禁区用红色叠加标记，方便调试。

### 管线对比

| 步骤 | 纯霍夫 | 纯HSV | **混合方案** |
|------|--------|-------|-------------|
| 色彩空间 | 灰度 | HSV | **灰度 + HSV(仅绿色)** |
| 特征检测 | Canny边缘 | cv.inRange | **Canny边缘** |
| 绿区处理 | 无 | 掩码排除 | **Canny后擦除边缘** |
| 车道线提取 | 霍夫变换 | 质心法 | **霍夫变换** ✓ |
| 角度/锚点/墙面过滤 | ✓ | ✗ | **✓ 全部保留** |
| 车道记忆 + 平滑 | ✓ | 部分 | **✓ 全部保留** |

### 验证

1. 画面红色叠加 = 被擦除的绿色禁区边缘
2. 绿色隔离带的假车道线应消失，仅剩真正的车道线
3. 车道记忆、丢线保持、自适应平滑与之前行为一致
4. 调 `GREEN_HSV_LOW/HIGH` 匹配实际场地绿色

---

## 第五轮: 压线重分类 + 踢脚线加强过滤

### 问题1: 转弯压线后左右分类错误

**场景**: 右转弯时车轮压过车道线，摄像头视角变化导致原本的左车道线斜率变为正值（看起来像右线），被 `slope > 0` 归入右侧桶。结果两条"右线"混在一起，车道中心计算全错。

**修复**: `draw_lines` 步骤1.4 — 压线重分类

斜率分离后、位置优选前，检查单侧检测场景:

```
if 左侧无线 and 右侧有线 and 有历史左线位置:
    for 每条"右线":
        dist_to_L = |x_ref - _last_left_x|
        dist_to_R = |x_ref - _last_right_x|
        if dist_to_L < dist_to_R:
            这条线实际属于左侧 → 移到左桶

右侧无线同理。
```

只有历史位置记忆存在时才触发（不影响冷启动），且只移动离正确侧更近的线。

### 问题2: 白墙黑踢脚线仍被识别为车道线

**场景**: 墙上的黑色踢脚线（baseboard）产生水平-ish 边缘，不在原来的 20px 边缘过滤范围内（踢脚线可能在 x=30~80 位置），通过角度滤波后被误判为车道线。

**修复1**: `WALL_FILTER_SIDE_MARGIN` 从 `20` → `30`

**修复2**: `_wall_filter` 新增规则2 — 踢脚线检测:

```
if 线段两端都在 baseboard_margin (margin × 2.5 = 75px) 内:
    if 线段角度 < 40°:
        → 丢弃 (低角度 + 近边缘 = 踢脚线特征)
```

踢脚线通常较水平且靠近边缘，而真实车道线角度较大（>40°）或位于图像中部。此规则在规则1之后执行，双重过滤。

---

## 第六轮: 丢线逻辑优化

### 问题描述

1. **丢线衰减过快**: `0.90^25 = 0.072` → 0.83秒后转向几乎归零 → 弯道丢线时车直行冲出
2. **超时后直接回零**: 第26帧 `error=0.0`，转向突然消失 → 甩尾
3. **单侧检测推算跳变**: 推算中心直接由单线位置+宽度决定，没有平滑 → 跳帧

### 修改详情

#### `config.py`

| 参数 | 旧值 | 新值 |
|------|------|------|
| `NO_LINE_TIMEOUT_FRAMES` | 25 | **35** |

#### `lane_detector.py` — 4 处改动

**① `__init__`**
```python
_decay_per_frame = 0.90  →  0.94     # 每帧衰减更慢
+ self._last_lane_center = 0.0        # 新增: 车道中心记忆
```

**② 双侧检测 — 保存车道中心**
```python
self._last_lane_center = lane_center  # 新增
```

**③ 单侧检测 — 中心平滑**

推算出的 `lane_center` 与 `_last_lane_center` 做 65:35 混合:
```python
if self._last_lane_center > 0:
    lane_center = 0.65 * lane_center + 0.35 * self._last_lane_center
self._last_lane_center = lane_center
```

**④ 丢线衰减 — 超时后保留残留**

| 阶段 | 公式 |
|------|------|
| 丢线 1~35 帧 | `error = last × 0.94^N` (0.94^35≈11%) |
| 丢线 >35 帧 | `error = last × 0.20 × 0.96^extra` (20%起步,慢慢归零) |
| 残留 <3% | `error = 0` (最终回零) |

### 效果对比

```
丢线持续帧数    旧逻辑              新逻辑
    5         0.90^5 = 59%        0.94^5 = 73%
   10         0.90^10 = 35%       0.94^10 = 54%
   20         0.90^20 = 12%       0.94^20 = 29%
   25         0.90^25 = 7%→       ...
   26         0% (突然回零!)      ...
   35         ...                 0.94^35 = 11%
   36         ...                 0.20×0.96^1 = 19%  ← 残留在不是零!
   50         ...                 0.20×0.96^15 = 10%
   90         ...                 0.20×0.96^55 = 2% → 0
```

弯道短暂丢线 10~20 帧时，新逻辑保留 29~54% 转向，足够车保持转弯姿态。

### S弯专项优化

**① 误差方向反转 → ALPHA 提速 (lks_main.py)**

```
if (last_servo - CENTER) × (new_servo - CENTER) < 0:  ← 方向变了
    ALPHA += 0.10  (各档均提速)
```

| 状态 | 正常ALPHA | S弯反转ALPHA |
|------|-----------|-------------|
| 正常 | 0.75 | **0.85** |
| 短暂丢线 | 0.50 | **0.60** |
| 长期丢线 | 0.35 | **0.45** |

**② 单侧推算中心 → 自适应混合权重 (lane_detector.py)**

```
diff = |new_center - _last_lane_center|
if diff > 30px:   blend=0.85 (信新值, S弯反转)
else:             blend=0.65 (平滑, 正常弯道)
```

**③ 位置容差 → 丢线恢复期放宽 (lane_detector.py)**

```
if _lost_frames > 0:  tolerance *= 1.5   (60→90px)
```
丢线恢复首帧用 1.5 倍容差，避免 S 弯后车道位置大幅偏移导致有效线被误杀。

---

## 第七轮: 弯道逻辑重构

### 问题分析

三种弯道场景的系统性差异：

| 弯型 | 特征 | 旧逻辑弱点 |
|------|------|-----------|
| **C弯** | 单方向持续、外线常丢>15帧 | 用直道宽度推算→中心漂移出弯 |
| **S弯** | 方向反转、过渡段丢线 | 旧方向记忆拖慢反转响应 |
| **急弯** | 斜率异常、可能压线 | 位置记忆过时→误杀真线 |

### 修改详情

#### `lane_detector.py` — 3 处核心改动

**① 车道宽度改用 EMA（指数移动平均）**

```python
# Before: 直接用瞬时宽度
self._last_lane_width = right_x_err - left_x_err

# After: EMA平滑 → C弯单侧推算更稳定
raw_width = right_x_err - left_x_err
self._last_lane_width = 0.7*raw_width + 0.3*self._last_lane_width
```

效果: C弯中单侧检测用的推算宽度是历史均值，不受单帧波动影响。

**② 单侧推算混合权重 — 持续帧数自适应**

```python
if self._single_side_frames > 15:   blend = 0.85   # C弯: 旧中心过时
elif diff > 30px:                   blend = 0.85   # S弯反转
else:                               blend = 0.65   # 短暂丢线: 平滑
```

新增 `_single_side_frames` 计数器:
- 双侧检测 → 清零
- 单侧检测 → 累加
- 丢线 → 清零

C弯连续单侧>15帧时，旧 `_last_lane_center` 来自直道，不可靠 → 85%信新值。

**③ 曲线趋势跟踪**

新增 `_prev_error_sign` 记录上一帧误差符号，配合 `_single_side_frames` 判断:
- `_single_side_frames > 15` + 误差同号 → C弯
- 误差符号反转 → S弯过渡

#### `lks_main.py` — 曲线感知 ALPHA

```python
if lost == 0:
    if reversing:           ALPHA = 0.88   # S弯反转: 最快
    elif one_side > 15:     ALPHA = 0.72   # C弯持续: 略降噪
    else:                   ALPHA = 0.78   # 正常双侧
```

| 场景 | ALPHA | 理由 |
|------|-------|------|
| S弯反转 | **0.88** | 最快切换到新方向 |
| C弯持续单侧 | **0.72** | 单侧推算有噪声，略降 |
| 正常双侧 | **0.78** | 最可靠，快速跟随 |
| 丢线 | 0.35~0.60 | 稳定保持（不变） |

### 整体弯道行为

```
C弯:                           S弯:
  单侧>15帧                      过渡段
  → EMA宽度(稳定)                → 反转检测
  → blend=0.85(信新值)           → ALPHA=0.88(快切)
  → ALPHA=0.72(降噪)            → 位置容差×1.5
  → 不漂移                       → 不拖慢
```

---

## 参数调优指南

### 如果 S 弯还是冲出赛道

1. 观察画面状态栏 — 如果频繁显示 `LOST!`:
   - 增加 `NO_LINE_TIMEOUT_FRAMES` (如 `35`)，延长丢线保持时间

2. 如果舵机转向幅度不够:
   - 增大 `SERVO_GAIN` (如 `2.0`)，增加转向灵敏度

### 如果白墙干扰严重

- 增大 `WALL_FILTER_SIDE_MARGIN` (如 `30`)，扩大两侧忽略区

### 如果车道宽度估计偏差大

- 看画面上的青色推算点是否和实际车道线位置匹配
- 调整 `ESTIMATED_LANE_WIDTH_PX` (如 `140` 或 `180`)

### 如果分叉口仍然直行

1. 观察分叉口是否有新边缘被检出（画面出现多余的绿线）
2. 减小 `LANE_POSITION_TOLERANCE_PX` (如 `45`)，更严格过滤偏离线
3. 如果弯道被误过滤（丢线频繁），增大容差 (如 `80`)

### 如果车道线检出太少 (霍夫模式)

- 降低 `BINARY_THRESHOLD` (如 `200`) 或 `CANNY_LOW_THRESHOLD` (如 `120`)
- 如果噪点太多，适当提高这两个值

### 绿色隔离带仍有假线

1. 观察 `Green mask` 调试窗口是否准确覆盖隔离带
2. 调整 `GREEN_HSV_LOW/HIGH` 直到掩码只覆盖绿色区域
3. 增大 `GREEN_DILATE_ITERATIONS` (如 `3`) 扩大擦除范围
4. 如果绿色掩码溢出到车道 → 缩小 HSV 范围或减少膨胀轮数

---

## 文件修改清单

```
config.py          ← 所有算法参数
lane_detector.py   ← 车道检测核心算法
lks_main.py        ← 主控循环 + 底盘线程
chassis_control.py ← (未修改) 底盘串口通信
sensor_utils.py    ← (未修改) 传感器驱动
start.sh           ← (未修改) 启动脚本
```

---

*最后更新: 2026-07-09*
