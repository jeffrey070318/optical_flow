# 光流 + IMU 融合解算说明

> 给 IMU 模块开发者：本文档说明光流模块如何使用 IMU 数据进行融合解算。
> 你只需要保证 `OpticalFlow_IMU_Data_s` 的五个字段被正确填充，光流模块会自动完成下文所述的三步修正。

---

## IMU 需要提供的数据

```c
typedef struct {
    float yaw;    // rad, 航向角,绕世界 Z 轴
    float pitch;  // rad, 俯仰角,绕车体 Y 轴
    float roll;   // rad, 横滚角,绕车体 X 轴
    float gyro_x; // rad/s, 车体 X 轴角速度(即 roll 角速度)
    float gyro_y; // rad/s, 车体 Y 轴角速度(即 pitch 角速度)
} OpticalFlow_IMU_Data_s;
```

| 字段 | 来源 | 用途 |
|---|---|---|
| yaw | z轴陀螺仪积分 | 坐标旋转 |
| pitch | 加速度计+陀螺仪互补滤波 | 高度修正 |
| roll | 加速度计+陀螺仪互补滤波 | 高度修正 |
| gyro_x | x轴陀螺仪原始值 | 旋转补偿(roll方向) |
| gyro_y | y轴陀螺仪原始值 | 旋转补偿(pitch方向) |

---

## 完整解算流程

光流模块每收到一帧有效数据，执行以下步骤：

```
                   光流帧到达
                       │
        ┌──────────────┴──────────────┐
        │  解析 payload               │
        │  flow_x_integral            │
        │  flow_y_integral            │
        │  integration_timespan (us)  │
        │  ground_distance (mm)       │
        └──────────────┬──────────────┘
                       ▼
        ┌─────────────────────────────┐
        │ 角度换算                    │
        │ angle = flow_integral / scale│
        │ scale 默认 10000            │
        └──────────────┬──────────────┘
                       ▼
        ┌─────────────────────────────┐
        │ 第一步: 旋转补偿(如果IMU可用) │
        │ angle_x −= gyro_y × dt      │
        │ angle_y −= gyro_x × dt      │
        │ dt = integration_timespan/1e6│
        └──────────────┬──────────────┘
                       ▼
        ┌─────────────────────────────┐
        │ 质量检查                    │
        │ valid < 阈值 → 丢弃         │
        │ ground_distance = 0xFFFF → 丢弃│
        └──────────────┬──────────────┘
                       ▼
        ┌─────────────────────────────┐
        │ 第二步: 高度修正(如果IMU可用) │
        │ h = TOF × cos(pitch) × cos(roll)│
        └──────────────┬──────────────┘
                       ▼
        ┌─────────────────────────────┐
        │ 位移换算                    │
        │ dx = angle_x × h / 1000 (m) │
        │ dy = angle_y × h / 1000 (m) │
        └──────────────┬──────────────┘
                       ▼
        ┌─────────────────────────────┐
        │ 安装方向修正                │
        │ swap_xy → 交换 X/Y          │
        │ dx ×= x_direction           │
        │ dy ×= y_direction           │
        └──────────────┬──────────────┘
                       ▼
        ┌─────────────────────────────┐
        │ 第三步: 坐标旋转(如果IMU可用) │
        │ world_dx = dx×cos(yaw) − dy×sin(yaw)│
        │ world_dy = dx×sin(yaw) + dy×cos(yaw)│
        └──────────────┬──────────────┘
                       ▼
        ┌─────────────────────────────┐
        │ 死区过滤                    │
        │ |dx|<0.1mm 且 |dy|<0.1mm → 丢弃│
        └──────────────┬──────────────┘
                       ▼
        ┌─────────────────────────────┐
        │ 累加位置 & 计算速度          │
        │ position_x += world_dx      │
        │ position_y += world_dy      │
        │ velocity_x = world_dx / dt  │
        │ velocity_y = world_dy / dt  │
        └─────────────────────────────┘
```

---

## 第一步：旋转补偿

### 问题

光流传感器镜头朝下。车体发生 pitch(前后倾) 或 roll(左右倾) 时，镜头跟着转，画面产生整体平移，光流传感器误以为车在移动。

### 解法

光流测到的角度 = 平移引起的角度 + 旋转引起的角度。陀螺仪单独测到了"旋转引起的角度"，直接减掉：

```
纯平移角度 = 光流角度 − 陀螺仪积分角度

angle_x −= gyro_y × dt     // pitch(绕Y轴) → 影响光流X轴画面
angle_y −= gyro_x × dt     // roll(绕X轴)  → 影响光流Y轴画面
```

dt 取自光流帧自带的 `integration_timespan`(us)，与陀螺仪积分窗口严格同步。

### 为什么 gyro_y 影响光流 X 轴

车体绕 Y 轴旋转(pitch)时，镜头前后倾斜，画面上下滑动。镜头的"上"对应光流传感器的 Y 方向，但光流芯片在物理安装时 Y 轴通常指向车体横向——取决于 `swap_xy` 和 `x_direction/y_direction` 的配置。减法在安装修正之前执行，所以用传感器原始坐标系的对应关系。

---

## 第二步：高度修正

### 问题

TOF 激光朝下打。车体倾斜时激光是斜的，读到的 `ground_distance` 是斜距，比实际垂直高度大。

### 解法

用 pitch 和 roll 将斜距投影到垂直方向：

```
垂直高度 = TOF读数 × cos(pitch) × cos(roll)
```

在水平地面上 tilt 角通常很小（<2°），`cos(2°) ≈ 0.9994`，修正量不到千分之一。可按需保留。

---

## 第三步：坐标旋转

### 问题

光流输出的 dx/dy 是在**车体坐标系**下的。车头朝北时，dx 指向北。车头朝东时，dx 指向东。不能直接往同一个 `position_x` 上累加。

### 解法

用当前航向角 yaw 做二维旋转，把车体坐标转到世界坐标：

```
world_x = dx × cos(yaw) − dy × sin(yaw)
world_y = dx × sin(yaw) + dy × cos(yaw)
```

旋转之后，不管车头朝哪，`position_x` 永远是世界北，`position_y` 永远是世界东。

### 几何直觉

yaw=0 时：cos=1, sin=0 → world_x=dx, world_y=dy（车头朝北，坐标不转）
yaw=90° 时：cos=0, sin=1 → world_x=−dy, world_y=dx（车头朝东，传感器的X变成了世界的Y）

---

## 坐标系约定

```
世界坐标系:  X=北, Y=东, Z=上 (ENU)
车体坐标系:  X=前, Y=左, Z=上
光流传感器:  通过 swap_xy / x_direction / y_direction 修正为车体坐标系
```

