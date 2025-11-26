# SOARM101 位置控制快速入门

## 🎯 目标
控制 SOARM101 机械臂末端到达您指定的三维坐标（基座标系）

## 📦 第一步：准备工作

### 1. 确认环境
```bash
# 确保已安装必要的包
pip install numpy scipy torch
```

### 2. 找到您的串口号

**Windows:**
```powershell
# 运行脚本查找串口
python lerobot/scripts/find_motors_bus_port.py
```
输出示例：`COM3`

**Linux:**
```bash
ls /dev/ttyUSB*
```
输出示例：`/dev/ttyUSB0`

---

## 🚀 第二步：运行控制脚本

我已经为您创建了 `simple_position_control.py`，这是最简单的控制脚本。

### 方式一：直接运行（推荐首次使用）

```bash
# 仅计算模式（不连接真实机器人，安全测试）
python simple_position_control.py
```

这会：
- ✅ 测试运动学计算
- ✅ 检查目标位置是否可达
- ✅ 显示需要的关节角度
- ❌ 不会实际移动机器人

### 方式二：指定目标坐标

```bash
# 控制到指定位置（仍是计算模式）
python simple_position_control.py --x 0.25 --y 0.0 --z 0.15
```

参数说明：
- `--x`: X坐标（前后，单位：米）
- `--y`: Y坐标（左右，单位：米）
- `--z`: Z坐标（上下，单位：米）

### 方式三：连接真实机器人

```bash
# ⚠️ 确认安全后再运行！
python simple_position_control.py --real --port COM3 --x 0.25 --y 0.0 --z 0.15
```

---

## 📝 第三步：修改代码中的目标位置

打开 `simple_position_control.py`，找到主函数中的配置部分：

```python
# ========== 配置参数 ==========

# 串口配置
PORT = "COM3"  # 改成您的串口

# 是否使用真实机器人
USE_REAL_ROBOT = False  # 测试通过后改为 True

# 目标位置（基座标系，单位：米）
target_position = np.array([0.25, 0.0, 0.15])
#                            ^^^  ^^^  ^^^
#                            X前后 Y左右 Z上下

# 末端姿态
target_orientation = "down"  # 或 "forward"

# 运动时间
duration = 3.0  # 秒
```

### 工作空间参考（SOARM101）

```
基座标系原点：机器人基座中心

     Z↑
      |
      |_____ Y (左)
     /
    /
   X (前)

工作空间范围：
  X: 0.10 ~ 0.35 m  (前后)
  Y: -0.15 ~ 0.15 m (左右)
  Z: 0.05 ~ 0.30 m  (上下)
```

---

## 🎮 第四步：交互模式（手动输入坐标）

```bash
# 启动交互模式
python simple_position_control.py --mode interactive
```

然后按提示输入：
```
请输入配置:
串口号 (默认 COM3): COM3
使用真实机器人? (y/n, 默认 n): n

请输入目标位置（基座标系，单位：米）
输入 'q' 退出, 't' 测试工作空间, 'h' 回到初始位置
X (前后, 0.1-0.35): 0.25
Y (左右, -0.15-0.15): 0.0
Z (上下, 0.05-0.3): 0.15
运动时间 (秒, 默认 3.0): 3.0
```

---

## 📊 第五步：测试工作空间

```bash
# 测试哪些位置可达
python simple_position_control.py --mode test
```

这会随机生成20个点，测试它们是否在工作空间内。

---

## 💡 完整使用示例

### 示例1：移动到桌面抓取位置

```python
# 在代码中修改
target_position = np.array([0.25, 0.0, 0.05])  # 低位，准备抓取
target_orientation = "down"  # 垂直向下
duration = 3.0
```

### 示例2：移动到多个点

```python
positions = [
    np.array([0.25, 0.0, 0.15]),   # 点1：正前方
    np.array([0.20, 0.10, 0.15]),  # 点2：右前方
    np.array([0.20, -0.10, 0.15]), # 点3：左前方
]

for pos in positions:
    controller.move_to_position(pos, duration=2.0)
    time.sleep(1)  # 停留1秒
```

### 示例3：Python 脚本中调用

```python
from simple_position_control import SimplePositionController
import numpy as np

# 创建控制器
controller = SimplePositionController(
    port="COM3",
    use_real_robot=False  # 先测试
)

# 移动到目标
success = controller.move_to_position(
    target_position=np.array([0.25, 0.0, 0.15]),
    target_orientation="down",
    duration=3.0
)

# 断开连接
controller.disconnect()
```

---

## 🔧 常见问题

### Q1: 提示"目标位置超出工作空间"？
**A:** 检查您的坐标是否在范围内：
```python
# 太远了
target = [0.50, 0.0, 0.15]  # ❌ X超出范围

# 合理的位置
target = [0.25, 0.0, 0.15]  # ✅
```

### Q2: 如何知道当前机械臂在哪里？
**A:** 使用 `get_current_joints()` 方法：
```python
current_joints = controller.get_current_joints()
# 输出: 当前关节角度

# 计算当前位置
current_pose = controller.kinematics.forward_kinematics(
    controller.kinematics_robot, current_joints
)
current_position = current_pose[:3, 3]
print(f"当前位置: {current_position}")
```

### Q3: 机器人不动？
**A:** 检查：
1. 是否设置了 `USE_REAL_ROBOT = True`
2. 串口是否正确
3. 舵机是否上电
4. 是否运行了 `robot.connect()`

### Q4: 运动太快/太慢？
**A:** 调整 `duration` 参数：
```python
duration = 5.0  # 更慢（5秒）
duration = 1.0  # 更快（1秒）
```

### Q5: 想改变末端姿态？
**A:** 修改 `target_orientation`：
```python
# 垂直向下（抓取）
target_orientation = "down"

# 水平向前（推动）
target_orientation = "forward"

# 自定义姿态（高级）
from scipy.spatial.transform import Rotation as R
custom_rot = R.from_euler('xyz', [180, 0, 45], degrees=True).as_matrix()
# 然后在代码中使用这个旋转矩阵
```

---

## 📋 完整命令速查

```bash
# 1. 仅计算测试（默认位置）
python simple_position_control.py

# 2. 指定坐标测试
python simple_position_control.py --x 0.25 --y 0.0 --z 0.15

# 3. 连接真实机器人
python simple_position_control.py --real --port COM3 --x 0.25 --y 0.0 --z 0.15

# 4. 交互模式
python simple_position_control.py --mode interactive

# 5. 测试工作空间
python simple_position_control.py --mode test

# 6. 查看帮助
python simple_position_control.py --help
```

---

## 🎯 下一步

成功控制到单个位置后，您可以：

1. **录制轨迹**：移动到多个点
2. **添加视觉**：结合相机检测物体
3. **抓取任务**：控制夹爪闭合
4. **轨迹优化**：使用样条曲线平滑轨迹

参考完整文档：
- `SOARM101_PRACTICAL_CONTROL_GUIDE.md` - 深度实战指南
- `SOARM101_VISION_GRASPING_GUIDE.md` - 视觉抓取指南

---

## ⚠️ 安全提示

1. **首次运行务必使用计算模式** (`USE_REAL_ROBOT = False`)
2. **确认目标位置在工作空间内**
3. **给机械臂留出足够活动空间**
4. **随时准备按急停按钮**
5. **从慢速开始** (`duration` 设大一些)

祝您使用顺利！🚀
