# SOARM101 实战控制指南：从代码到视觉抓取

> 基于 LeRobot 项目 scripts 目录的真实代码分析

## 📚 目录
1. [核心概念理解](#核心概念理解)
2. [代码架构分析](#代码架构分析)
3. [舵机控制详解](#舵机控制详解)
4. [视觉抓取完整实现](#视觉抓取完整实现)
5. [实战示例代码](#实战示例代码)

---

## 🎯 核心概念理解

### 1. LeRobot 的三层架构

```
┌─────────────────────────────────────────┐
│  应用层 (Application Layer)              │
│  - control_robot.py (控制脚本)           │
│  - train.py (训练脚本)                   │
│  - eval.py (评估脚本)                    │
└─────────────────────────────────────────┘
           ↓
┌─────────────────────────────────────────┐
│  机器人层 (Robot Layer)                  │
│  - ManipulatorRobot (机械臂类)           │
│  - 集成 motors + cameras                │
│  - 提供 connect/read/write 接口          │
└─────────────────────────────────────────┘
           ↓
┌─────────────────────────────────────────┐
│  硬件层 (Hardware Layer)                 │
│  - FeetechMotorsBus (舵机总线)           │
│  - IntelRealSenseCamera (相机)          │
│  - 直接与硬件通信                        │
└─────────────────────────────────────────┘
```

### 2. 坐标变换再解释

```python
# WORLD_T_TOOL: 世界坐标系 → 工具坐标系
# 用途：将相机看到的物体位置（世界坐标）转换到机器人末端位置
WORLD_T_TOOL = np.array([
    [R11, R12, R13, tx],  # 旋转矩阵R + X平移
    [R21, R22, R23, ty],  # 旋转矩阵R + Y平移
    [R31, R32, R33, tz],  # 旋转矩阵R + Z平移
    [0,   0,   0,   1 ]   # 齐次坐标
])

# N_T_TOOL: DH链末端坐标系 → 工具坐标系
# 用途：补偿DH参数链与实际末端执行器之间的偏差（如夹爪长度）
N_T_TOOL = np.array([...])  # 结构同上

# 完整的运动学链：
# 相机坐标 → (相机标定) → 世界坐标 → (WORLD_T_TOOL⁻¹) → 机器人基座 
#   → (逆运动学) → 关节角度 → (正运动学+N_T_TOOL) → 工具坐标
```

---

## 🏗️ 代码架构分析

### 核心类关系图

```python
ManipulatorRobot                    # 机械臂主类
├── leader_arms: Dict[str, FeetechMotorsBus]    # 主动臂（示教）
├── follower_arms: Dict[str, FeetechMotorsBus]  # 从动臂（执行）
├── cameras: Dict[str, Camera]                  # 相机字典
└── 方法:
    ├── connect()                    # 连接所有硬件
    ├── teleop_step()                # 遥操作步进（示教模式）
    ├── capture_observation()         # 捕获观察（关节+图像）
    ├── send_action()                # 发送动作到从动臂
    └── disconnect()                 # 断开连接

FeetechMotorsBus                    # 飞特舵机总线
├── port: str                       # 串口地址
├── motors: Dict[str, Tuple[int, str]]  # {名称: (ID, 型号)}
└── 方法:
    ├── connect()                    # 连接串口
    ├── read(data_name, motor_names) # 读取舵机数据
    ├── write(data_name, values, motor_names)  # 写入舵机数据
    └── disconnect()                 # 断开连接

IntelRealSenseCamera                # RealSense 相机
└── 方法:
    ├── connect()                    # 连接相机
    ├── read()                       # 读取 RGB + Depth
    └── disconnect()                 # 断开连接
```

---

## ⚙️ 舵机控制详解

### 1. 舵机初始化配置

```python
from lerobot.common.robot_devices.motors.configs import FeetechMotorsBusConfig
from lerobot.common.robot_devices.motors.feetech import FeetechMotorsBus

# 配置舵机总线
config = FeetechMotorsBusConfig(
    port="COM3",  # Windows串口，Linux为 /dev/ttyUSB0
    motors={
        # 格式: "舵机名称": (ID, 型号)
        "shoulder_pan":  (1, "sts3215"),   # 肩部旋转
        "shoulder_lift": (2, "sts3215"),   # 肩部抬升
        "elbow_flex":    (3, "sts3215"),   # 肘部弯曲
        "wrist_flex":    (4, "sts3215"),   # 腕部弯曲
        "wrist_roll":    (5, "sts3215"),   # 腕部旋转
        "gripper":       (6, "sts3215"),   # 夹爪
    }
)

# 创建并连接舵机总线
motor_bus = FeetechMotorsBus(config)
motor_bus.connect()
print("✅ 舵机总线已连接")
```

### 2. 读取舵机状态

```python
# 读取所有舵机的当前位置（返回 numpy 数组）
positions = motor_bus.read("Present_Position")
print(f"当前位置: {positions}")
# 输出示例: [2048, 2100, 2000, 2048, 2048, 2048]

# 读取单个舵机
gripper_pos = motor_bus.read("Present_Position", "gripper")
print(f"夹爪位置: {gripper_pos}")

# 读取多个指定舵机
arm_pos = motor_bus.read("Present_Position", 
                         ["shoulder_pan", "shoulder_lift", "elbow_flex"])

# 读取其他参数
temperatures = motor_bus.read("Present_Temperature")  # 温度
voltages = motor_bus.read("Present_Voltage")          # 电压
loads = motor_bus.read("Present_Load")                # 负载
```

### 3. 写入舵机目标位置

```python
# 写入所有舵机（必须是与舵机数量相同的数组）
goal_positions = np.array([2048, 2200, 1900, 2048, 2048, 2048])
motor_bus.write("Goal_Position", goal_positions)

# 写入单个舵机
motor_bus.write("Goal_Position", 2500, "gripper")

# 写入多个指定舵机
motor_bus.write("Goal_Position", 
                np.array([2100, 2150, 1950]),
                ["shoulder_pan", "shoulder_lift", "elbow_flex"])

# 设置运动速度（可选）
motor_bus.write("Moving_Speed", 100)  # 0-1000，越大越快
```

### 4. 舵机控制表（重要参数）

```python
# Present_Position: 当前位置（0-4095，中心值2048）
# Goal_Position:    目标位置（0-4095，中心值2048）
# Present_Temperature: 当前温度（单位：℃）
# Present_Voltage:     当前电压（单位：0.1V）
# Present_Load:        当前负载（0-1000）
# Moving_Speed:        运动速度（0-1000）
# Torque_Enable:       力矩开关（0=关闭，1=开启）
# Lock:                锁定寄存器（0=解锁，1=锁定）
```

### 5. 位置校准与转换

```python
# 原始位置值（0-4095）→ 角度（-180° ~ +180°）
def raw_to_degree(raw_value):
    """将舵机原始值转换为角度"""
    # 假设2048为中心位置（0度）
    # 4096 对应 360度
    return (raw_value - 2048) / 4096 * 360

# 角度 → 原始位置值
def degree_to_raw(degree):
    """将角度转换为舵机原始值"""
    return int(degree / 360 * 4096 + 2048)

# 使用校准数据（从 JSON 文件加载）
calibration = {
    "homing_offset": [0, -100, 50, 0, 0, 0],  # 每个舵机的零点偏移
    "drive_mode": [1, 0, 1, 0, 0, 0],         # 旋转方向（0正向，1反向）
}

motor_bus.set_calibration(calibration)
```

---

## 🤖 ManipulatorRobot 完整使用

### 1. 创建机器人实例

```python
from lerobot.common.robot_devices.robots.configs import ManipulatorRobotConfig
from lerobot.common.robot_devices.robots.manipulator import ManipulatorRobot
from lerobot.common.robot_devices.motors.configs import FeetechMotorsBusConfig
from lerobot.common.robot_devices.cameras.configs import IntelRealSenseCameraConfig

# 配置从动臂（实际执行动作）
follower_arms_config = {
    "main": FeetechMotorsBusConfig(
        port="COM3",
        motors={
            "shoulder_pan":  (1, "sts3215"),
            "shoulder_lift": (2, "sts3215"),
            "elbow_flex":    (3, "sts3215"),
            "wrist_flex":    (4, "sts3215"),
            "wrist_roll":    (5, "sts3215"),
            "gripper":       (6, "sts3215"),
        },
    )
}

# 配置相机
cameras_config = {
    "wrist_cam": IntelRealSenseCameraConfig(
        serial_number=123456789,  # 你的相机序列号
        fps=30,
        width=640,
        height=480,
        use_depth=True,
    )
}

# 创建机器人配置
robot_config = ManipulatorRobotConfig(
    type="so101",  # 机器人类型
    follower_arms=follower_arms_config,
    cameras=cameras_config,
    max_relative_target=0.1,  # 安全限制：最大相对移动幅度
)

# 实例化机器人
robot = ManipulatorRobot(robot_config)
```

### 2. 连接机器人

```python
# 连接所有硬件（舵机 + 相机）
robot.connect()
# 这会自动：
# 1. 连接所有舵机总线
# 2. 关闭力矩（安全）
# 3. 加载或运行校准
# 4. 设置机器人预设
# 5. 启用舵机力矩
# 6. 连接所有相机

print("✅ 机器人已连接")
print(f"可用臂: {robot.available_arms}")
print(f"相机数量: {robot.num_cameras}")
```

### 3. 捕获观察数据

```python
# 获取当前观察（关节状态 + 相机图像）
observation = robot.capture_observation()

# observation 是一个字典:
# {
#   "observation.state": torch.Tensor([6]),        # 6个关节位置
#   "observation.images.wrist_cam": torch.Tensor([H, W, 3])  # RGB图像
# }

# 提取关节状态
joint_positions = observation["observation.state"]
print(f"关节位置: {joint_positions}")

# 提取图像
image = observation["observation.images.wrist_cam"]
print(f"图像形状: {image.shape}")  # (480, 640, 3)

# 转换为 numpy 显示
import cv2
img_np = image.numpy().astype(np.uint8)
cv2.imshow("Wrist Camera", cv2.cvtColor(img_np, cv2.COLOR_RGB2BGR))
cv2.waitKey(1)
```

### 4. 发送控制命令

```python
import torch

# 目标关节位置（6个舵机）
target_joints = torch.tensor([
    0.0,    # shoulder_pan:  0度
    0.5,    # shoulder_lift: 28.6度 (0.5弧度)
    -0.3,   # elbow_flex:    -17.2度
    0.0,    # wrist_flex:    0度
    0.0,    # wrist_roll:    0度
    0.8,    # gripper:       夹爪闭合
])

# 发送动作（自动检查安全限制）
action_sent = robot.send_action(target_joints)

# 如果目标超出安全范围，action_sent 会被限制
if not torch.allclose(target_joints, action_sent):
    print("⚠️ 动作被限制以确保安全")
```

---

## 🎯 视觉抓取完整实现

### 完整流程代码

```python
#!/usr/bin/env python3
"""
SOARM101 视觉抓取实战代码
基于 LeRobot 真实架构
"""

import numpy as np
import torch
import cv2
from pathlib import Path

from lerobot.common.robot_devices.robots.configs import ManipulatorRobotConfig
from lerobot.common.robot_devices.robots.manipulator import ManipulatorRobot
from lerobot.common.robot_devices.motors.configs import FeetechMotorsBusConfig
from lerobot.common.robot_devices.cameras.configs import IntelRealSenseCameraConfig
from lerobot.common.kinematics.soarm101_kinematic import Robot as KinematicsRobot
from lerobot.common.kinematics.soarm101_kinematic import RobotKinematics


class SOARM101VisionGrasping:
    """SOARM101 视觉抓取系统"""
    
    def __init__(self, 
                 follower_port="COM3",
                 camera_serial=None,
                 calibration_dir=".cache/calibration"):
        """
        初始化系统
        
        Args:
            follower_port: 从动臂串口
            camera_serial: 相机序列号（None则自动检测）
            calibration_dir: 校准文件目录
        """
        
        # 1. 配置从动臂（执行机构）
        follower_config = {
            "main": FeetechMotorsBusConfig(
                port=follower_port,
                motors={
                    "shoulder_pan":  (1, "sts3215"),
                    "shoulder_lift": (2, "sts3215"),
                    "elbow_flex":    (3, "sts3215"),
                    "wrist_flex":    (4, "sts3215"),
                    "wrist_roll":    (5, "sts3215"),
                    "gripper":       (6, "sts3215"),
                },
            )
        }
        
        # 2. 配置相机
        cameras_config = {}
        if camera_serial is not None:
            cameras_config["wrist"] = IntelRealSenseCameraConfig(
                serial_number=camera_serial,
                fps=30,
                width=640,
                height=480,
                use_depth=True,
            )
        
        # 3. 创建机器人
        robot_config = ManipulatorRobotConfig(
            type="so101",
            follower_arms=follower_config,
            cameras=cameras_config,
            calibration_dir=calibration_dir,
            max_relative_target=0.05,  # 安全限制
        )
        
        self.robot = ManipulatorRobot(robot_config)
        
        # 4. 初始化运动学
        self.kinematics_robot = KinematicsRobot(robot_type="so101")
        self.kinematics = RobotKinematics()
        
        # 5. 相机标定矩阵（需要实际标定！）
        self.camera_T_base = self._get_camera_calibration()
        
        print("✅ 视觉抓取系统初始化完成")
    
    def _get_camera_calibration(self):
        """
        获取相机标定矩阵
        这里使用示例值，实际使用需要真实标定
        """
        from scipy.spatial.transform import Rotation as R
        
        # 假设相机安装在机器人上方，俯视
        rotation = R.from_euler('xyz', [180, 0, 0], degrees=True).as_matrix()
        translation = np.array([0.3, 0.0, 0.5])  # 相机位置
        
        T = np.eye(4)
        T[:3, :3] = rotation
        T[:3, 3] = translation
        
        return T
    
    def connect(self):
        """连接机器人和相机"""
        self.robot.connect()
        print("✅ 机器人已连接")
    
    def disconnect(self):
        """断开连接"""
        if self.robot.is_connected:
            self.robot.disconnect()
            print("👋 机器人已断开")
    
    def detect_object(self, color_image, depth_map):
        """
        检测物体并返回3D位置
        
        Returns:
            object_pos_camera: 物体在相机坐标系的位置 [x, y, z]
            detection_image: 标注后的图像
        """
        # 转换为 numpy
        if isinstance(color_image, torch.Tensor):
            color_image = color_image.numpy()
        if isinstance(depth_map, torch.Tensor):
            depth_map = depth_map.numpy()
        
        # 颜色阈值检测（检测红色物体）
        hsv = cv2.cvtColor(color_image, cv2.COLOR_RGB2HSV)
        lower_red = np.array([0, 100, 100])
        upper_red = np.array([10, 255, 255])
        mask = cv2.inRange(hsv, lower_red, upper_red)
        
        # 形态学操作
        kernel = np.ones((5, 5), np.uint8)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)
        
        # 查找轮廓
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, 
                                      cv2.CHAIN_APPROX_SIMPLE)
        
        if not contours:
            return None, color_image
        
        # 找最大轮廓
        largest = max(contours, key=cv2.contourArea)
        M = cv2.moments(largest)
        
        if M["m00"] == 0:
            return None, color_image
        
        # 质心像素坐标
        cx = int(M["m10"] / M["m00"])
        cy = int(M["m01"] / M["m00"])
        
        # 获取深度
        depth = depth_map[cy, cx] / 1000.0  # 毫米转米
        
        if depth == 0 or depth > 2.0:
            return None, color_image
        
        # 像素坐标 → 相机3D坐标（需要相机内参）
        # 这里简化处理，实际需要使用真实内参
        fx, fy = 600, 600  # 焦距（示例值）
        cx_cam, cy_cam = 320, 240  # 光心（示例值）
        
        x = (cx - cx_cam) * depth / fx
        y = (cy - cy_cam) * depth / fy
        z = depth
        
        object_pos_camera = np.array([x, y, z])
        
        # 绘制检测结果
        detection_image = color_image.copy()
        cv2.drawContours(detection_image, [largest], -1, (0, 255, 0), 2)
        cv2.circle(detection_image, (cx, cy), 5, (255, 0, 0), -1)
        cv2.putText(detection_image, f"D:{depth:.2f}m", (cx+10, cy),
                   cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 0), 2)
        
        print(f"✅ 检测到物体: 像素({cx}, {cy}), 深度{depth:.3f}m")
        print(f"   相机坐标: [{x:.3f}, {y:.3f}, {z:.3f}]")
        
        return object_pos_camera, detection_image
    
    def camera_to_base(self, pos_camera):
        """相机坐标 → 机器人基座坐标"""
        pos_homog = np.append(pos_camera, 1.0)
        pos_base_homog = self.camera_T_base @ pos_homog
        return pos_base_homog[:3]
    
    def plan_grasp(self, object_pos_base, approach_height=0.05):
        """
        规划抓取轨迹
        
        Returns:
            trajectory: List[np.ndarray] 关节轨迹
        """
        from scipy.spatial.transform import Rotation as R
        
        # 预抓取位姿（悬停）
        pre_grasp_pos = object_pos_base.copy()
        pre_grasp_pos[2] += approach_height
        
        # 抓取姿态（垂直向下）
        grasp_rot = R.from_euler('xyz', [180, 0, 0], degrees=True).as_matrix()
        
        # 构造齐次变换矩阵
        pre_grasp_pose = np.eye(4)
        pre_grasp_pose[:3, :3] = grasp_rot
        pre_grasp_pose[:3, 3] = pre_grasp_pos
        
        grasp_pose = np.eye(4)
        grasp_pose[:3, :3] = grasp_rot
        grasp_pose[:3, 3] = object_pos_base
        
        # 获取当前关节状态
        current_obs = self.robot.capture_observation()
        current_joints = current_obs["observation.state"].numpy()
        
        # 逆运动学求解
        print("🔢 计算预抓取关节角度...")
        pre_grasp_joints = self.kinematics.inverse_kinematics(
            self.kinematics_robot,
            current_joints,
            pre_grasp_pose,
            use_orientation=True,
            k=0.5,
            n_iter=100
        )
        
        print("🔢 计算抓取关节角度...")
        grasp_joints = self.kinematics.inverse_kinematics(
            self.kinematics_robot,
            pre_grasp_joints,
            grasp_pose,
            use_orientation=True,
            k=0.5,
            n_iter=100
        )
        
        # 生成轨迹
        trajectory = []
        
        # 1. 移动到预抓取位置
        trajectory.extend(self._interpolate(current_joints, pre_grasp_joints, 50))
        
        # 2. 下降到抓取位置
        trajectory.extend(self._interpolate(pre_grasp_joints, grasp_joints, 30))
        
        print(f"✅ 轨迹规划完成，共 {len(trajectory)} 步")
        
        return trajectory, grasp_joints
    
    def _interpolate(self, start, end, steps):
        """关节空间线性插值"""
        traj = []
        for t in np.linspace(0, 1, steps):
            joints = (1 - t) * start + t * end
            traj.append(joints)
        return traj
    
    def execute_trajectory(self, trajectory, gripper_close_step=None):
        """
        执行轨迹
        
        Args:
            trajectory: 关节轨迹
            gripper_close_step: 在哪一步闭合夹爪（None则不闭合）
        """
        print(f"🤖 开始执行轨迹，共 {len(trajectory)} 步")
        
        for i, joints in enumerate(trajectory):
            # 转换为 torch.Tensor
            action = torch.from_numpy(joints).float()
            
            # 在指定步骤闭合夹爪
            if gripper_close_step is not None and i == gripper_close_step:
                action[-1] = 1.5  # 夹爪闭合（根据实际调整）
                print("🤏 闭合夹爪")
            
            # 发送动作
            self.robot.send_action(action)
            
            # 控制频率（30Hz）
            import time
            time.sleep(1.0 / 30)
            
            if i % 10 == 0:
                print(f"  进度: {i}/{len(trajectory)}")
        
        print("✅ 轨迹执行完成")
    
    def grasp_object(self, visualize=True):
        """
        完整的视觉抓取流程
        """
        print("\n" + "="*60)
        print(" SOARM101 视觉抓取流程".center(60))
        print("="*60)
        
        # 1. 捕获观察
        print("\n📷 步骤1: 捕获场景")
        obs = self.robot.capture_observation()
        
        if "observation.images.wrist" not in obs:
            print("❌ 未配置相机，无法执行视觉抓取")
            return False
        
        color_image = obs["observation.images.wrist"]
        
        # 获取深度图（需要修改相机读取代码）
        # 这里简化，假设已有深度图
        depth_map = np.zeros((480, 640), dtype=np.uint16)
        
        # 2. 检测物体
        print("\n🔍 步骤2: 检测物体")
        object_pos_cam, detection_img = self.detect_object(color_image, depth_map)
        
        if object_pos_cam is None:
            print("❌ 未检测到物体")
            return False
        
        if visualize:
            cv2.imshow("Detection", cv2.cvtColor(detection_img, 
                                                 cv2.COLOR_RGB2BGR))
            cv2.waitKey(1000)
        
        # 3. 坐标转换
        print("\n📍 步骤3: 坐标转换")
        object_pos_base = self.camera_to_base(object_pos_cam)
        print(f"   基座坐标: {object_pos_base}")
        
        # 4. 规划轨迹
        print("\n📐 步骤4: 规划抓取轨迹")
        try:
            trajectory, grasp_joints = self.plan_grasp(object_pos_base)
        except Exception as e:
            print(f"❌ 轨迹规划失败: {e}")
            return False
        
        # 5. 执行抓取
        print("\n🤖 步骤5: 执行抓取动作")
        self.execute_trajectory(trajectory, gripper_close_step=len(trajectory)-10)
        
        print("\n🎉 抓取完成!")
        print("="*60)
        
        return True


# ============================================================================
# 主程序
# ============================================================================

def main():
    """主函数"""
    
    # 创建系统
    system = SOARM101VisionGrasping(
        follower_port="COM3",        # 修改为你的串口
        camera_serial=123456789,     # 修改为你的相机序列号
        calibration_dir=".cache/calibration"
    )
    
    try:
        # 连接机器人
        system.connect()
        
        # 执行抓取
        success = system.grasp_object(visualize=True)
        
        if success:
            print("✅ 任务成功!")
        else:
            print("❌ 任务失败")
        
    except KeyboardInterrupt:
        print("\n⚠️ 用户中断")
    except Exception as e:
        print(f"\n❌ 错误: {e}")
        import traceback
        traceback.print_exc()
    finally:
        # 断开连接
        system.disconnect()


if __name__ == "__main__":
    main()
```

---

## 🔧 实用工具脚本

### 1. 查找串口

```python
# 运行脚本查找舵机串口
python lerobot/scripts/find_motors_bus_port.py
```

### 2. 配置单个舵机

```python
# 设置舵机ID和波特率
python lerobot/scripts/configure_motor.py \
    --port COM3 \
    --brand feetech \
    --model sts3215 \
    --ID 1 \
    --baudrate 1000000
```

### 3. 遥操作测试

```python
# 最高频率遥操作（不带相机）
python lerobot/scripts/control_robot.py \
    --robot.type=so101 \
    --robot.cameras='{}' \
    --control.type=teleoperate

# 带相机的遥操作（30Hz）
python lerobot/scripts/control_robot.py \
    --robot.type=so101 \
    --control.type=teleoperate \
    --control.fps=30
```

### 4. 录制演示数据

```python
# 录制一个测试episode
python lerobot/scripts/control_robot.py \
    --robot.type=so101 \
    --control.type=record \
    --control.fps=30 \
    --control.single_task="抓取乐高积木" \
    --control.repo_id=$USER/test_grasp \
    --control.num_episodes=1 \
    --control.push_to_hub=False
```

---

## 📊 调试技巧

### 1. 实时监控舵机状态

```python
import time
import numpy as np

# 持续读取舵机状态
while True:
    positions = motor_bus.read("Present_Position")
    temps = motor_bus.read("Present_Temperature")
    loads = motor_bus.read("Present_Load")
    
    print(f"位置: {positions}")
    print(f"温度: {temps}℃")
    print(f"负载: {loads}")
    print("-" * 50)
    
    time.sleep(0.1)
```

### 2. 测试单个关节

```python
# 测试单个舵机的运动范围
motor_name = "shoulder_pan"

print(f"测试 {motor_name}")
current = motor_bus.read("Present_Position", motor_name)[0]
print(f"当前位置: {current}")

# 小幅度移动
for offset in [-100, -50, 0, 50, 100]:
    target = current + offset
    print(f"移动到: {target}")
    motor_bus.write("Goal_Position", target, motor_name)
    time.sleep(1)

# 回到原位
motor_bus.write("Goal_Position", current, motor_name)
```

### 3. 可视化关节轨迹

```python
import matplotlib.pyplot as plt

# 记录轨迹执行过程
positions_history = []

for joints in trajectory:
    action = torch.from_numpy(joints).float()
    robot.send_action(action)
    
    # 读取实际位置
    obs = robot.capture_observation()
    actual_pos = obs["observation.state"].numpy()
    positions_history.append(actual_pos)
    
    time.sleep(1/30)

# 绘制
positions_history = np.array(positions_history)
for i in range(6):
    plt.plot(positions_history[:, i], label=f"Joint {i+1}")
plt.legend()
plt.xlabel("Step")
plt.ylabel("Position (rad)")
plt.title("Joint Trajectory")
plt.show()
```

---

## ⚠️ 常见问题排查

### 问题1: 串口连接失败
```python
# 错误: Failed to open port 'COM3'
# 解决:
# 1. 检查串口号是否正确
# 2. 确保没有其他程序占用串口
# 3. Windows: 检查设备管理器
# 4. Linux: 检查权限 sudo chmod 666 /dev/ttyUSB0
```

### 问题2: 舵机不动
```python
# 检查力矩是否启用
torque_status = motor_bus.read("Torque_Enable")
print(f"力矩状态: {torque_status}")  # 应该全是1

# 启用力矩
motor_bus.write("Torque_Enable", 1)
```

### 问题3: 逆运动学求解失败
```python
# 原因: 目标位置超出工作空间
# 解决: 检查目标位置是否合理
print(f"工作空间范围: {robot.workspace}")

# 或降低运动增益
target_joints = kinematics.inverse_kinematics(
    robot, current, target_pose,
    k=0.3,  # 降低增益（原0.8）
    n_iter=200  # 增加迭代次数
)
```

### 问题4: 相机深度为0
```python
# 检查物体表面是否反光
# 检查距离是否在有效范围（0.3-3m）
# 调整红外发射器功率（如果支持）
```

---

## 📚 进阶阅读

1. **LeRobot 文档**
   - GitHub: https://github.com/huggingface/lerobot
   - 示例: `examples/7_get_started_with_real_robot.md`

2. **飞特舵机文档**
   - 查看 `lerobot/common/robot_devices/motors/feetech.py`
   - 控制表: `MODEL_CONTROL_TABLE`

3. **运动学模块**
   - 源码: `lerobot/common/kinematics/soarm101_kinematic.py`
   - DH参数表: `ROBOT_DH_TABLES`

4. **训练策略**
   - 录制数据后，使用 `train.py` 训练 ACT/Diffusion 策略
   - 然后用策略控制机器人: `--control.policy.path=...`

---

## 🎓 总结

### 核心要点

1. **三层架构**: Application → Robot → Hardware
2. **舵机控制**: `read("Present_Position")` / `write("Goal_Position", values)`
3. **观察捕获**: `robot.capture_observation()` → 关节状态 + 图像
4. **动作发送**: `robot.send_action(torch.Tensor)` → 执行
5. **运动学**: 相机坐标 → 基座坐标 → 逆运动学 → 关节角度

### 下一步

1. ✅ 连接硬件，测试舵机和相机
2. ✅ 进行相机标定（重要！）
3. ✅ 调整物体检测算法（HSV阈值）
4. ✅ 测试单步运动，验证运动学
5. ✅ 完整抓取流程测试
6. ✅ 录制演示数据，训练策略

祝您成功！🚀
