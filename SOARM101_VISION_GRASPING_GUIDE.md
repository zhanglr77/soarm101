# SOARM101 基于 D435 相机的视觉抓取完整指南

## 📋 目录
1. [坐标变换解释](#坐标变换解释)
2. [环境准备](#环境准备)
3. [硬件连接与测试](#硬件连接与测试)
4. [视觉抓取实现步骤](#视觉抓取实现步骤)
5. [完整示例代码](#完整示例代码)

---

## 🔍 坐标变换解释

### **WORLD_T_TOOL** - 世界坐标系到工具坐标系的变换
这是一个 4x4 齐次变换矩阵，定义了**世界坐标系**（通常是固定在桌面或机器人基座的参考系）到**工具坐标系**（通常是末端执行器/夹爪的坐标系）之间的关系。

```python
WORLD_T_TOOL = np.array([
    [0.707107, 0.0, 0.707107, -0.0079],      # 旋转和X位移
    [0.0, 1.0, 0.0, -0.000218121],           # 旋转和Y位移
    [-0.707107, 0.0, 0.707107, -0.0981274],  # 旋转和Z位移
    [0.0, 0.0, 0.0, 1.0]                     # 齐次坐标
])
```

**作用：**
- 前3x3部分：旋转矩阵（描述末端执行器相对于世界坐标系的方向）
- 第4列前3行：平移向量（描述末端执行器相对于世界坐标系的位置，单位：米）
- 用于将相机检测到的物体位置（世界坐标）转换为机器人末端执行器的目标位置

### **N_T_TOOL** - 第N个关节坐标系到工具坐标系的变换
这是从DH参数链最后一个关节坐标系（第N个坐标系）到实际工具/末端执行器坐标系的变换。

```python
N_T_TOOL = np.array([
    [0.707107, 0.0, 0.707107, -0.0079],
    [0.0, 1.0, 0.0, -0.000218121],
    [-0.707107, 0.0, 0.707107, -0.0981274],
    [0.0, 0.0, 0.0, 1.0]
])
```

**作用：**
- 补偿DH参数链和实际末端工具之间的偏差
- 包含夹爪的长度和方向偏移
- 在运动学计算中将DH坐标系转换到实际工具坐标系

### **为什么需要这些变换？**
```
相机坐标 → 世界坐标 → 基座坐标 → DH链坐标 → 工具坐标
          ↑             ↑            ↑           ↑
       相机标定    WORLD_T_TOOL⁻¹   运动学计算  N_T_TOOL
```

---

## 🛠️ 环境准备

### 1. 安装依赖包

```powershell
# 安装 Intel RealSense SDK
# 访问 https://github.com/IntelRealSense/librealsense/releases
# 下载并安装 Windows 版本的 Intel.RealSense.SDK.exe

# 安装 Python 包
pip install pyrealsense2
pip install numpy scipy opencv-python pillow
pip install open3d  # 可选，用于3D可视化

# 验证安装
python -c "import pyrealsense2 as rs; print(rs.__version__)"
```

### 2. 验证 D435 相机连接

```powershell
# 查找连接的 RealSense 相机
python lerobot/common/robot_devices/cameras/intelrealsense.py --images-dir outputs/test_d435
```

---

## 🔌 硬件连接与测试

### 步骤 1：测试 D435 相机

创建测试脚本 `test_d435_camera.py`：

```python
import numpy as np
import cv2
from lerobot.common.robot_devices.cameras.configs import IntelRealSenseCameraConfig
from lerobot.common.robot_devices.cameras.intelrealsense import IntelRealSenseCamera

# 查找相机序列号
from lerobot.common.robot_devices.cameras.intelrealsense import find_cameras

cameras_info = find_cameras()
print("检测到的相机:")
for cam in cameras_info:
    print(f"  序列号: {cam['serial_number']}, 名称: {cam['name']}")

# 使用第一个相机
if cameras_info:
    serial_number = cameras_info[0]['serial_number']
    
    # 配置相机（包含深度信息）
    config = IntelRealSenseCameraConfig(
        serial_number=serial_number,
        fps=30,
        width=640,
        height=480,
        use_depth=True  # 启用深度图
    )
    
    # 连接相机
    camera = IntelRealSenseCamera(config)
    camera.connect()
    print(f"相机已连接: {serial_number}")
    
    # 捕获图像
    try:
        for i in range(30):  # 预热
            camera.read()
        
        # 读取彩色图像和深度图
        color_image, depth_map = camera.read()
        
        print(f"彩色图像形状: {color_image.shape}")
        print(f"深度图形状: {depth_map.shape}")
        
        # 显示图像
        cv2.imshow('Color Image', cv2.cvtColor(color_image, cv2.COLOR_RGB2BGR))
        cv2.imshow('Depth Map', depth_map)
        cv2.waitKey(0)
        cv2.destroyAllWindows()
        
    finally:
        camera.disconnect()
        print("相机已断开")
```

运行测试：
```powershell
python test_d435_camera.py
```

### 步骤 2：相机标定（获取相机到世界坐标系的变换）

```python
import numpy as np

# 相机标定矩阵（需要实际标定获取）
# 这是一个示例，您需要使用标定板进行实际标定
CAMERA_T_WORLD = np.array([
    [1.0, 0.0, 0.0, 0.0],    # 假设相机Z轴指向前方
    [0.0, 1.0, 0.0, 0.0],
    [0.0, 0.0, 1.0, 0.5],    # 相机高度 0.5米
    [0.0, 0.0, 0.0, 1.0]
])

# 相机内参（从 RealSense 获取）
def get_camera_intrinsics(camera):
    """获取相机内参"""
    import pyrealsense2 as rs
    
    profile = camera.camera.get_active_profile()
    color_profile = rs.video_stream_profile(profile.get_stream(rs.stream.color))
    intrinsics = color_profile.get_intrinsics()
    
    # 构建相机内参矩阵
    K = np.array([
        [intrinsics.fx, 0, intrinsics.ppx],
        [0, intrinsics.fy, intrinsics.ppy],
        [0, 0, 1]
    ])
    
    return K, intrinsics

# 使用示例
# K, intrinsics = get_camera_intrinsics(camera)
# print("相机内参矩阵:\n", K)
```

---

## 🎯 视觉抓取实现步骤

### 完整流程

```
1. 捕获 RGB-D 图像
   ↓
2. 目标检测/分割（找到要抓取的物体）
   ↓
3. 获取物体3D位置（使用深度信息）
   ↓
4. 坐标变换（相机坐标 → 世界坐标 → 机器人基座坐标）
   ↓
5. 逆运动学求解（计算关节角度）
   ↓
6. 执行抓取动作
```

---

## 💻 完整示例代码

创建 `vision_grasping_demo.py`：

```python
#!/usr/bin/env python3
"""
SOARM101 基于 D435 相机的视觉抓取演示
"""

import numpy as np
import cv2
from scipy.spatial.transform import Rotation as R
from lerobot.common.robot_devices.cameras.configs import IntelRealSenseCameraConfig
from lerobot.common.robot_devices.cameras.intelrealsense import IntelRealSenseCamera
from lerobot.common.kinematics.soarm101_kinematic import Robot, RobotKinematics, RobotUtils


class VisionGraspingSystem:
    """视觉抓取系统"""
    
    def __init__(self, camera_serial_number=None):
        """
        初始化系统
        
        Args:
            camera_serial_number: D435相机序列号（None则自动检测）
        """
        # 初始化机器人
        self.robot = Robot(robot_type="so101")
        self.kinematics = RobotKinematics()
        
        # 初始化相机
        self._init_camera(camera_serial_number)
        
        # 相机到机器人基座的变换（需要标定！）
        # 这里提供一个示例变换，实际使用时需要进行标定
        self.camera_T_base = self._default_camera_calibration()
        
        print("✅ 视觉抓取系统初始化完成")
    
    def _init_camera(self, serial_number):
        """初始化 D435 相机"""
        from lerobot.common.robot_devices.cameras.intelrealsense import find_cameras
        
        if serial_number is None:
            cameras_info = find_cameras()
            if not cameras_info:
                raise RuntimeError("未检测到 RealSense 相机")
            serial_number = cameras_info[0]['serial_number']
            print(f"使用相机: {serial_number}")
        
        config = IntelRealSenseCameraConfig(
            serial_number=serial_number,
            fps=30,
            width=640,
            height=480,
            use_depth=True
        )
        
        self.camera = IntelRealSenseCamera(config)
        self.camera.connect()
        print(f"📷 相机已连接: {serial_number}")
        
        # 获取相机内参
        self.camera_intrinsics = self._get_camera_intrinsics()
    
    def _get_camera_intrinsics(self):
        """获取相机内参"""
        import pyrealsense2 as rs
        
        profile = self.camera.camera.get_active_profile()
        color_profile = rs.video_stream_profile(profile.get_stream(rs.stream.color))
        intrinsics = color_profile.get_intrinsics()
        
        K = np.array([
            [intrinsics.fx, 0, intrinsics.ppx],
            [0, intrinsics.fy, intrinsics.ppy],
            [0, 0, 1]
        ])
        
        return {
            'K': K,
            'fx': intrinsics.fx,
            'fy': intrinsics.fy,
            'ppx': intrinsics.ppx,
            'ppy': intrinsics.ppy
        }
    
    def _default_camera_calibration(self):
        """
        默认相机标定参数（示例）
        实际使用时需要通过标定板或其他方法进行精确标定
        
        假设：
        - 相机安装在机器人上方
        - 相机Z轴指向下方（俯视）
        - 距离工作台面 0.5米
        """
        # 旋转：相机坐标系到机器人基座坐标系
        # 相机: X-右, Y-下, Z-前
        # 机器人: X-前, Y-左, Z-上
        rotation = R.from_euler('xyz', [180, 0, 0], degrees=True).as_matrix()
        
        # 平移：相机相对于机器人基座的位置
        translation = np.array([0.3, 0.0, 0.5])  # [前, 左, 上]
        
        # 构建变换矩阵
        T = np.eye(4)
        T[:3, :3] = rotation
        T[:3, 3] = translation
        
        return T
    
    def capture_scene(self):
        """捕获场景图像"""
        # 预热几帧
        for _ in range(5):
            self.camera.read()
        
        # 捕获实际图像
        color_image, depth_map = self.camera.read()
        return color_image, depth_map
    
    def detect_object(self, color_image, depth_map, method='color_threshold'):
        """
        检测物体并获取3D位置
        
        Args:
            color_image: RGB图像
            depth_map: 深度图
            method: 检测方法 ('color_threshold', 'contour', 'aruco' 等)
        
        Returns:
            object_position_camera: 物体在相机坐标系中的3D位置 [x, y, z]
            detection_image: 带检测结果的图像（用于可视化）
        """
        if method == 'color_threshold':
            return self._detect_by_color(color_image, depth_map)
        elif method == 'contour':
            return self._detect_by_contour(color_image, depth_map)
        else:
            raise ValueError(f"未知的检测方法: {method}")
    
    def _detect_by_color(self, color_image, depth_map):
        """通过颜色阈值检测物体（示例：检测红色物体）"""
        # 转换到HSV色彩空间
        hsv = cv2.cvtColor(color_image, cv2.COLOR_RGB2HSV)
        
        # 红色阈值范围（可调整）
        lower_red1 = np.array([0, 100, 100])
        upper_red1 = np.array([10, 255, 255])
        lower_red2 = np.array([160, 100, 100])
        upper_red2 = np.array([180, 255, 255])
        
        # 创建掩码
        mask1 = cv2.inRange(hsv, lower_red1, upper_red1)
        mask2 = cv2.inRange(hsv, lower_red2, upper_red2)
        mask = mask1 | mask2
        
        # 形态学操作去噪
        kernel = np.ones((5, 5), np.uint8)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)
        
        # 查找轮廓
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        
        if not contours:
            print("⚠️  未检测到物体")
            return None, color_image
        
        # 找到最大轮廓
        largest_contour = max(contours, key=cv2.contourArea)
        
        # 计算质心
        M = cv2.moments(largest_contour)
        if M["m00"] == 0:
            return None, color_image
        
        cx = int(M["m10"] / M["m00"])
        cy = int(M["m01"] / M["m00"])
        
        # 获取该点的深度（单位：毫米）
        depth = depth_map[cy, cx] / 1000.0  # 转换为米
        
        if depth == 0 or depth > 2.0:  # 深度无效
            print(f"⚠️  深度值无效: {depth} 米")
            return None, color_image
        
        # 像素坐标转相机3D坐标
        fx = self.camera_intrinsics['fx']
        fy = self.camera_intrinsics['fy']
        ppx = self.camera_intrinsics['ppx']
        ppy = self.camera_intrinsics['ppy']
        
        x_camera = (cx - ppx) * depth / fx
        y_camera = (cy - ppy) * depth / fy
        z_camera = depth
        
        object_position_camera = np.array([x_camera, y_camera, z_camera])
        
        # 绘制检测结果
        detection_image = color_image.copy()
        cv2.drawContours(detection_image, [largest_contour], -1, (0, 255, 0), 2)
        cv2.circle(detection_image, (cx, cy), 5, (255, 0, 0), -1)
        cv2.putText(detection_image, f"Depth: {depth:.3f}m", (cx + 10, cy),
                   cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 2)
        
        print(f"✅ 检测到物体位置（相机坐标）: [{x_camera:.3f}, {y_camera:.3f}, {z_camera:.3f}]")
        
        return object_position_camera, detection_image
    
    def _detect_by_contour(self, color_image, depth_map):
        """通过轮廓检测物体"""
        # 转换为灰度图
        gray = cv2.cvtColor(color_image, cv2.COLOR_RGB2GRAY)
        
        # 高斯模糊
        blurred = cv2.GaussianBlur(gray, (5, 5), 0)
        
        # 边缘检测
        edges = cv2.Canny(blurred, 50, 150)
        
        # 查找轮廓
        contours, _ = cv2.findContours(edges, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        
        # 其余处理同上...
        # （可参考 _detect_by_color 的实现）
        pass
    
    def camera_to_robot_coordinates(self, position_camera):
        """
        将相机坐标系中的位置转换到机器人基座坐标系
        
        Args:
            position_camera: 相机坐标系中的3D位置 [x, y, z]
        
        Returns:
            position_robot: 机器人基座坐标系中的3D位置 [x, y, z]
        """
        # 转换为齐次坐标
        position_camera_homog = np.append(position_camera, 1.0)
        
        # 应用变换
        position_robot_homog = self.camera_T_base @ position_camera_homog
        
        # 提取3D位置
        position_robot = position_robot_homog[:3]
        
        print(f"坐标转换: 相机 {position_camera} → 机器人 {position_robot}")
        
        return position_robot
    
    def plan_grasp_pose(self, object_position_robot, approach_height=0.1):
        """
        规划抓取位姿
        
        Args:
            object_position_robot: 物体在机器人基座坐标系中的位置
            approach_height: 接近高度（抓取前悬停的高度）
        
        Returns:
            pre_grasp_pose: 预抓取位姿（4x4矩阵）
            grasp_pose: 抓取位姿（4x4矩阵）
        """
        # 预抓取位姿（在物体上方）
        pre_grasp_position = object_position_robot.copy()
        pre_grasp_position[2] += approach_height  # 提升高度
        
        # 抓取姿态（末端执行器垂直向下）
        grasp_orientation = R.from_euler('xyz', [180, 0, 0], degrees=True).as_matrix()
        
        # 构建预抓取位姿矩阵
        pre_grasp_pose = np.eye(4)
        pre_grasp_pose[:3, :3] = grasp_orientation
        pre_grasp_pose[:3, 3] = pre_grasp_position
        
        # 构建抓取位姿矩阵
        grasp_pose = np.eye(4)
        grasp_pose[:3, :3] = grasp_orientation
        grasp_pose[:3, 3] = object_position_robot
        
        return pre_grasp_pose, grasp_pose
    
    def compute_inverse_kinematics(self, target_pose, current_joints):
        """
        计算逆运动学
        
        Args:
            target_pose: 目标位姿（4x4矩阵）
            current_joints: 当前关节角度
        
        Returns:
            target_joints: 目标关节角度
        """
        try:
            target_joints = self.kinematics.inverse_kinematics(
                self.robot,
                current_joints,
                target_pose,
                use_orientation=True,
                k=0.5,
                n_iter=100
            )
            
            # 检查关节限位
            self.robot.check_joint_limits(target_joints)
            
            print(f"✅ 逆运动学求解成功: {np.rad2deg(target_joints)}")
            return target_joints
            
        except Exception as e:
            print(f"❌ 逆运动学求解失败: {e}")
            return None
    
    def execute_grasp(self, object_position_camera, current_joints, visualize=True):
        """
        执行完整的抓取流程
        
        Args:
            object_position_camera: 物体在相机坐标系中的位置
            current_joints: 当前关节角度
            visualize: 是否可视化
        
        Returns:
            success: 是否成功
            trajectory: 关节轨迹
        """
        print("\n" + "="*50)
        print("🤖 开始执行抓取任务")
        print("="*50)
        
        # 1. 坐标转换
        print("\n📍 步骤 1: 坐标转换")
        object_position_robot = self.camera_to_robot_coordinates(object_position_camera)
        
        # 2. 规划抓取位姿
        print("\n📐 步骤 2: 规划抓取位姿")
        pre_grasp_pose, grasp_pose = self.plan_grasp_pose(object_position_robot)
        
        # 3. 计算逆运动学 - 预抓取
        print("\n🔢 步骤 3: 计算预抓取关节角度")
        pre_grasp_joints = self.compute_inverse_kinematics(pre_grasp_pose, current_joints)
        
        if pre_grasp_joints is None:
            print("❌ 预抓取位姿不可达")
            return False, None
        
        # 4. 计算逆运动学 - 抓取
        print("\n🔢 步骤 4: 计算抓取关节角度")
        grasp_joints = self.compute_inverse_kinematics(grasp_pose, pre_grasp_joints)
        
        if grasp_joints is None:
            print("❌ 抓取位姿不可达")
            return False, None
        
        # 5. 生成轨迹
        print("\n📊 步骤 5: 生成运动轨迹")
        trajectory = {
            'current_to_pre_grasp': self.interpolate_joints(current_joints, pre_grasp_joints, steps=50),
            'pre_grasp_to_grasp': self.interpolate_joints(pre_grasp_joints, grasp_joints, steps=30),
            'grasp_to_pre_grasp': self.interpolate_joints(grasp_joints, pre_grasp_joints, steps=30),
        }
        
        print(f"  - 移动到预抓取: {len(trajectory['current_to_pre_grasp'])} 步")
        print(f"  - 下降抓取: {len(trajectory['pre_grasp_to_grasp'])} 步")
        print(f"  - 返回预抓取: {len(trajectory['grasp_to_pre_grasp'])} 步")
        
        # 6. 可视化（可选）
        if visualize:
            self.visualize_trajectory(trajectory)
        
        print("\n✅ 抓取规划完成！")
        print("="*50)
        
        return True, trajectory
    
    def interpolate_joints(self, start_joints, end_joints, steps=50):
        """关节空间线性插值"""
        trajectory = []
        for t in np.linspace(0, 1, steps):
            joints = (1 - t) * start_joints + t * end_joints
            trajectory.append(joints)
        return np.array(trajectory)
    
    def visualize_trajectory(self, trajectory):
        """可视化运动轨迹"""
        import matplotlib.pyplot as plt
        
        fig, axes = plt.subplots(2, 3, figsize=(15, 8))
        fig.suptitle('SOARM101 关节轨迹', fontsize=16)
        
        all_joints = np.vstack([
            trajectory['current_to_pre_grasp'],
            trajectory['pre_grasp_to_grasp'],
            trajectory['grasp_to_pre_grasp']
        ])
        
        for i in range(6):
            ax = axes[i // 3, i % 3]
            ax.plot(np.rad2deg(all_joints[:, i]))
            ax.set_title(f'关节 {i+1}')
            ax.set_xlabel('步数')
            ax.set_ylabel('角度 (度)')
            ax.grid(True)
        
        plt.tight_layout()
        plt.show()
    
    def run_demo(self):
        """运行演示程序"""
        try:
            print("\n" + "="*60)
            print(" SOARM101 视觉抓取演示".center(60))
            print("="*60)
            
            # 当前关节角度（假设初始状态）
            current_joints = np.array([0.0, 0.0, 0.0, 0.0, 0.0, 0.0])
            
            # 1. 捕获场景
            print("\n📷 捕获场景...")
            color_image, depth_map = self.capture_scene()
            
            # 2. 检测物体
            print("\n🔍 检测物体...")
            object_position_camera, detection_image = self.detect_object(
                color_image, depth_map, method='color_threshold'
            )
            
            if object_position_camera is None:
                print("❌ 未能检测到物体，程序结束")
                return
            
            # 显示检测结果
            cv2.imshow('Detection Result', cv2.cvtColor(detection_image, cv2.COLOR_RGB2BGR))
            cv2.waitKey(1000)
            cv2.destroyAllWindows()
            
            # 3. 执行抓取
            success, trajectory = self.execute_grasp(
                object_position_camera,
                current_joints,
                visualize=True
            )
            
            if success:
                print("\n🎉 抓取任务规划成功！")
                print("\n💡 提示：在实际机器人上执行时，需要：")
                print("   1. 连接到实际的 SOARM101 机器人")
                print("   2. 使用 trajectory 数据发送关节命令")
                print("   3. 在合适的时机控制夹爪开合")
            else:
                print("\n❌ 抓取任务规划失败")
        
        finally:
            # 清理资源
            self.camera.disconnect()
            print("\n👋 演示结束，相机已断开")
    
    def __del__(self):
        """析构函数"""
        if hasattr(self, 'camera') and self.camera.is_connected:
            self.camera.disconnect()


# ============================================================================
# 主程序
# ============================================================================

def main():
    """主函数"""
    try:
        # 创建视觉抓取系统
        system = VisionGraspingSystem()
        
        # 运行演示
        system.run_demo()
        
    except KeyboardInterrupt:
        print("\n\n⚠️  用户中断")
    except Exception as e:
        print(f"\n\n❌ 错误: {e}")
        import traceback
        traceback.print_exc()


if __name__ == "__main__":
    main()
```

---

## 🚀 运行步骤

### 1. 运行完整演示

```powershell
python vision_grasping_demo.py
```

### 2. 如果需要调整颜色检测阈值

修改 `_detect_by_color` 方法中的 HSV 阈值：

```python
# 检测不同颜色的物体
# 红色
lower = np.array([0, 100, 100])
upper = np.array([10, 255, 255])

# 蓝色
lower = np.array([100, 100, 100])
upper = np.array([130, 255, 255])

# 绿色
lower = np.array([40, 100, 100])
upper = np.array([80, 255, 255])
```

### 3. 相机标定（重要！）

为了获得准确的抓取结果，您需要标定相机相对于机器人基座的位置：

```python
# 方法1: 使用标定板
# - 放置 ArUco 标记或棋盘格在已知位置
# - 使用 OpenCV 进行相机标定
# - 计算 camera_T_base 变换矩阵

# 方法2: 手动测量
# - 测量相机相对于机器人基座的位置和姿态
# - 手动构建变换矩阵

# 方法3: 使用机器人触碰标定
# - 让机器人末端执行器触碰已知点
# - 记录相机和机器人读数
# - 求解变换关系
```

---

## 📝 关键注意事项

### 1. **坐标系对齐**
- 确保理解相机、机器人基座、世界坐标系之间的关系
- RealSense D435 默认坐标系：X-右，Y-下，Z-前

### 2. **深度精度**
- D435 有效深度范围：约 0.3m - 3m
- 近距离时精度更高
- 建议工作距离：0.5m - 1.5m

### 3. **光照条件**
- 避免强光直射相机
- 保持工作区域光照均匀
- 物体表面避免镜面反射

### 4. **实时性能**
- D435 可以 30fps 运行
- 逆运动学求解通常 < 50ms
- 完整感知-规划-控制循环可达 10-20Hz

### 5. **安全性**
- 始终检查关节限位
- 使用较小的运动增益（k=0.5）
- 添加碰撞检测
- 测试时使用较慢的速度

---

## 🔧 故障排查

### 问题 1: 找不到相机
```powershell
# 检查设备管理器中是否有 Intel RealSense 设备
# 重新安装驱动或 SDK
```

### 问题 2: 深度值为 0
- 物体表面可能太光滑或反光
- 距离超出有效范围
- 检查红外发射器是否工作

### 问题 3: 逆运动学求解失败
- 目标位置超出工作空间
- 检查 WORLD_T_TOOL 和 N_T_TOOL 是否正确
- 增加迭代次数或调整增益

### 问题 4: 检测不到物体
- 调整 HSV 颜色阈值
- 检查光照条件
- 使用 `cv2.imshow()` 查看中间结果

---

## 📚 进一步学习

1. **高级检测算法**
   - YOLO 目标检测
   - SegmentAnything 分割
   - 6D 位姿估计

2. **机器人控制**
   - 轨迹平滑与时间参数化
   - 力控制与柔顺抓取
   - 多机器人协作

3. **深度学习方法**
   - 端到端视觉伺服
   - 强化学习抓取策略
   - 模仿学习

---

## 📧 联系与支持

如有问题，请参考：
- LeRobot 文档: https://github.com/huggingface/lerobot
- RealSense SDK: https://github.com/IntelRealSense/librealsense
- 运动学模块: `lerobot/common/kinematics/`

祝您使用愉快！🎉
```
