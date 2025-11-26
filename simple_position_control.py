#!/usr/bin/env python3
"""
SOARM101 简单位置控制脚本
功能：控制机械臂末端到达指定的三维坐标（基座标系）
作者：基于 LeRobot 框架
日期：2025-11-26
"""

import numpy as np
import time
import sys
from pathlib import Path

# 导入运动学模块
from lerobot.common.kinematics.soarm101_kinematic import Robot, RobotKinematics

# 导入机器人控制模块
from lerobot.common.robot_devices.robots.configs import ManipulatorRobotConfig
from lerobot.common.robot_devices.robots.manipulator import ManipulatorRobot
from lerobot.common.robot_devices.motors.configs import FeetechMotorsBusConfig

# 导入工具
from scipy.spatial.transform import Rotation as R


class SimplePositionController:
    """简单位置控制器"""
    
    def __init__(self, port="COM3", use_real_robot=True):
        """
        初始化控制器
        
        Args:
            port: 串口号（Windows: COM3, Linux: /dev/ttyUSB0）
            use_real_robot: 是否使用真实机器人（False则仅计算不执行）
        """
        self.use_real_robot = use_real_robot
        
        # 初始化运动学
        print("🔧 初始化运动学模块...")
        self.kinematics_robot = Robot(robot_type="so101")
        self.kinematics = RobotKinematics()
        print("✅ 运动学模块已就绪")
        
        # 如果使用真实机器人，初始化硬件
        if self.use_real_robot:
            print(f"\n🔌 连接真实机器人（串口：{port}）...")
            self._init_real_robot(port)
        else:
            print("\n⚠️  仅计算模式（不会控制真实机器人）")
            self.robot = None
    
    def _init_real_robot(self, port):
        """初始化真实机器人"""
        # 配置从动臂（执行机构）
        follower_config = {
            "main": FeetechMotorsBusConfig(
                port=port,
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
        
        # 创建机器人配置
        robot_config = ManipulatorRobotConfig(
            type="so101",
            follower_arms=follower_config,
            cameras={},  # 不使用相机
            calibration_dir=".cache/calibration",
            max_relative_target=0.1,  # 安全限制
        )
        
        # 实例化机器人
        self.robot = ManipulatorRobot(robot_config)
        
        # 连接机器人
        self.robot.connect()
        print("✅ 机器人已连接")
    
    def get_current_joints(self):
        """
        获取当前关节角度
        
        Returns:
            np.ndarray: 6个关节的当前角度（弧度）
        """
        if self.use_real_robot and self.robot is not None:
            # 从真实机器人读取
            obs = self.robot.capture_observation()
            current_joints = obs["observation.state"].numpy()
            print(f"📊 当前关节角度（弧度）: {current_joints}")
            print(f"📊 当前关节角度（度）: {np.rad2deg(current_joints)}")
            return current_joints
        else:
            # 返回默认初始位置
            print("⚠️  使用默认初始关节位置")
            return np.array([0.0, 0.0, 0.0, 0.0, 0.0, 0.0])
    
    def compute_target_pose(self, target_position, target_orientation="down"):
        """
        构造目标位姿矩阵（4x4齐次变换矩阵）
        
        Args:
            target_position: [x, y, z] 目标位置（米，基座标系）
            target_orientation: 末端姿态
                - "down": 垂直向下（默认，适合抓取）
                - "forward": 向前（X轴正向）
                - "custom": 自定义旋转矩阵（需额外参数）
        
        Returns:
            np.ndarray: 4x4 齐次变换矩阵
        """
        target_pose = np.eye(4)
        
        # 设置位置
        target_pose[:3, 3] = target_position
        
        # 设置姿态
        if target_orientation == "down":
            # 末端执行器垂直向下（适合从上方抓取）
            # 绕X轴旋转180度
            rot = R.from_euler('xyz', [180, 0, 0], degrees=True).as_matrix()
        elif target_orientation == "forward":
            # 末端执行器向前
            rot = R.from_euler('xyz', [0, 0, 0], degrees=True).as_matrix()
        else:
            # 默认姿态
            rot = np.eye(3)
        
        target_pose[:3, :3] = rot
        
        return target_pose
    
    def solve_inverse_kinematics(self, target_pose, current_joints, max_iter=100):
        """
        求解逆运动学
        
        Args:
            target_pose: 4x4 目标位姿矩阵
            current_joints: 当前关节角度
            max_iter: 最大迭代次数
        
        Returns:
            np.ndarray: 目标关节角度，如果求解失败返回 None
        """
        print("\n🔢 求解逆运动学...")
        print(f"   目标位置: {target_pose[:3, 3]}")
        
        try:
            target_joints = self.kinematics.inverse_kinematics(
                self.kinematics_robot,
                current_joints,
                target_pose,
                use_orientation=True,
                k=0.5,  # 运动增益
                n_iter=max_iter
            )
            
            # 检查关节限位
            self.kinematics_robot.check_joint_limits(target_joints)
            
            print(f"✅ 逆运动学求解成功!")
            print(f"   目标关节角度（弧度）: {target_joints}")
            print(f"   目标关节角度（度）: {np.rad2deg(target_joints)}")
            
            # 验证正运动学
            achieved_pose = self.kinematics.forward_kinematics(
                self.kinematics_robot, target_joints
            )
            position_error = np.linalg.norm(achieved_pose[:3, 3] - target_pose[:3, 3])
            print(f"   位置误差: {position_error*1000:.2f} mm")
            
            return target_joints
            
        except AssertionError as e:
            print(f"❌ 逆运动学求解失败: {e}")
            print("   可能原因：")
            print("   1. 目标位置超出工作空间")
            print("   2. 目标关节角度超出限位")
            print("   3. 姿态约束无法满足")
            return None
        except Exception as e:
            print(f"❌ 发生错误: {e}")
            import traceback
            traceback.print_exc()
            return None
    
    def move_to_position(self, target_position, target_orientation="down", 
                        duration=3.0, use_trajectory=True):
        """
        移动到目标位置
        
        Args:
            target_position: [x, y, z] 目标位置（米）
            target_orientation: 末端姿态
            duration: 运动时间（秒）
            use_trajectory: 是否使用轨迹插值（True更平滑）
        
        Returns:
            bool: 是否成功
        """
        print("\n" + "="*70)
        print(f" 🎯 移动到目标位置: {target_position}".center(70))
        print("="*70)
        
        # 1. 获取当前关节角度
        print("\n📍 步骤1: 获取当前状态")
        current_joints = self.get_current_joints()
        
        # 2. 计算当前末端位置
        current_pose = self.kinematics.forward_kinematics(
            self.kinematics_robot, current_joints
        )
        current_position = current_pose[:3, 3]
        print(f"   当前末端位置: {current_position}")
        distance = np.linalg.norm(target_position - current_position)
        print(f"   移动距离: {distance*1000:.1f} mm")
        
        # 3. 构造目标位姿
        print("\n📐 步骤2: 构造目标位姿")
        target_pose = self.compute_target_pose(target_position, target_orientation)
        
        # 4. 求解逆运动学
        print("\n🔢 步骤3: 计算目标关节角度")
        target_joints = self.solve_inverse_kinematics(target_pose, current_joints)
        
        if target_joints is None:
            print("\n❌ 无法到达目标位置")
            return False
        
        # 5. 执行运动
        if self.use_real_robot:
            print("\n🤖 步骤4: 执行运动")
            
            if use_trajectory:
                # 使用轨迹插值（更平滑）
                success = self._execute_trajectory(
                    current_joints, target_joints, duration
                )
            else:
                # 直接跳转（快速但可能不平滑）
                success = self._execute_direct(target_joints)
            
            if success:
                print("\n✅ 运动完成!")
            else:
                print("\n❌ 运动执行失败")
            
            return success
        else:
            print("\n✅ 计算完成（仅计算模式，未执行实际运动）")
            return True
    
    def _execute_trajectory(self, start_joints, end_joints, duration):
        """执行轨迹运动（带插值）"""
        import torch
        
        fps = 30  # 控制频率 30Hz
        num_steps = int(duration * fps)
        
        print(f"   生成轨迹: {num_steps} 步, {duration:.1f} 秒, {fps} Hz")
        
        try:
            for i in range(num_steps + 1):
                # 线性插值
                alpha = i / num_steps
                current_target = (1 - alpha) * start_joints + alpha * end_joints
                
                # 发送动作
                action = torch.from_numpy(current_target).float()
                self.robot.send_action(action)
                
                # 控制频率
                time.sleep(1.0 / fps)
                
                # 进度显示
                if i % 10 == 0:
                    progress = (i / num_steps) * 100
                    print(f"   进度: {progress:.0f}%", end='\r')
            
            print(f"   进度: 100%   ")
            return True
            
        except Exception as e:
            print(f"\n   ❌ 执行出错: {e}")
            return False
    
    def _execute_direct(self, target_joints):
        """直接跳转到目标（不插值）"""
        import torch
        
        print(f"   直接移动到目标关节角度")
        
        try:
            action = torch.from_numpy(target_joints).float()
            self.robot.send_action(action)
            print(f"   ✅ 命令已发送")
            return True
        except Exception as e:
            print(f"   ❌ 发送失败: {e}")
            return False
    
    def test_workspace(self, num_points=10):
        """
        测试工作空间（生成随机可达点）
        
        Args:
            num_points: 测试点数量
        """
        print("\n" + "="*70)
        print(" 🔬 工作空间测试".center(70))
        print("="*70)
        
        # SOARM101 的大致工作空间
        x_range = [0.1, 0.35]   # 前后方向
        y_range = [-0.15, 0.15] # 左右方向
        z_range = [0.05, 0.3]   # 上下方向
        
        print(f"\n工作空间范围（基座标系）：")
        print(f"  X: {x_range[0]} ~ {x_range[1]} m")
        print(f"  Y: {y_range[0]} ~ {y_range[1]} m")
        print(f"  Z: {z_range[0]} ~ {z_range[1]} m")
        
        current_joints = self.get_current_joints()
        
        reachable = 0
        unreachable = 0
        
        print(f"\n测试 {num_points} 个随机点...")
        for i in range(num_points):
            # 随机生成目标点
            x = np.random.uniform(x_range[0], x_range[1])
            y = np.random.uniform(y_range[0], y_range[1])
            z = np.random.uniform(z_range[0], z_range[1])
            target_pos = np.array([x, y, z])
            
            # 构造位姿
            target_pose = self.compute_target_pose(target_pos)
            
            # 尝试求解
            target_joints = self.solve_inverse_kinematics(
                target_pose, current_joints, max_iter=50
            )
            
            if target_joints is not None:
                reachable += 1
                status = "✅"
            else:
                unreachable += 1
                status = "❌"
            
            print(f"  点 {i+1}: [{x:.3f}, {y:.3f}, {z:.3f}] {status}")
        
        print(f"\n结果:")
        print(f"  可达: {reachable}/{num_points}")
        print(f"  不可达: {unreachable}/{num_points}")
        print(f"  成功率: {reachable/num_points*100:.1f}%")
    
    def disconnect(self):
        """断开机器人连接"""
        if self.use_real_robot and self.robot is not None:
            self.robot.disconnect()
            print("\n👋 机器人已断开")


# ============================================================================
# 主程序 - 使用示例
# ============================================================================

def main():
    """主函数 - 演示如何使用"""
    
    print("="*70)
    print(" SOARM101 简单位置控制".center(70))
    print("="*70)
    
    # ========== 配置参数 ==========
    
    # 串口配置（根据实际情况修改）
    PORT = "COM3"  # Windows
    # PORT = "/dev/ttyUSB0"  # Linux
    
    # 是否使用真实机器人（False则仅计算不执行）
    USE_REAL_ROBOT = False  # ⚠️ 首次运行建议设为 False 测试
    
    # 目标位置（基座标系，单位：米）
    # 格式: [X前后, Y左右, Z上下]
    target_position = np.array([0.25, 0.0, 0.15])
    
    # 末端姿态（"down" 或 "forward"）
    target_orientation = "down"
    
    # 运动时间（秒）
    duration = 3.0
    
    # ========== 执行控制 ==========
    
    try:
        # 1. 创建控制器
        controller = SimplePositionController(
            port=PORT,
            use_real_robot=USE_REAL_ROBOT
        )
        
        # 2. 移动到目标位置
        success = controller.move_to_position(
            target_position=target_position,
            target_orientation=target_orientation,
            duration=duration,
            use_trajectory=True  # 使用轨迹插值
        )
        
        if success:
            print("\n🎉 任务成功完成!")
        else:
            print("\n😞 任务失败")
        
        # 可选：测试多个位置
        # test_multiple_positions(controller)
        
        # 可选：测试工作空间
        # controller.test_workspace(num_points=20)
        
    except KeyboardInterrupt:
        print("\n\n⚠️  用户中断")
    except Exception as e:
        print(f"\n\n❌ 错误: {e}")
        import traceback
        traceback.print_exc()
    finally:
        # 断开连接
        if 'controller' in locals():
            controller.disconnect()


def test_multiple_positions(controller):
    """测试多个位置（示例）"""
    print("\n" + "="*70)
    print(" 📍 测试多个位置".center(70))
    print("="*70)
    
    # 定义多个目标点
    positions = [
        np.array([0.25, 0.0, 0.15]),   # 正前方
        np.array([0.20, 0.10, 0.15]),  # 右前方
        np.array([0.20, -0.10, 0.15]), # 左前方
        np.array([0.25, 0.0, 0.20]),   # 正前上方
    ]
    
    for i, pos in enumerate(positions, 1):
        print(f"\n--- 目标点 {i}/{len(positions)} ---")
        controller.move_to_position(
            target_position=pos,
            duration=2.0
        )
        time.sleep(1)  # 每个点之间暂停1秒


def interactive_mode():
    """交互模式 - 手动输入坐标"""
    print("="*70)
    print(" 🎮 交互控制模式".center(70))
    print("="*70)
    
    # 获取配置
    print("\n请输入配置:")
    port = input("串口号 (默认 COM3): ").strip() or "COM3"
    use_real = input("使用真实机器人? (y/n, 默认 n): ").strip().lower() == 'y'
    
    # 创建控制器
    controller = SimplePositionController(port=port, use_real_robot=use_real)
    
    try:
        while True:
            print("\n" + "-"*70)
            print("请输入目标位置（基座标系，单位：米）")
            print("输入 'q' 退出, 't' 测试工作空间, 'h' 回到初始位置")
            
            # 读取 X 坐标
            x_input = input("X (前后, 0.1-0.35): ").strip()
            if x_input.lower() == 'q':
                break
            elif x_input.lower() == 't':
                controller.test_workspace(num_points=10)
                continue
            elif x_input.lower() == 'h':
                # 回到初始位置
                controller.move_to_position(
                    target_position=np.array([0.25, 0.0, 0.15]),
                    duration=3.0
                )
                continue
            
            try:
                x = float(x_input)
                y = float(input("Y (左右, -0.15-0.15): "))
                z = float(input("Z (上下, 0.05-0.3): "))
                
                duration = input("运动时间 (秒, 默认 3.0): ").strip()
                duration = float(duration) if duration else 3.0
                
                # 执行移动
                controller.move_to_position(
                    target_position=np.array([x, y, z]),
                    duration=duration
                )
                
            except ValueError as e:
                print(f"❌ 输入错误: {e}")
            except Exception as e:
                print(f"❌ 执行错误: {e}")
    
    finally:
        controller.disconnect()


# ============================================================================
# 程序入口
# ============================================================================

if __name__ == "__main__":
    import argparse
    
    parser = argparse.ArgumentParser(
        description="SOARM101 简单位置控制脚本"
    )
    parser.add_argument(
        "--mode", 
        type=str, 
        choices=['auto', 'interactive', 'test'],
        default='auto',
        help="运行模式: auto(自动), interactive(交互), test(测试)"
    )
    parser.add_argument(
        "--port", 
        type=str, 
        default="COM3",
        help="串口号 (默认: COM3)"
    )
    parser.add_argument(
        "--real", 
        action='store_true',
        help="使用真实机器人（默认仅计算）"
    )
    parser.add_argument(
        "--x", 
        type=float, 
        default=0.25,
        help="目标X坐标 (米, 默认: 0.25)"
    )
    parser.add_argument(
        "--y", 
        type=float, 
        default=0.0,
        help="目标Y坐标 (米, 默认: 0.0)"
    )
    parser.add_argument(
        "--z", 
        type=float, 
        default=0.15,
        help="目标Z坐标 (米, 默认: 0.15)"
    )
    parser.add_argument(
        "--duration", 
        type=float, 
        default=3.0,
        help="运动时间 (秒, 默认: 3.0)"
    )
    
    args = parser.parse_args()
    
    if args.mode == 'interactive':
        # 交互模式
        interactive_mode()
    elif args.mode == 'test':
        # 测试模式
        controller = SimplePositionController(
            port=args.port, 
            use_real_robot=args.real
        )
        try:
            controller.test_workspace(num_points=20)
        finally:
            controller.disconnect()
    else:
        # 自动模式（使用命令行参数）
        main()
