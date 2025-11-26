# 导入运动学模块中的所有内容
from soarm101_kinematic import *

# 初始化部分
# 创建机器人对象，指定类型为"so101"
robot = Robot(robot_type="so101")
# 创建机器人运动学计算对象
kin = RobotKinematics()

# 获取初始关节位置
# 定义初始关节角度（机械角度），使用弧度制
q_init = np.array([-np.pi / 2, -np.pi / 2, np.pi / 2, np.pi / 2, -np.pi / 2, np.pi / 2])
# 打印初始机械角度（转换为度）
print("q_init_mechanical: ", np.rad2deg(q_init))

# 坐标转换
# 将机械角度转换为DH参数角度
q_init_dh = robot.from_mech_to_dh(q_init)
# 打印转换后的DH角度（度）
print("q_init_dh: ", np.rad2deg(q_init_dh))
# 打印转换后的DH角度（弧度）
print("q_init_dh: ", q_init_dh)

# 正向运动学计算
# 计算机器人末端在初始关节角度下的位姿
T_start = kin.forward_kinematics(robot, q_init_dh)
# 打印起始位姿矩阵
print("T_start = \n", T_start)

# 定义目标位姿
# 复制起始位姿
T_goal = T_start.copy()
# 在Z轴方向上下移0.1米
T_goal[:3, 3] += np.array([0.0, 0.0, -0.1])
# 打印目标位姿矩阵
print("T_goal = \n", T_goal)

# 逆向运动学求解
# 使用内部插值法求解从初始位姿到目标位姿的关节角度
# use_orientation=True: 考虑末端姿态
# k=0.8: 步长参数
# n_iter=50: 迭代次数
q_final_dh = kin.inverse_kinematics(robot, q_init_dh, T_goal, use_orientation=True, k=0.8, n_iter=50)

# 验证逆向运动学结果
# 用求得的关节角度计算正向运动学
T_final = kin.forward_kinematics(robot, q_final_dh)

# 输出结果
# 打印最终的关节角度（DH参数）
print("Final joint angles = ", q_final_dh)
# 打印通过正向运动学验证的最终位姿
print("Final pose direct kinematics = \n", T_final)

# 计算误差
# 计算线性位置误差
print("err_lin = ", RobotUtils.calc_lin_err(T_goal, T_final))
# 计算角度方向误差
print("err_ang = ", RobotUtils.calc_ang_err(T_goal, T_final))

# 坐标转换回机械角度
# 将DH参数角度转换回机械角度
q_final_mech = robot.from_dh_to_mech(q_final_dh)
# 打印最终的机械角度（度）
print("q_final_mech: ", np.rad2deg(q_final_mech))

# 添加夹爪控制
# 设置夹爪角度为0度（转换为弧度）
gripper_pose = np.deg2rad(0.0)
# 将夹爪角度添加到关节角度数组中
q_final_mech = np.append(q_final_mech, gripper_pose)

# 安全检查
# 检查最终关节角度是否在机器人的关节限位范围内
# 如果超出限制会抛出错误
#robot.check_joint_limits(q_final_mech)