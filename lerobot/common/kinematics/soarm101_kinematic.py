import copy
import numpy as np
from scipy.spatial.transform import Rotation as R
from scipy.spatial.transform import Slerp

class Robot:
    # Follow this convention: theta , d, a, alpha
    # 定义不同机器人的DH参数表，遵循theta, d, a, alpha的约定
    ROBOT_DH_TABLES = {
    "so100": [
        [0, 0.0542, 0.0304, np.pi / 2],  # 关节1的DH参数
        [0, 0.0, 0.116, 0.0],            # 关节2的DH参数
        [0, 0.0, 0.1347, 0.0],           # 关节3的DH参数
        [0, 0.0, 0.0, -np.pi / 2],       # 关节4的DH参数
        [0, 0.0609, 0.0, 0.0],           # 关节5的DH参数，注释说明可以调整长度包含夹爪
    ],
    "so101": [
        [0, 0.0624, 0.0388353, -np.pi / 2],  # 关节1: shoulder_pan
        [0, 0.0, 0.11257, 0.0],              # 关节2: shoulder_lift  
        [0, 0.0, 0.1349, 0.0],               # 关节3: elbow_flex
        [0, 0.0611, 0.0, -np.pi / 2],        # 关节4: wrist_flex
        [0, 0.0181, 0.0, np.pi / 2],         # 关节5: wrist_roll
        [0, 0.0981274, 0.0, 0.0],            # 关节6: 末端到夹爪坐标系
    ]
}

    # 机械关节下限
    MECH_JOINT_LIMITS_LOW = {
    "so100": np.array([-2.2000, -3.1416, 0.0000, -2.0000, -3.1416, -0.2000]),
    "so101": np.array([-1.91986, -1.74533, -1.69000, -1.65806, -2.74385, -0.17453])
    }

    # 机械关节上限  
    MECH_JOINT_LIMITS_UP = {
    "so100": np.array([2.2000, 0.2000, 3.1416, 1.8000, 3.1416, 2.0000]),
    "so101": np.array([1.91986, 1.74533, 1.69000, 1.65806, 2.84121, 1.74533])
}

    WORLD_T_TOOL = {
    "so100": np.array(
        [[0.0, 1.0, 0.0, 0.0], [-1.0, 0.0, 0.0, -0.0453], [0.0, 0.0, 1.0, 0.0647], [0.0, 0.0, 0.0, 1.0]]
    ),
    "so101": np.array(
        [[0.707107, 0.0, 0.707107, -0.0079], 
         [0.0, 1.0, 0.0, -0.000218121], 
         [-0.707107, 0.0, 0.707107, -0.0981274], 
         [0.0, 0.0, 0.0, 1.0]]
    )
}

# 设置第n个坐标系到工具坐标系的变换矩阵
    N_T_TOOL = {
    "so100": np.array(
        [[0.0, 0.0, -1.0, 0.0], [1.0, 0.0, 0.0, 0.0], [0.0, -1.0, 0.0, 0.0], [0.0, 0.0, 0.0, 1.0]]
    ),
    "so101": np.array(
        [[0.707107, 0.0, 0.707107, -0.0079], 
         [0.0, 1.0, 0.0, -0.000218121], 
         [-0.707107, 0.0, 0.707107, -0.0981274], 
         [0.0, 0.0, 0.0, 1.0]]
    )
}

    def __init__(self, robot_type="so100"):
        # 检查机器人类型是否支持
        if robot_type not in Robot.ROBOT_DH_TABLES:
            raise ValueError(
                f"Unknown robot type: {robot_type}. Available: {list(Robot.ROBOT_DH_TABLES.keys())}"
            )

        # 设置机器人模型参数
        self.robot_type = robot_type
        self.dh_table = Robot.ROBOT_DH_TABLES[robot_type]  # DH参数表
        self.mech_joint_limits_low = Robot.MECH_JOINT_LIMITS_LOW[robot_type]  # 关节下限
        self.mech_joint_limits_up = Robot.MECH_JOINT_LIMITS_UP[robot_type]    # 关节上限
        self.worldTbase = Robot.WORLD_T_TOOL[robot_type]   # 世界到基座变换
        self.nTtool = Robot.N_T_TOOL[robot_type]           # 末端到工具变换

    def from_dh_to_mech(self, q_dh):
        """将关节位置从DH坐标系转换到机械坐标系"""
        if self.robot_type == "so100":
            beta = np.deg2rad(14.45)  # 参考dh2.png中的beta角
            q_mech = np.zeros_like(q_dh)
            q_mech[0] = q_dh[0]                    # 关节1直接转换
            q_mech[1] = -q_dh[1] - beta           # 关节2转换
            q_mech[2] = -q_dh[2] + beta           # 关节3转换  
            q_mech[3] = -q_dh[3] - np.pi / 2      # 关节4转换
            q_mech[4] = -q_dh[4] - np.pi / 2      # 关节5转换
            return q_mech
        elif self.robot_type == "so101":
            # 对于so101，假设DH坐标系和机械坐标系相同
            return q_dh

    def from_mech_to_dh(self, q_mech):
        """将关节位置从机械坐标系转换到DH坐标系"""
        if self.robot_type == "so100":
            beta = np.deg2rad(14.45)  # 参考dh2.png中的beta角
            q_dh = np.zeros_like(q_mech)
            q_dh[0] = q_mech[0]                    # 关节1直接转换
            q_dh[1] = -q_mech[1] - beta           # 关节2转换
            q_dh[2] = -q_mech[2] + beta           # 关节3转换
            q_dh[3] = -q_mech[3] - np.pi / 2      # 关节4转换
            q_dh[4] = -q_mech[4] - np.pi / 2      # 关节5转换
            return q_dh[:-1]  # 跳过最后一个自由度（夹爪）
        elif self.robot_type == "so101":
            # 对于so101，假设DH坐标系和机械坐标系相同
            return q_mech

    def check_joint_limits(self, q_vec):
        """检查机械关节限位是否超出，超出则报错"""
        for i, q in enumerate(q_vec):
            assert self.mech_joint_limits_low[i] <= q <= self.mech_joint_limits_up[i], (
                f"[ERROR] Joint limits out of bound. J{i + 1} = {q}, but limits are ({self.mech_joint_limits_low[i]}, {self.mech_joint_limits_up[i]})"
            )


class RobotUtils:
    # 工具类，包含各种静态计算方法
    
    @staticmethod
    def calc_distance(p1, p2):
        """计算两个3D向量之间的距离"""
        return np.linalg.norm(p2 - p1)

    @staticmethod
    def inv_homog_mat(T):
        """求齐次变换矩阵的逆"""
        R = T[:3, :3]  # 旋转部分
        t = T[:3, 3]   # 平移部分
        T_inv = np.eye(4)
        T_inv[:3, :3] = R.T  # 旋转逆等于转置
        T_inv[:3, 3] = -R.T @ t  # 平移部分取反
        return T_inv

    @staticmethod
    def calc_lin_err(T_current, T_desired):
        """计算两个齐次变换之间的线性误差（位置误差）"""
        return T_desired[:3, 3] - T_current[:3, 3]

    @staticmethod
    def calc_ang_err(T_current, T_desired):
        """计算两个齐次变换之间的角度误差"""
        R_current = T_current[:3, :3]  # 当前旋转矩阵
        R_desired = T_desired[:3, :3]  # 期望旋转矩阵
        return 0.5 * (
            np.cross(R_current[:, 0], R_desired[:, 0]) +  # x轴叉积
            np.cross(R_current[:, 1], R_desired[:, 1]) +  # y轴叉积  
            np.cross(R_current[:, 2], R_desired[:, 2])    # z轴叉积
        )

    @staticmethod
    def calc_dh_matrix(dh, theta):
        """计算DH矩阵"""
        _, d, a, alpha = dh  # 解构DH参数
        ct, st = np.cos(theta), np.sin(theta)    # 关节角三角函数
        ca, sa = np.cos(alpha), np.sin(alpha)    # 扭角三角函数

        # 标准DH变换矩阵
        return np.array(
            [[ct, -st * ca, st * sa, a * ct],
             [st, ct * ca, -ct * sa, a * st],
             [0, sa, ca, d],
             [0, 0, 0, 1]]
        )

    @staticmethod
    def calc_an_jac_n(robot, q):
        """计算相对于第n坐标系的解析雅可比矩阵"""
        DOF = len(q)  # 自由度
        J = np.zeros((6, DOF))  # 6xDOF雅可比矩阵
        U = np.eye(4)          # 累积变换矩阵

        # 从末端向基座反向计算
        for j in reversed(range(DOF)):
            T_j = RobotUtils.calc_dh_matrix(robot.dh_table[j], q[j])  # 当前关节变换
            U = T_j @ U  # 累积变换
            px, py = U[0, 3], U[1, 3]  # 当前位置
            
            # 计算线速度部分
            d = np.array(
                [-U[0, 0] * py + U[1, 0] * px, 
                 -U[0, 1] * py + U[1, 1] * px, 
                 -U[0, 2] * py + U[1, 2] * px]
            )
            delta = U[2, :3]  # z轴方向（角速度部分）
            J[:3, j] = d      # 线速度雅可比
            J[3:, j] = delta  # 角速度雅可比
        return J

    @staticmethod
    def calc_an_jac_0(robot, q, T_current):
        """计算相对于基坐标系的解析雅可比矩阵"""
        J_end = RobotUtils.calc_an_jac_n(robot, q)  # 末端雅可比
        R_mat = T_current[:3, :3]  # 当前旋转矩阵
        
        # 构建坐标变换矩阵
        J_transform = np.zeros((6, 6))
        J_transform[:3, :3] = R_mat  # 线速度变换
        J_transform[3:, 3:] = R_mat  # 角速度变换
        
        J_world = J_transform @ J_end  # 转换到基坐标系
        return J_world

    @staticmethod
    def dls_pseudoinv(J_an, lambda_val=0.001):
        """计算阻尼最小二乘右伪逆，用于数值稳定性"""
        JT = J_an.T  # 雅可比转置
        JJT = J_an @ JT  # J*J^T
        # 阻尼最小二乘伪逆：J^T * (J*J^T + lambda*I)^-1
        J_pinv = JT @ np.linalg.inv(JJT + lambda_val * np.eye(JJT.shape[0]))
        return J_pinv


class RobotKinematics:
    def __init__(self):
        pass

    def forward_kinematics(self, robot, q):
        """计算正运动学（世界坐标系到工具坐标系）"""
        baseTn = self._forward_kinematics_baseTn(robot, q)  # 基座到末端
        # 世界->基座->末端->工具
        return robot.worldTbase @ baseTn @ robot.nTtool

    def _forward_kinematics_baseTn(self, robot, q):
        """计算正运动学（基座到第n坐标系）"""
        T = np.eye(4)  # 单位矩阵开始
        DOF = len(q)   # 自由度

        # 依次计算每个关节的变换
        for i in range(DOF):
            dh = robot.dh_table[i]  # 当前关节DH参数
            T_link = RobotUtils.calc_dh_matrix(dh, q[i])  # 当前关节变换
            T = T @ T_link  # 累积变换

        return T

    def _inverse_kinematics_step_baseTn(
        self, robot, q_start, T_desired, use_orientation=True, k=0.8, n_iter=50
    ):
        """计算逆运动学单步（期望位姿基于基座到第n坐标系）"""
        q = copy.deepcopy(q_start)  # 深拷贝起始关节位置

        for _ in range(n_iter):
            # 计算当前位姿
            T_current = self._forward_kinematics_baseTn(robot, q)

            # 计算线性误差
            err_lin = RobotUtils.calc_lin_err(T_current, T_desired)

            # 决定是否使用完整雅可比
            if use_orientation:
                err_ang = RobotUtils.calc_ang_err(T_current, T_desired)  # 计算角度误差
                error = np.concatenate((err_lin, err_ang))  # 总误差
                J_an = RobotUtils.calc_an_jac_0(robot, q, T_current)  # 完整雅可比
            else:
                error = err_lin  # 仅位置误差
                J_an = RobotUtils.calc_an_jac_0(robot, q, T_current)[:3, :]  # 仅位置雅可比

            # 如果误差很小则停止
            if np.linalg.norm(error) < 1e-5:
                break

            # 阻尼最小二乘伪逆
            J_pinv = RobotUtils.dls_pseudoinv(J_an)

            # 更新关节位置：q = q + k * J⁺ * e
            q += k * (J_pinv @ error)

            # 检查关节限位
            try:
                robot.check_joint_limits(q)
            except AssertionError:
                # 如果超出限位，调整步长并重新计算
                k *= 0.5
                q = copy.deepcopy(q_start)  # 重置并重新开始
                continue

        return q

    def inverse_kinematics(self, robot, q_start, desired_worldTtool, use_orientation=True, k=0.8, n_iter=50):
        """计算逆运动学（期望位姿基于世界到工具坐标系）"""
        # 计算期望的基座到末端变换
        desired_baseTn = (
            RobotUtils.inv_homog_mat(robot.worldTbase)  # 世界到基座逆变换
            @ desired_worldTtool                        # 期望的世界到工具
            @ RobotUtils.inv_homog_mat(robot.nTtool)    # 工具到末端逆变换
        )

        q = copy.deepcopy(q_start)  # 深拷贝起始位置

        # 初始化插值器
        n_steps = self._interp_init(self._forward_kinematics_baseTn(robot, q), desired_baseTn)

        # 逐步插值求解
        for i in range(0, n_steps + 1):
            T_desired_interp = self._interp_execute(i)  # 当前插值点
            # 单步逆运动学
            q = self._inverse_kinematics_step_baseTn(robot, q, T_desired_interp, use_orientation, k, n_iter)

        # 检查最终误差
        current_worldTtool = self.forward_kinematics(robot, q)
        err_lin = RobotUtils.calc_lin_err(current_worldTtool, desired_worldTtool)
        lin_error_norm = np.linalg.norm(err_lin)
        # 确保位置误差小于阈值
        assert lin_error_norm < 1e-2, (
            f"[ERROR] Large position error ({lin_error_norm:.4f}). Check target reachability (position/orientation)"
        )

        return q

    def _interp_init(self, T_start, T_final, delta=0.01):
        """初始化插值器参数"""
        # 避免除零错误
        assert delta > 0, f"[ERROR] Delta = ({delta:.4f}). Delta must be strictly greater than zero"

        # 初始化起点和终点
        self.t_start = T_start[:3, 3]  # 起点位置
        self.t_final = T_final[:3, 3]  # 终点位置
        R_start = T_start[:3, :3]      # 起点旋转
        R_final = T_final[:3, :3]      # 终点旋转

        # 创建球面线性插值对象
        times = [0, 1]
        rotations = R.from_matrix([R_start, R_final])
        self.slerp = Slerp(times, rotations)

        # 根据距离计算步数
        dist = RobotUtils.calc_distance(self.t_final, self.t_start)
        self.n_steps = int(np.ceil(dist / delta))

        return self.n_steps

    def _interp_execute(self, i):
        """计算当前步的笛卡尔空间位姿设定点"""
        # 如果步数为0，说明起点等于终点
        if self.n_steps == 0:
            s = 1.0
        else:
            s = i / self.n_steps  # 计算当前进度

        # 线性插值位置
        t_interp = (1 - s) * self.t_start + s * self.t_final
        # 球面线性插值旋转
        R_interp = self.slerp(s).as_matrix()

        # 构建插值后的变换矩阵
        T_interp = np.eye(4)
        T_interp[:3, :3] = R_interp
        T_interp[:3, 3] = t_interp

        return T_interp


# 使用示例
if __name__ == "__main__":
    # 创建soarm101机器人实例
    soarm101 = Robot(robot_type="so101")
    kinematics = RobotKinematics()
    
    # 初始关节角度
    q_start = np.array([0.0, 0.0, 0.0, 0.0, 0.0, 0.0])
    
    # 期望的末端位姿（示例）
    desired_pose = np.eye(4)
    desired_pose[:3, 3] = [0.3, 0.1, 0.2]  # 目标位置
    
    try:
        # 计算逆运动学
        q_solution = kinematics.inverse_kinematics(soarm101, q_start, desired_pose)
        print("逆运动学解:", q_solution)
        
        # 验证正运动学
        calculated_pose = kinematics.forward_kinematics(soarm101, q_solution)
        print("计算得到的位姿:", calculated_pose)
        print("期望的位姿:", desired_pose)
        
    except Exception as e:
        print(f"逆运动学求解失败: {e}")