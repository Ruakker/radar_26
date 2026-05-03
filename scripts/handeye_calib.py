import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
import numpy as np
from scipy.optimize import minimize
from aerial_interfaces.msg import Target, GimbalFb
from scipy.spatial.transform import Rotation as R
import threading

class GimbalCameraCalibrator(Node):
    def __init__(self):
        super().__init__('gimbal_camera_calibrator')
        
        # 1. 订阅目标在相机系下的三维坐标 (通常是默认 QoS)
        self.target_sub = self.create_subscription(
            Target, '/armor_solver/target', self.target_callback, 10)
        
        # 2. 订阅云台反馈 (明确使用 SensorDataQoS)
        self.gimbal_sub = self.create_subscription(
            GimbalFb, 
            '/gimbal_fb', 
            self.gimbal_callback, 
            qos_profile_sensor_data) # 匹配电控/驱动的发布策略
        
        self.cur_target = None
        self.cur_gimbal = None 
        self.samples = []

        print("--- RoboMaster 标定工具 (SensorDataQoS 已启用) ---")
        print("操作指引：")
        print("1. 旋转云台，使目标处于画面不同位置，并在停稳后采样。")
        print("2. 必须包含较大的 Pitch 变化，否则 Z 轴偏置解算不准。")
        print("3. 回车 [Enter] 采样，输入 'solve' 运行优化。")
        
        threading.Thread(target=self.key_listener, daemon=True).start()

    def target_callback(self, msg):
        if msg.tracking:
            # 自动处理 OpenCV 到 ROS 坐标系的转换
            # 假设 position 的单位为米。如果是毫米，请 / 1000.0
            self.cur_target = np.array([msg.position.z, -msg.position.x, -msg.position.y])
        else:
            self.cur_target = None

    def gimbal_callback(self, msg):
        # 记录反馈弧度
        self.cur_gimbal = (msg.yaw, msg.pitch)

    def key_listener(self):
        while True:
            u = input().strip().lower()
            if u == '':
                if self.cur_target is not None and self.cur_gimbal is not None:
                    self.samples.append((self.cur_gimbal, self.cur_target))
                    print(f"[已记录 {len(self.samples)}] "
                          f"Yaw: {self.cur_gimbal[0]:.3f}, Pitch: {self.cur_gimbal[1]:.3f} | "
                          f"Cam_Pos: {self.cur_target}")
                else:
                    print("⚠️ 采样失败：请检查 /armor_solver/target 追踪状态及 /gimbal_fb 话题")
            elif u == 'solve':
                self.solve()

    def solve(self):
        if len(self.samples) < 12:
            print("❌ 数据量不足（当前 {} 组），建议至少采集 12 组。".format(len(self.samples)))
            return

        print("\n🚀 正在执行非线性最小二乘优化 (Nelder-Mead)...")

        # 参数：[dx, dy, dz, roll_err, pitch_err, yaw_err]
        initial_guess = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
        
        def objective(params):
            dx, dy, dz, ex, ey, ez = params
            t_c2g = np.array([dx, dy, dz])
            r_c2g = R.from_euler('xyz', [ex, ey, ez])
            
            p_worlds = []
            for (gy, gp), pc in self.samples:
                # 1. 相机坐标 -> 云台中心坐标 (带偏置)
                p_in_gimbal = r_c2g.apply(pc) + t_c2g
                
                # 2. 云台旋转到大地坐标系 (假设 Yaw 轴外包 Pitch 轴)
                # 如果顺序相反，改为 'yz'
                rot_gimbal = R.from_euler('zy', [gy, gp])
                p_world = rot_gimbal.apply(p_in_gimbal)
                p_worlds.append(p_world)
            
            # 最小化在大地系下位置的方差
            p_worlds = np.array(p_worlds)
            return np.sum(np.var(p_worlds, axis=0))

        res = minimize(objective, initial_guess, method='Nelder-Mead', tol=1e-7)
        
        if res.success:
            final = res.x
            print("\n" + "★" * 40)
            print("标定结果 (相机光心相对于云台转动中心):")
            print(f"X (前向偏置): {final[0]*1000:7.2f} mm")
            print(f"Y (左向偏置): {final[1]*1000:7.2f} mm")
            print(f"Z (向上偏置): {final[2]*1000:7.2f} mm")
            print("-" * 40)
            print("安装角度修正 (Rad):")
            print(f"Roll: {final[3]:.4f}, Pitch: {final[4]:.4f}, Yaw: {final[5]:.4f}")
            print(f"拟合精度 (Std Dev): {np.sqrt(res.fun)*1000:.2f} mm")
            print("★" * 40 + "\n")
        else:
            print("❌ 优化失败，请尝试在更远的距离、更大的角度范围内重新采样。")

def main():
    rclpy.init()
    node = GimbalCameraCalibrator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()