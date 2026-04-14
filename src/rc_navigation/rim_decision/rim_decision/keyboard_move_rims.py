
import rclpy
from rclpy.node import Node
from tf2_ros import StaticTransformBroadcaster,Buffer,TransformListener,TransformException  # 改为静态广播器 [6](@ref)
from geometry_msgs.msg import TransformStamped
from tf_transformations import quaternion_from_euler
import sys
import select
import tty
import termios

class KeyboardMoveRim(Node):
    def __init__(self):
        super().__init__('keyboard_move_rim')
        
        # 初始化静态TF广播器 [1,6](@ref)
        self.tf_broadcaster = StaticTransformBroadcaster(self)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        
        
        # 参数声明（同原设计）
        self.declare_parameters(namespace='', parameters=[
            ('rim1_initpose_x', 4.0), ('rim1_initpose_y', 0.0),
            ('rim2_initpose_x', 9.0), ('rim2_initpose_y', 9.0),
            ('step_size', 0.1)
        ])
        
        
        
        # 控制状态（同原设计）
        self.current_rim = "rim1"
        self.step = self.get_parameter('step_size').value
        self.base_frame = "map"

        # 初始化RIM位姿
        self.rim_poses = {
            "rim1": self._load_initial_pose("rim1"),
            "rim2": self._load_initial_pose("rim2")
        }
        # 发布初始静态TF [6](@ref)
        self.publish_static_tf()
        
        
        
        # 非阻塞键盘设置
        self.settings = termios.tcgetattr(sys.stdin)
        tty.setcbreak(sys.stdin.fileno())
        self.timer = self.create_timer(0.05, self.timer_callback)
        self.get_logger().info("静态TF键盘控制节点已启动！")
        self.print_help()

    def _load_initial_pose(self, rim_name):
        """初始化位姿：优先TF树，失败用参数默认值"""
        try:
            transform = self.tf_buffer.lookup_transform(
                self.base_frame, rim_name, rclpy.time.Time()
            )
            return [transform.transform.translation.x, transform.transform.translation.y]
        except TransformException:
            x = self.get_parameter(f'{rim_name}_initpose_x').value
            y = self.get_parameter(f'{rim_name}_initpose_y').value
            self.get_logger().warn(f"无法获取 {rim_name} 的TF，使用默认位置: ({x}, {y})")
            return [x, y]

    def publish_static_tf(self):
        """发布所有RIM的静态TF [6](@ref)"""
        transforms = []
        for rim_name, pose in self.rim_poses.items():
            t = TransformStamped()
            t.header.stamp = self.get_clock().now().to_msg()
            t.header.frame_id = self.base_frame
            t.child_frame_id = rim_name
            t.transform.translation.x = pose[0]
            t.transform.translation.y = pose[1]
            t.transform.translation.z = 0.0
            q = quaternion_from_euler(0, 0, 0)
            t.transform.rotation.x = q[0]
            t.transform.rotation.y = q[1]
            t.transform.rotation.z = q[2]
            t.transform.rotation.w = q[3]
            transforms.append(t)
        
        # 批量发布静态TF [4](@ref)
        self.tf_broadcaster.sendTransform(transforms)

    def timer_callback(self):
        """处理键盘输入（不再持续发布TF）"""
        if select.select([sys.stdin], [], [], 0)[0]:
            key = sys.stdin.read(1)
            self.handle_key(key)

    def handle_key(self, key):
        """键盘事件处理（核心修改：移动后触发静态TF更新）"""
        if key.upper() in ['W', 'S', 'A', 'D']:
            dx, dy = 0.0, 0.0
            if key.upper() == 'W': dx = self.step    # X+
            elif key.upper() == 'S': dx = -self.step # X-
            elif key.upper() == 'A': dy = self.step  # Y+
            elif key.upper() == 'D': dy = -self.step # Y-
            
            # 更新位姿并重新发布静态TF [6](@ref)
            self.rim_poses[self.current_rim][0] += dx
            self.rim_poses[self.current_rim][1] += dy
            self.publish_static_tf()  # 关键！位置更新后立即发布
            self.get_logger().info(f"{self.current_rim} 移动至: {self.rim_poses[self.current_rim]}")

        # 其他按键处理（同原设计）
        elif key in ['1', '2']:
            self.current_rim = f"rim{key}"
            self.get_logger().info(f"切换至 {self.current_rim}")
        elif key == '+':
            self.step *= 1.2
            self.get_logger().info(f"步长增加至: {self.step:.2f}m")
        elif key == '-':
            self.step /= 1.2
            self.get_logger().info(f"步长减少至: {self.step:.2f}m")
        elif key.upper() == 'Q':
            self.get_logger().info("退出程序...")
            termios.tcsetattr(sys.stdin, termios.TCSADRAIN, self.settings)
            rclpy.shutdown()

    def print_help(self):
        """打印控制帮助（用户提供的函数）"""
        help_msg = f"""
=== 键盘控制说明 ===
移动控制: 
  W - X轴正向移动
  S - X轴负向移动
  A - Y轴正向移动  
  D - Y轴负向移动
RIM切换: 数字键 1-2 
步长调整:
  + - 增加步长
  - - 减少步长
其他:
  Q - 退出程序
当前控制: {self.current_rim} | 步长: {self.step:.2f}m | 基础坐标系: {self.base_frame}
"""
        self.get_logger().info(help_msg)


def main(args=None):
    rclpy.init(args=args)
    node = KeyboardMoveRim()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, node.settings)
        rclpy.shutdown()

if __name__ == '__main__':
    main()





# #!/usr/bin/env python3
# import rclpy
# from rclpy.node import Node
# from tf2_ros import StaticTransformBroadcaster
# from geometry_msgs.msg import TransformStamped
# import termios, sys, tty

# class KeyboardRimsControl(Node):
#     def __init__(self):
#         super().__init__('keyboard_rims_controller')
        
#         # 参数声明
#         self.declare_parameter('step_size', 0.1)  # 默认步长0.1米
#         self.declare_parameter('rim_list', ['rim1', 'rim2'])  # 可控制RIM列表
        
#         # 获取参数
#         self.step = self.get_parameter('step_size').value
#         self.rim_list = self.get_parameter('rim_list').value
        
#         # 初始化系统
#         self.tf_broadcaster = StaticTransformBroadcaster(self)
#         self.current_rim = self.rim_list[0]  # 默认控制第一个RIM
#         self.poses = {rim: {'x':0.0, 'y':0.0, 'z':0.0, 'qx':0.0, 'qy':0.0, 'qz':0.0, 'qw':1.0} 
#                      for rim in self.rim_list}
        
#         # 键盘设置
#         self.setup_keyboard()
#         self.print_help()
#         self.run_keyboard_control()

#     def setup_keyboard(self):
#         """ 配置非阻塞键盘输入 """
#         self.old_attr = termios.tcgetattr(sys.stdin)
#         tty.setcbreak(sys.stdin.fileno())

#     def reset_keyboard(self):
#         """ 恢复终端设置 """
#         termios.tcsetattr(sys.stdin, termios.TCSADRAIN, self.old_attr)

#     def print_help(self):
#         """ 打印控制帮助 """
#         help_msg = """
# === 键盘控制说明 ===
# 移动控制: 
#   W - X轴正向移动
#   S - X轴负向移动
#   A - Y轴正向移动  
#   D - Y轴负向移动
# RIM切换: 数字键 1-{} 
# 步长调整:
#   + - 增加步长
#   - - 减少步长
# 其他:
#   Q - 退出程序
# 当前控制: {} | 步长: {:.2f}m
# """.format(len(self.rim_list), self.current_rim, self.step)
#         self.get_logger().info(help_msg)

#     def publish_tf(self, rim_name):
#         """ 发布指定RIM的静态TF """
#         t = TransformStamped()
#         t.header.stamp = self.get_clock().now().to_msg()
#         t.header.frame_id = 'map'
#         t.child_frame_id = rim_name
        
#         pose = self.poses[rim_name]
#         t.transform.translation.x = pose['x']
#         t.transform.translation.y = pose['y'] 
#         t.transform.translation.z = pose['z']
        
#         t.transform.rotation.x = pose['qx']
#         t.transform.rotation.y = pose['qy']
#         t.transform.rotation.z = pose['qz']
#         t.transform.rotation.w = pose['qw']
        
#         self.tf_broadcaster.sendTransform(t)
#         self.get_logger().info(
#             f"{rim_name} 新位置: X={pose['x']:.2f} Y={pose['y']:.2f}",
#             throttle_duration_sec=1.0  # 限流防止日志刷屏
#         )

#     def run_keyboard_control(self):
#         """ 主控制循环 """
#         try:
#             while rclpy.ok():
#                 key = sys.stdin.read(1).lower()
                
#                 # 移动控制
#                 if key == 'w':
#                     self.poses[self.current_rim]['x'] += self.step
#                 elif key == 's':
#                     self.poses[self.current_rim]['x'] -= self.step
#                 elif key == 'a':
#                     self.poses[self.current_rim]['y'] += self.step
#                 elif key == 'd':
#                     self.poses[self.current_rim]['y'] -= self.step
                
#                 # RIM切换
#                 elif key.isdigit() and 1 <= int(key) <= len(self.rim_list):
#                     self.current_rim = self.rim_list[int(key)-1]
#                     self.get_logger().info(f"切换到控制: {self.current_rim}")
                
#                 # 步长调整
#                 elif key == '+':
#                     self.step = round(self.step + 0.05, 2)
#                     self.get_logger().info(f"步长调整为: {self.step:.2f}m")
#                 elif key == '-':
#                     self.step = max(0.05, round(self.step - 0.05, 2))
#                     self.get_logger().info(f"步长调整为: {self.step:.2f}m")
                
#                 # 退出
#                 elif key == 'q':
#                     break
#                 else:
#                     continue
                
#                 # 发布TF更新
#                 self.publish_tf(self.current_rim)
                
#         finally:
#             self.reset_keyboard()
#             self.get_logger().info("键盘控制已关闭")

# def main():
#     rclpy.init()
#     node = KeyboardRimsControl()
#     try:
#         rclpy.spin(node)
#     except KeyboardInterrupt:
#         pass
#     finally:
#         node.destroy_node()
#         rclpy.shutdown()

# if __name__ == '__main__':
#     main()