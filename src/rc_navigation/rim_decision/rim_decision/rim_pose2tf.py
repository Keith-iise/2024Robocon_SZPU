#!/usr/bin/env python3
import rclpy
import time
from rclpy.node import Node
from geometry_msgs.msg import PoseWithCovarianceStamped
from tf2_ros import StaticTransformBroadcaster
from geometry_msgs.msg import TransformStamped

class MultiRimTfPublisher(Node):
    def __init__(self):
        super().__init__('rim_pose2tf')
        
        # 参数系统初始化
        self.param_dict = {}
        self.init_parameters()
        time.sleep(2)
        
        # TF广播器初始化
        self.tf_broadcaster = StaticTransformBroadcaster(self)
        
        # RIM状态管理
        self.rims = {
            'rim1': {'pose': None, 'received': False},
            'rim2': {'pose': None, 'received': False}
        }
        
        # 立即发布初始TF
        self.publish_all_initial_transforms()
        
        # 订阅话题（延迟初始化）
        self.init_subscriptions()

    def init_parameters(self):
        """ 声明并加载所有参数 """
        for rim in ['rim1', 'rim2']:
            # 位置参数
            for axis in ['x', 'y', 'z']:
                param_name = f'{rim}_initpose_{axis}'
                self.declare_parameter(param_name, 0.0)
                self.param_dict[param_name] = self.get_parameter(param_name).value
            
            # 四元数参数
            for q in ['qx', 'qy', 'qz', 'qw']:
                param_name = f'{rim}_initpose_{q}'
                default_val = 0.0 if q != 'qw' else 1.0
                self.declare_parameter(param_name, default_val)
                self.param_dict[param_name] = self.get_parameter(param_name).value
        
        self.get_logger().info("参数加载完成")

    def init_subscriptions(self):
        """ 初始化所有话题订阅 """
        for rim in self.rims.keys():
            self.create_subscription(
                PoseWithCovarianceStamped,
                f'/{rim}pose',
                lambda msg, rim=rim: self.pose_callback(msg, rim),
                10
            )
        self.get_logger().info("话题订阅已初始化")

    def publish_all_initial_transforms(self):
        """ 启动时立即发布所有RIM的初始TF """
        # self.publish_transform('rim1', is_initial=True)
        # self.publish_transform('rim2', is_initial=True)
        # for rim_name in self.rims:
        #     self.publish_transform(rim_name, is_initial=True)
        #     self.get_logger().info(f"当前初始化：{rim_name}")
        #     time.sleep(0.3)
        self.publish_all_transforms()
        self.get_logger().warning("已发布所有RIM的初始TF变换")

    def validate_quaternion(self, qx, qy, qz, qw):
        """ 四元数归一化检查 """
        norm = (qw**2 + qx**2 + qy**2 + qz**2)**0.5
        if abs(norm - 1.0) > 1e-6:
            self.get_logger().error(f"非单位四元数 (norm={norm:.4f})，已自动归一化")
            return qx/norm, qy/norm, qz/norm, qw/norm
        return qx, qy, qz, qw

    def pose_callback(self, msg, rim_name):
        """ 处理新收到的pose数据 """
        self.get_logger().info(f"收到 {rim_name} 的新pose数据")
        self.rims[rim_name]['pose'] = msg
        self.rims[rim_name]['received'] = True
        self.publish_transform(rim_name)


    def publish_all_transforms(self):
        transforms = []
        for rim_name in self.rims:
            t = TransformStamped()
            t.header.stamp = self.get_clock().now().to_msg()
            t.header.frame_id = 'livox_frame'
            t.child_frame_id = rim_name
            
            prefix = f'{rim_name}_initpose_'
            t.transform.translation.x = self.param_dict[prefix + 'x']
            t.transform.translation.y = self.param_dict[prefix + 'y']
            t.transform.translation.z = self.param_dict[prefix + 'z']

            qx, qy, qz, qw = self.validate_quaternion(
                self.param_dict[prefix + 'qx'],
                self.param_dict[prefix + 'qy'],
                self.param_dict[prefix + 'qz'],
                self.param_dict[prefix + 'qw']
            )
            t.transform.rotation.x = qx
            t.transform.rotation.y = qy
            t.transform.rotation.z = qz
            t.transform.rotation.w = qw

            transforms.append(t)
            self.get_logger().info(f"已构建 {rim_name} 的初始TF")

        self.tf_broadcaster.sendTransform(transforms)
        self.get_logger().warning("已批量发布所有RIM的初始TF变换")

    def publish_transform(self, rim_name, is_initial=False):
        """ 发布TF变换 """
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = 'map'
        t.child_frame_id = rim_name
        
        # 优先使用实时pose数据
        if self.rims[rim_name]['received']:
            pose = self.rims[rim_name]['pose'].pose.pose
            t.transform.translation.x = pose.position.x
            t.transform.translation.y = pose.position.y
            t.transform.translation.z = 0.0  # 2D平面
            t.transform.rotation = pose.orientation
        else:
            # 使用参数化初始值
            prefix = f'{rim_name}_initpose_'
            t.transform.translation.x = self.param_dict[prefix + 'x']
            t.transform.translation.y = self.param_dict[prefix + 'y']
            t.transform.translation.z = self.param_dict[prefix + 'z']
            
            qx, qy, qz, qw = self.validate_quaternion(
                self.param_dict[prefix + 'qx'],
                self.param_dict[prefix + 'qy'],
                self.param_dict[prefix + 'qz'],
                self.param_dict[prefix + 'qw']
            )
            t.transform.rotation.x = qx
            t.transform.rotation.y = qy
            t.transform.rotation.z = qz
            t.transform.rotation.w = qw
        
        self.tf_broadcaster.sendTransform(t)
        if is_initial:
            self.get_logger().debug(f"发布 {rim_name} 的初始TF")

def main():
    rclpy.init()
    node = MultiRimTfPublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("节点被手动终止")
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()








# ##!/usr/bin/env python3
# import rclpy
# from rclpy.node import Node
# from geometry_msgs.msg import PoseWithCovarianceStamped
# from tf2_ros import StaticTransformBroadcaster
# from geometry_msgs.msg import TransformStamped

# class MultiRimTfPublisher(Node):
#     def __init__(self):
#         super().__init__('rim_pose2tf')


        
#          # 参数声明与获取
#         self.param_dict = {}
        
#         # 为每个RIM声明参数
#         for rim in ['rim1', 'rim2']:
#             # 位置参数
#             for axis in ['x', 'y', 'z']:
#                 param_name = f'{rim}_initpose_{axis}'
#                 self.declare_parameter(param_name, 0.0)
#                 self.param_dict[param_name] = self.get_parameter(param_name).value
            
#             # 四元数参数
#             for q in ['qx', 'qy', 'qz', 'qw']:
#                 param_name = f'{rim}_initpose_{q}'
#                 default_val = 0.0 if q != 'qw' else 1.0  # qw默认为1.0
#                 self.declare_parameter(param_name, default_val)
#                 self.param_dict[param_name] = self.get_parameter(param_name).value

#         self.get_logger().info(f"加载参数: {self.param_dict}")
        

#         self.tf_broadcaster = StaticTransformBroadcaster(self)
        
#         # 维护所有RIM的状态
#         self.rims = {
#             'rim1': {'pose': None, 'received': False},
#             'rim2': {'pose': None, 'received': False}
#         }
        
#         # 为每个RIM创建订阅
#         for rim in self.rims.keys():
#             self.create_subscription(
#                 PoseWithCovarianceStamped,
#                 f'/{rim}pose',
#                 lambda msg, rim=rim: self.pose_callback(msg, rim),
#                 10
#             )
#         self.initpose_flag = False
#         # 统一超时检查
#         self.timer = self.create_timer(1.0, self.check_timeout)

#     def validate_quaternion(self, qx, qy, qz, qw):
#         norm = (qw**2 + qx**2 + qy**2 + qz**2)**0.5
#         if abs(norm - 1.0) > 1e-6:
#             self.get_logger().error("非法参数，重新归一化")
#             return qx/norm, qy/norm, qz/norm, qw/norm
#         return qx, qy, qz, qw

#     def pose_callback(self, msg, rim_name):
#         self.get_logger().info(f"收到 {rim_name} 的初始pose")
        
#         # 更新状态并发布TF
#         self.rims[rim_name]['pose'] = msg
#         self.rims[rim_name]['received'] = True
#         self.publish_transform(rim_name)

#     def publish_transform(self, rim_name):
#         t = TransformStamped()
#         t.header.stamp = self.get_clock().now().to_msg()
#         t.header.frame_id = 'map'
#         t.child_frame_id = rim_name  # 动态设置frame_id
        
#         if self.rims[rim_name]['pose']:
#             pose = self.rims[rim_name]['pose'].pose.pose
#             t.transform.translation.x = pose.position.x
#             t.transform.translation.y = pose.position.y
#             t.transform.translation.z = 0.0
#             t.transform.rotation = pose.orientation
        

#         if not self.rims[rim_name]['received']:
#             # 从参数加载默认姿态
#             prefix = f'{rim_name}_initpose_'
#             t.transform.translation.x = self.param_dict[prefix + 'x']
#             t.transform.translation.y = self.param_dict[prefix + 'y']
#             t.transform.translation.z = self.param_dict[prefix + 'z']
            
#             # 处理四元数
#             qx, qy, qz, qw = self.validate_quaternion(
#                 self.param_dict[prefix + 'qx'],
#                 self.param_dict[prefix + 'qy'],
#                 self.param_dict[prefix + 'qz'],
#                 self.param_dict[prefix + 'qw']
#             )
#             t.transform.rotation.x = qx
#             t.transform.rotation.y = qy
#             t.transform.rotation.z = qz
#             t.transform.rotation.w = qw
        
        
#         self.tf_broadcaster.sendTransform(t)

#     def check_timeout(self):
#         for rim_name, data in self.rims.items():
#             if self.initpose_flag == False:
#                 self.initpose_flag = True
#                 self.get_logger().warn(f"{rim_name} 初始化pose")
#                 self.publish_transform(rim_name)

# def main():
#     rclpy.init()
#     node = MultiRimTfPublisher()
#     try:
#         rclpy.spin(node)
#     finally:
#         node.destroy_node()
#         rclpy.shutdown()

# if __name__ == '__main__':
#     main()

