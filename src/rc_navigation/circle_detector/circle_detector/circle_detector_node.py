
#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
import numpy as np
from sklearn.cluster import DBSCAN
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster

class ElongatedClusterDetector(Node):
    def __init__(self):
        super().__init__('circle_detector')



        # 参数设置 - 针对长条形聚类优化
        self.declare_parameter('dbscan_eps', 3.0)          # 邻域半径
        self.declare_parameter('dbscan_min_samples', 1)   # 最小样本数
        self.declare_parameter('min_cluster_size', 15)     # 最小聚类点数
        self.declare_parameter('max_cluster_size', 30)    # 最大聚类点数
        self.declare_parameter('min_aspect_ratio', 1.5)    # 最小长宽比
        self.declare_parameter('max_aspect_ratio', 15.0)   # 最大长宽比
        self.declare_parameter('min_length', 0.5)          # 最小长度(米)
        self.declare_parameter('max_length', 2.0)          # 最大长度(米)
        self.declare_parameter('offset_distance', 0.28)    # 偏移距离(米)

        self.dbscan_eps = self.get_parameter('dbscan_eps').value
        self.dbscan_min_samples = self.get_parameter('dbscan_min_samples').value
        self.min_cluster_size = self.get_parameter('min_cluster_size').value
        self.max_cluster_size = self.get_parameter('max_cluster_size').value
        self.min_aspect_ratio = self.get_parameter('min_aspect_ratio').value
        self.max_aspect_ratio = self.get_parameter('max_aspect_ratio').value
        self.min_length = self.get_parameter('min_length').value
        self.max_length = self.get_parameter('max_length').value
        self.offset_distance = self.get_parameter('offset_distance').value



        
        # 订阅激光雷达数据
        self.subscription = self.create_subscription(
            LaserScan,
            '/scan',
            self.scan_callback,
            10)
        
        # TF广播器
        self.tf_broadcaster = TransformBroadcaster(self)
        
        
        
        # self.get_logger().info("Elongated Cluster Detector initialized")

    def scan_callback(self, msg):
        # 1. 将激光数据转换为笛卡尔坐标
        points = []
        valid_indices = []
        for i, distance in enumerate(msg.ranges):
            if not np.isinf(distance) and not np.isnan(distance) and distance > 0.1:
                angle = msg.angle_min + i * msg.angle_increment
                x = distance * np.cos(angle)
                y = distance * np.sin(angle)
                points.append([x, y])
                valid_indices.append(i)
        
        if len(points) < 2:
            return
            
        points = np.array(points)
        
        # 2. 使用DBSCAN进行聚类
        eps = self.dbscan_eps
        # self.get_logger().warn(f"eps={eps}")
        min_samples = self.dbscan_min_samples
        dbscan = DBSCAN(eps=eps, min_samples=min_samples)
        labels = dbscan.fit_predict(points)
        
        unique_labels = set(labels)
        
        # 3. 分析每个聚类
        elongated_clusters = []
        for k in unique_labels:
            if k == -1:  # 噪声点
                continue
                
            # 获取当前聚类的所有点
            class_member_mask = (labels == k)
            cluster_points = points[class_member_mask]
            cluster_indices = np.array(valid_indices)[class_member_mask]
            
            cluster_size = len(cluster_points)
            if cluster_size > self.max_cluster_size:
                continue
            if cluster_size < self.min_cluster_size:
                continue
                
            # 计算聚类特征
            centroid = np.mean(cluster_points, axis=0)
            
            # 计算协方差矩阵和特征值
            cov_matrix = np.cov(cluster_points.T)
            eigvals, eigvecs = np.linalg.eig(cov_matrix)
            
            # 确保特征值按降序排列
            if eigvals[0] < eigvals[1]:
                eigvals = np.array([eigvals[1], eigvals[0]])
                eigvecs = eigvecs[:, [1, 0]]
            
            # 计算长宽比和长度
            aspect_ratio = np.sqrt(eigvals[0] / eigvals[1])
            length = 4 * np.sqrt(eigvals[0])  # 4倍标准差覆盖大部分点
            
            # 检查是否符合长条形聚类条件
            min_ar = self.min_aspect_ratio
            max_ar = self.max_aspect_ratio
            min_len = self.min_length
            max_len = self.max_length
            
            if (aspect_ratio > min_ar and aspect_ratio < max_ar and
                length > min_len and length < max_len):
                
                # 计算主轴方向
                main_axis = eigvecs[:, 0]
                
                # 计算点集在主轴上的投影
                projections = np.dot(cluster_points - centroid, main_axis)
                
                # 找到主轴上的两个端点
                min_idx = np.argmin(projections)
                max_idx = np.argmax(projections)
                
                rim1_end = cluster_points[min_idx]
                rim2_end = cluster_points[max_idx]
                
                # 计算长边中点
                midpoint = (rim1_end + rim2_end) / 2.0
                
                # 计算长边方向向量
                direction_vector = rim2_end - rim1_end
                if np.linalg.norm(direction_vector) < 1e-5:  # 避免除以零
                    continue
                
                # 计算垂直于长边的方向向量
                perpendicular = np.array([-direction_vector[1], direction_vector[0]])
                perpendicular = perpendicular / np.linalg.norm(perpendicular)  # 归一化
                
                # 计算两个偏移点位置 (距离中点25cm，方向向外)
                offset_distance = self.offset_distance
                rim1 = midpoint + perpendicular * offset_distance
                rim2 = midpoint - perpendicular * offset_distance
                
                elongated_clusters.append({
                    'rim1': rim1,
                    'rim2': rim2,
                    'midpoint': midpoint,
                    'aspect_ratio': aspect_ratio,
                    'length': length
                })
        
        # 4. 选择最长的聚类(如果有多个)
        if elongated_clusters:
            # 按长度排序
            elongated_clusters.sort(key=lambda x: -x['length'])
            target_cluster = elongated_clusters[0]
            
            # 发布TF
            self.publish_tf(target_cluster['rim1'], target_cluster['rim2'])
            
            self.get_logger().info(
                f"Found elongated cluster: "
                f"Length={target_cluster['length']:.2f}m, "
                f"Aspect ratio={target_cluster['aspect_ratio']:.2f}, "
                f"Midpoint=({target_cluster['midpoint'][0]:.2f}, {target_cluster['midpoint'][1]:.2f}), "
                f"Rim1=({target_cluster['rim1'][0]:.2f}, {target_cluster['rim1'][1]:.2f}), "
                f"Rim2=({target_cluster['rim2'][0]:.2f}, {target_cluster['rim2'][1]:.2f})",
                throttle_duration_sec=1.0
            )
        else:
            self.get_logger().info("No elongated cluster found", throttle_duration_sec=1.0)

    def publish_tf(self, rim1, rim2):
        # 发布rim1
        t1 = TransformStamped()
        t1.header.stamp = self.get_clock().now().to_msg()
        t1.header.frame_id = 'livox_frame'
        t1.child_frame_id = 'rim1'
        t1.transform.translation.x = float(rim1[0])
        t1.transform.translation.y = float(rim1[1])
        t1.transform.translation.z = 0.0
        t1.transform.rotation.x = 0.0
        t1.transform.rotation.y = 0.0
        t1.transform.rotation.z = 0.0
        t1.transform.rotation.w = 1.0
        
        # 发布rim2
        t2 = TransformStamped()
        t2.header.stamp = t1.header.stamp
        t2.header.frame_id = 'livox_frame'
        t2.child_frame_id = 'rim2'
        t2.transform.translation.x = float(rim2[0])
        t2.transform.translation.y = float(rim2[1])
        t2.transform.translation.z = 0.0
        t2.transform.rotation.x = 0.0
        t2.transform.rotation.y = 0.0
        t2.transform.rotation.z = 0.0
        t2.transform.rotation.w = 1.0
        
        # 广播TF
        self.tf_broadcaster.sendTransform(t1)
        self.tf_broadcaster.sendTransform(t2)

def main(args=None):
    rclpy.init(args=args)
    node = ElongatedClusterDetector()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()















# #!/usr/bin/env python3
# import rclpy
# from rclpy.node import Node
# from sensor_msgs.msg import LaserScan
# import numpy as np
# from sklearn.cluster import DBSCAN
# from geometry_msgs.msg import TransformStamped
# from tf2_ros import TransformBroadcaster

# class ElongatedClusterDetector(Node):
#     def __init__(self):
#         super().__init__('circle_detector')



#         # 参数设置 - 针对长条形聚类优化
#         self.declare_parameter('dbscan_eps', 3.0)          # 邻域半径
#         self.declare_parameter('dbscan_min_samples', 1)   # 最小样本数
#         self.declare_parameter('min_cluster_size', 15)     # 最小聚类点数
#         self.declare_parameter('max_cluster_size', 30)    # 最大聚类点数
#         self.declare_parameter('min_aspect_ratio', 1.5)    # 最小长宽比
#         self.declare_parameter('max_aspect_ratio', 15.0)   # 最大长宽比
#         self.declare_parameter('min_length', 0.5)          # 最小长度(米)
#         self.declare_parameter('max_length', 2.0)          # 最大长度(米)
#         self.declare_parameter('offset_distance', 0.28)    # 偏移距离(米)

#         # self.dbscan_eps = self.get_parameter('dbscan_eps').value
#         # self.dbscan_min_samples = self.get_parameter('dbscan_min_samples').value
#         # self.min_cluster_size = self.get_parameter('min_cluster_size').value
#         # self.max_cluster_size = self.get_parameter('max_cluster_size').value
#         # self.min_aspect_ratio = self.get_parameter('min_aspect_ratio').value
#         # self.max_aspect_ratio = self.get_parameter('max_aspect_ratio').value
#         # self.min_length = self.get_parameter('min_length').value
#         # self.max_length = self.get_parameter('max_length').value
#         # self.offset_distance = self.get_parameter('offset_distance').value



        
#         # 订阅激光雷达数据
#         self.subscription = self.create_subscription(
#             LaserScan,
#             '/scan',
#             self.scan_callback,
#             10)
        
#         # TF广播器
#         self.tf_broadcaster = TransformBroadcaster(self)
        
        
        
#         # self.get_logger().info("Elongated Cluster Detector initialized")

#     def scan_callback(self, msg):
#         # 1. 将激光数据转换为笛卡尔坐标
#         points = []
#         valid_indices = []
#         for i, distance in enumerate(msg.ranges):
#             if not np.isinf(distance) and not np.isnan(distance) and distance > 0.1:
#                 angle = msg.angle_min + i * msg.angle_increment
#                 x = distance * np.cos(angle)
#                 y = distance * np.sin(angle)
#                 points.append([x, y])
#                 valid_indices.append(i)
        
#         if len(points) < 2:
#             return
            
#         points = np.array(points)
        
#         # 2. 使用DBSCAN进行聚类
#         eps = self.get_parameter('dbscan_eps').value
#         self.get_logger().warn(f"eps={eps}")
#         min_samples = self.get_parameter('dbscan_min_samples').value
#         dbscan = DBSCAN(eps=eps, min_samples=min_samples)
#         labels = dbscan.fit_predict(points)
        
#         unique_labels = set(labels)
        
#         # 3. 分析每个聚类
#         elongated_clusters = []
#         for k in unique_labels:
#             if k == -1:  # 噪声点
#                 continue
                
#             # 获取当前聚类的所有点
#             class_member_mask = (labels == k)
#             cluster_points = points[class_member_mask]
#             cluster_indices = np.array(valid_indices)[class_member_mask]
            
#             cluster_size = len(cluster_points)
#             if cluster_size > self.get_parameter('max_cluster_size').value:
#                 continue
#             if cluster_size < self.get_parameter('min_cluster_size').value:
#                 continue
                
#             # 计算聚类特征
#             centroid = np.mean(cluster_points, axis=0)
            
#             # 计算协方差矩阵和特征值
#             cov_matrix = np.cov(cluster_points.T)
#             eigvals, eigvecs = np.linalg.eig(cov_matrix)
            
#             # 确保特征值按降序排列
#             if eigvals[0] < eigvals[1]:
#                 eigvals = np.array([eigvals[1], eigvals[0]])
#                 eigvecs = eigvecs[:, [1, 0]]
            
#             # 计算长宽比和长度
#             aspect_ratio = np.sqrt(eigvals[0] / eigvals[1])
#             length = 4 * np.sqrt(eigvals[0])  # 4倍标准差覆盖大部分点
            
#             # 检查是否符合长条形聚类条件
#             min_ar = self.get_parameter('min_aspect_ratio').value
#             max_ar = self.get_parameter('max_aspect_ratio').value
#             min_len = self.get_parameter('min_length').value
#             max_len = self.get_parameter('max_length').value
            
#             if (aspect_ratio > min_ar and aspect_ratio < max_ar and
#                 length > min_len and length < max_len):
                
#                 # 计算主轴方向
#                 main_axis = eigvecs[:, 0]
                
#                 # 计算点集在主轴上的投影
#                 projections = np.dot(cluster_points - centroid, main_axis)
                
#                 # 找到主轴上的两个端点
#                 min_idx = np.argmin(projections)
#                 max_idx = np.argmax(projections)
                
#                 rim1_end = cluster_points[min_idx]
#                 rim2_end = cluster_points[max_idx]
                
#                 # 计算长边中点
#                 midpoint = (rim1_end + rim2_end) / 2.0
                
#                 # 计算长边方向向量
#                 direction_vector = rim2_end - rim1_end
#                 if np.linalg.norm(direction_vector) < 1e-5:  # 避免除以零
#                     continue
                
#                 # 计算垂直于长边的方向向量
#                 perpendicular = np.array([-direction_vector[1], direction_vector[0]])
#                 perpendicular = perpendicular / np.linalg.norm(perpendicular)  # 归一化
                
#                 # 计算两个偏移点位置 (距离中点25cm，方向向外)
#                 offset_distance = self.get_parameter('offset_distance').value
#                 rim1 = midpoint + perpendicular * offset_distance
#                 rim2 = midpoint - perpendicular * offset_distance
                
#                 elongated_clusters.append({
#                     'rim1': rim1,
#                     'rim2': rim2,
#                     'midpoint': midpoint,
#                     'aspect_ratio': aspect_ratio,
#                     'length': length
#                 })
        
#         # 4. 选择最长的聚类(如果有多个)
#         if elongated_clusters:
#             # 按长度排序
#             elongated_clusters.sort(key=lambda x: -x['length'])
#             target_cluster = elongated_clusters[0]
            
#             # 发布TF
#             self.publish_tf(target_cluster['rim1'], target_cluster['rim2'])
            
#             self.get_logger().info(
#                 f"Found elongated cluster: "
#                 f"Length={target_cluster['length']:.2f}m, "
#                 f"Aspect ratio={target_cluster['aspect_ratio']:.2f}, "
#                 f"Midpoint=({target_cluster['midpoint'][0]:.2f}, {target_cluster['midpoint'][1]:.2f}), "
#                 f"Rim1=({target_cluster['rim1'][0]:.2f}, {target_cluster['rim1'][1]:.2f}), "
#                 f"Rim2=({target_cluster['rim2'][0]:.2f}, {target_cluster['rim2'][1]:.2f})",
#                 throttle_duration_sec=1.0
#             )
#         else:
#             self.get_logger().info("No elongated cluster found", throttle_duration_sec=1.0)

#     def publish_tf(self, rim1, rim2):
#         # 发布rim1
#         t1 = TransformStamped()
#         t1.header.stamp = self.get_clock().now().to_msg()
#         t1.header.frame_id = 'livox_frame'
#         t1.child_frame_id = 'rim1'
#         t1.transform.translation.x = float(rim1[0])
#         t1.transform.translation.y = float(rim1[1])
#         t1.transform.translation.z = 0.0
#         t1.transform.rotation.x = 0.0
#         t1.transform.rotation.y = 0.0
#         t1.transform.rotation.z = 0.0
#         t1.transform.rotation.w = 1.0
        
#         # 发布rim2
#         t2 = TransformStamped()
#         t2.header.stamp = t1.header.stamp
#         t2.header.frame_id = 'livox_frame'
#         t2.child_frame_id = 'rim2'
#         t2.transform.translation.x = float(rim2[0])
#         t2.transform.translation.y = float(rim2[1])
#         t2.transform.translation.z = 0.0
#         t2.transform.rotation.x = 0.0
#         t2.transform.rotation.y = 0.0
#         t2.transform.rotation.z = 0.0
#         t2.transform.rotation.w = 1.0
        
#         # 广播TF
#         self.tf_broadcaster.sendTransform(t1)
#         self.tf_broadcaster.sendTransform(t2)

# def main(args=None):
#     rclpy.init(args=args)
#     node = ElongatedClusterDetector()
#     rclpy.spin(node)
#     node.destroy_node()
#     rclpy.shutdown()

# if __name__ == '__main__':
#     main()






































#qiu kuang


# #!/usr/bin/env python3
# import rclpy
# from rclpy.node import Node
# from sensor_msgs.msg import LaserScan
# import numpy as np
# from sklearn.cluster import DBSCAN
# from geometry_msgs.msg import TransformStamped
# from tf2_ros import TransformBroadcaster

# class CompactClusterDetector(Node):
#     def __init__(self):
#         super().__init__('compact_cluster_detector')
        
#         # 订阅激光雷达数据
#         self.subscription = self.create_subscription(
#             LaserScan,
#             '/scan',
#             self.scan_callback,
#             10)
        
#         # TF广播器
#         self.tf_broadcaster = TransformBroadcaster(self)
        
#         # 参数设置 - 针对紧凑型聚类优化
#         self.declare_parameter('dbscan_eps', 0.5)        # 邻域半径
#         self.declare_parameter('dbscan_min_samples', 1) # 最小样本数
#         self.declare_parameter('min_cluster_size', 20)   # 最小聚类点数
#         self.declare_parameter('max_cluster_size', 80)   # 最da聚类点数
#         self.declare_parameter('max_aspect_ratio', 2.5) # 最大长宽比(过滤长条形)
#         self.declare_parameter('min_compactness', 0.5)   # 最小紧凑度
        
#         self.get_logger().info("Compact Cluster Detector initialized")

#     def scan_callback(self, msg):
#         # 1. 将激光数据转换为笛卡尔坐标
#         points = []
#         for i, distance in enumerate(msg.ranges):
#             if not np.isinf(distance) and not np.isnan(distance):
#                 angle = msg.angle_min + i * msg.angle_increment
#                 x = distance * np.cos(angle)
#                 y = distance * np.sin(angle)
#                 points.append([x, y])
        
#         if len(points) < 2:
#             return
            
#         points = np.array(points)
        
#         # 2. 使用DBSCAN进行聚类
#         eps = self.get_parameter('dbscan_eps').value
#         min_samples = self.get_parameter('dbscan_min_samples').value
#         dbscan = DBSCAN(eps=eps, min_samples=min_samples)
#         labels = dbscan.fit_predict(points)
        
#         unique_labels = set(labels)
        
#         # 3. 分析每个聚类
#         compact_clusters = []
#         for k in unique_labels:
#             if k == -1:  # 噪声点
#                 continue
                
#             # 获取当前聚类的所有点
#             class_member_mask = (labels == k)
#             cluster_points = points[class_member_mask]
            
#             if len(cluster_points) > self.get_parameter('max_cluster_size').value:
#                 continue

#             # 跳过太小的聚类
#             if len(cluster_points) < self.get_parameter('min_cluster_size').value:
#                 continue
                
#             # 计算聚类特征
#             centroid = np.mean(cluster_points, axis=0)
#             cov = np.cov(cluster_points.T)
#             eigvals = np.linalg.eigvals(cov)
            
#             # 计算长宽比和紧凑度
#             if eigvals[0] > eigvals[1]:
#                 aspect_ratio = np.sqrt(eigvals[0] / eigvals[1])
#             else:
#                 aspect_ratio = np.sqrt(eigvals[1] / eigvals[0])
                
#             compactness = (4 * np.pi * np.sqrt(eigvals[0] * eigvals[1])) / (np.sum((cluster_points - centroid)**2) / len(cluster_points))
            
#             # 检查是否符合紧凑型聚类条件
#             if (aspect_ratio < self.get_parameter('max_aspect_ratio').value and 
#                 compactness > self.get_parameter('min_compactness').value):
                
#                 compact_clusters.append({
#                     'points': cluster_points,
#                     'centroid': centroid,
#                     'aspect_ratio': aspect_ratio,
#                     'compactness': compactness
#                 })
        
#         # 4. 选择最紧凑的聚类(如果有多个)
#         if compact_clusters:
#             # 按紧凑度排序
#             compact_clusters.sort(key=lambda x: -x['compactness'])
#             target_cluster = compact_clusters[0]
            
#             # 发布TF
#             self.publish_tf(target_cluster['centroid'][0], target_cluster['centroid'][1])
            
#             self.get_logger().info(
#                 f"Found compact cluster at ({target_cluster['centroid'][0]:.2f}, {target_cluster['centroid'][1]:.2f}) "
#                 f"Aspect ratio: {target_cluster['aspect_ratio']:.2f}, "
#                 f"Compactness: {target_cluster['compactness']:.2f}",
#                 throttle_duration_sec=1.0
#             )

#     def publish_tf(self, x, y):
#         t = TransformStamped()
        
#         # 设置TF头信息
#         t.header.stamp = self.get_clock().now().to_msg()
#         t.header.frame_id = 'livox_frame'
#         t.child_frame_id = 'rim5'
        
#         # 设置变换
#         t.transform.translation.x = float(x)
#         t.transform.translation.y = float(y)
#         t.transform.translation.z = 0.0
        
#         # 无旋转
#         t.transform.rotation.x = 0.0
#         t.transform.rotation.y = 0.0
#         t.transform.rotation.z = 0.0
#         t.transform.rotation.w = 1.0
        
#         # 广播TF
#         self.tf_broadcaster.sendTransform(t)

# def main(args=None):
#     rclpy.init(args=args)
#     node = CompactClusterDetector()
#     rclpy.spin(node)
#     node.destroy_node()
#     rclpy.shutdown()

# if __name__ == '__main__':
#     main()
