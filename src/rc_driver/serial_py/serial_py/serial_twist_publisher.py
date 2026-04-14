
# from tf2_ros import TransformException, Buffer, TransformListener
# import rclpy
# from rclpy.node import Node
# import math

# class RimYawNode(Node):
#     def __init__(self):
#         super().__init__('rim_yaw_node')
#         self.tf_buffer = Buffer()
#         self.tf_listener = TransformListener(self.tf_buffer, self)

#         self.timer = self.create_timer(1.0, self.timer_callback)

#     def timer_callback(self):
#         try:
#             t1 = self.tf_buffer.lookup_transform('base_link', 'rim1', rclpy.time.Time())
#             t2 = self.tf_buffer.lookup_transform('base_link', 'rim2', rclpy.time.Time())

#             x1, y1 = t1.transform.translation.x, t1.transform.translation.y
#             x2, y2 = t2.transform.translation.x, t2.transform.translation.y

#             d1 = math.hypot(x1, y1)
#             d2 = math.hypot(x2, y2)

#             if d1 < d2:
#                 x, y = x1, y1
#                 nearest = 'rim1'
#             else:
#                 x, y = x2, y2
#                 nearest = 'rim2'

#             yaw_rad = math.atan2(y, x)
#             yaw_deg = math.degrees(yaw_rad)

#             self.get_logger().info(f"Nearest: {nearest}")
#             self.get_logger().info(f"偏航角: {yaw_deg:.2f}")

#         except TransformException as ex:
#             self.get_logger().error(f"TF Exception: {ex}")


# def main():
#     rclpy.init()
#     node = RimYawNode()
#     rclpy.spin(node)
#     rclpy.shutdown()

# if __name__ == '__main__':
#     main()





# import rclpy
# from rclpy.node import Node
# from tf2_ros import TransformException, Buffer, TransformListener
# import math


# class RimDistanceNode(Node):
#     def __init__(self):
#         super().__init__('rim_distance_node')

#         self.tf_buffer = Buffer()
#         self.tf_listener = TransformListener(self.tf_buffer, self)

#         # 定时器定期执行任务
#         self.timer = self.create_timer(1.0, self.timer_callback)

#     def timer_callback(self):
#         try:
#             # 获取 base_link 到 rim1 和 rim2 的变换
#             t1 = self.tf_buffer.lookup_transform('base_link', 'rim1', rclpy.time.Time())
#             t2 = self.tf_buffer.lookup_transform('base_link', 'rim2', rclpy.time.Time())

#             # 提取位置 (相对于 base_link)
#             x1, y1 = t1.transform.translation.x, t1.transform.translation.y
#             x2, y2 = t2.transform.translation.x, t2.transform.translation.y

#             # 计算距离
#             d1 = math.hypot(x1, y1)
#             d2 = math.hypot(x2, y2)

#             self.get_logger().info(f"rim1距离: {d1:.3f}")
#             self.get_logger().info(f"rim2距离: {d2:.3f}")

#             # 判断哪个更近
#             if d1 < d2:
#                 nearest_rim = 'rim1'
#                 target_x, target_y = x1, y1
#             else:
#                 nearest_rim = 'rim2'
#                 target_x, target_y = x2, y2

#             self.get_logger().info(f"最近的 rim: {nearest_rim}")

#             # 计算偏航角（弧度转角度）
#             yaw_rad = math.atan2(target_y, target_x)
#             yaw_deg = math.degrees(yaw_rad)

#             self.get_logger().info(f"偏航角: {yaw_deg:.2f}")

#         except TransformException as ex:
#             self.get_logger().error(f"无法找到TF: {ex}")


# def main():
#     rclpy.init()
#     node = RimDistanceNode()
#     rclpy.spin(node)
#     rclpy.shutdown()


# if __name__ == '__main__':
#     main()


# #!/usr/bin/env python3
# import math
# import rclpy
# import serial
# import struct
# from rclpy.node import Node
# from geometry_msgs.msg import Twist
# from tf2_ros import TransformException, Buffer, TransformListener


# class CmdVelSubscriber(Node):
#     def __init__(self):
#         super().__init__('cmd_vel_subscriber')


#         # 初始化 last_yaw 和 last_distance
#         self.last_yaw = 0.0
#         self.last_distance = 0.0

#         # 初始化 TF 缓冲区
#         self.tf_buffer = Buffer()
#         self.tf_listener = TransformListener(self.tf_buffer, self)  


#         # 参数配置
#         self.declare_parameter('port', '/dev/ttyACM0')
#         self.declare_parameter('baudrate', 115200)
#         self.declare_parameter('linear_scale', 1000.0)  
#         self.declare_parameter('angular_scale', 1000.0)  
#         self.declare_parameter('speed_scale', 1.0)  

#         port = self.get_parameter('port').get_parameter_value().string_value
#         baudrate = self.get_parameter('baudrate').get_parameter_value().integer_value
#         self.linear_scale = self.get_parameter('linear_scale').get_parameter_value().double_value
#         self.angular_scale = self.get_parameter('angular_scale').get_parameter_value().double_value
#         self.angular_scale = self.get_parameter('speed_scale').get_parameter_value().double_value
        
#                 # 初始化串口
#         try:
#             self.ser = serial.Serial(port, baudrate, timeout=1)
#             self.get_logger().info(f'串口 {port} 已打开，波特率 {baudrate}')
#         except Exception as e:
#             self.get_logger().error(f'无法打开串口: {e}')
#             raise

#         # 订阅 /cmd_vel 话题
#         self.timer = self.create_timer(0.1, self.timer_callback)  # 每 100ms 触发一次
#         self.get_logger().info("正在监听 /cmd_vel 话题...")
    

#     def get_yaw(self):

#         rims = ["rim1", "rim2"]
#         distances_and_yaw = {}
#         for rim in rims:
#             try:
#                 transform = self.tf_buffer.lookup_transform("base_link", rim, rclpy.time.Time(seconds=0))
#                 x = transform.transform.translation.x
#                 y = transform.transform.translation.y
#                 distance = math.hypot(x, y)

#                 qx = transform.transform.rotation.x
#                 qy = transform.transform.rotation.y
#                 qz = transform.transform.rotation.z
#                 qw = transform.transform.rotation.w

#                 siny_cosp = 2 * (qw * qz + qx * qy)
#                 cosy_cosp = 1 - 2 * (qy * qy + qz * qz)
#                 yaw = math.atan2(siny_cosp, cosy_cosp)
#                 yaw_deg = math.degrees(yaw)

#                 distances_and_yaw[rim] = (distance, yaw_deg)
#             except Exception as ex:
#                 self.get_logger().warn(f"无法获取 {rim} 的 TF: {str(ex)}")

#         if distances_and_yaw:
#             nearest = min(distances_and_yaw.items(), key=lambda item: item[1][0])
#             name = nearest[0]
#             distance = nearest[1][0]
#             yaw_deg = nearest[1][1]
#             self.get_logger().info(
#                 f"最近的 rim 是 {name}，距离: {distance:.2f} m，偏向角度: {yaw_deg:.2f}°"
#             )
#             self.last_yaw = yaw_deg
#             self.last_distance = distance
#             return (yaw_deg, distance)
#         else:
#             return (self.last_yaw, self.last_distance)

#     def get_v(self,distance):
#         return distance *100

#     def shoot_ball(self):

#         now_yaw,now_distance = self.get_yaw()
        
#         now_speed = self.get_v(now_distance)

#         now_yaw = max(min(now_yaw, 0x7FFF), -0x8000)
#         now_speed = max(min(now_speed, 0x7FFF), -0x8000)

#         speed_bytes = struct.pack('>h', now_speed) 
#         yaw_bytes = struct.pack('>h', now_yaw)

#         packet = bytes([
#             0xCC,
#             speed_bytes[0], speed_bytes[1],
#             yaw_bytes[0], yaw_bytes[1],
#             0xEE
#         ])

#         # 发送数据
#         self.ser.write(packet)
#         self.get_logger().debug(f'发送数据包: {packet.hex()}')


#         # 打印出来
#         self.get_logger().info(f'接收到速度指令: Yaw :{now_yaw:.2f}, Speed :{now_speed:.2f}')
#     def timer_callback(self):
#         self.shoot_ball()


# def main(args=None):
#     rclpy.init(args=args)

#     cmd_vel_subscriber = CmdVelSubscriber()

#     try:
#         rclpy.spin(cmd_vel_subscriber)
#     except KeyboardInterrupt:
#         pass


#     cmd_vel_subscriber.destroy_node()
#     rclpy.shutdown()


# if __name__ == '__main__':
#     main()






#!/usr/bin/env python3
import math
import time
import rclpy
import serial
import struct
import numpy as np
from .pid import *
from rclpy.node import Node
from geometry_msgs.msg import Twist
from tf2_ros import TransformException, Buffer, TransformListener


class CmdVelSubscriber(Node):
    def __init__(self):
        super().__init__('cmd_vel_subscriber')

        # 参数配置
        self.declare_parameter('port', '/dev/ttyACM0')
        self.declare_parameter('baudrate', 115200)
        self.declare_parameter('linear_scale', 1000.0)  
        self.declare_parameter('angular_scale', 1000.0)
        self.declare_parameter('speed_scale', 1.0)
        self.declare_parameter('shoot_range', 4.0)
        self.declare_parameter('yaw_offset', 0.0)
        self.declare_parameter('rotate_scale', 1.0)
        self.declare_parameter('max_out', 300.0)
        self.declare_parameter('PID', [1.5,1.0,0.1])
        self.declare_parameter('speed_array', [0,0])  
        self.declare_parameter('rim_err', 0.0)
        


        self.declare_parameter('MODE', 1)
        self.declare_parameter('in_min', 1.49)
        self.declare_parameter('in_max', 3.92)
        self.declare_parameter('out_min', 83.3)
        self.declare_parameter('out_max', 265.7)


        self.declare_parameter('debug_speed', 700.0)
        self.declare_parameter('DEBUG', 0)


        port = self.get_parameter('port').get_parameter_value().string_value
        baudrate = self.get_parameter('baudrate').get_parameter_value().integer_value
        self.linear_scale = self.get_parameter('linear_scale').get_parameter_value().double_value
        self.angular_scale = self.get_parameter('angular_scale').get_parameter_value().double_value
        self.speed_scale = self.get_parameter('speed_scale').get_parameter_value().double_value
        self.shoot_range = self.get_parameter('shoot_range').get_parameter_value().double_value
        self.yaw_offset = self.get_parameter('yaw_offset').get_parameter_value().double_value
        self.rotate_scale = self.get_parameter('rotate_scale').get_parameter_value().double_value
        self.max_out = self.get_parameter('max_out').get_parameter_value().double_value
        self.PID = self.get_parameter('PID').get_parameter_value().double_array_value
        self.rim_err = self.get_parameter('rim_err').get_parameter_value().double_value


        self.MODE = self.get_parameter('MODE').get_parameter_value().integer_value
        self.in_min = self.get_parameter('in_min').get_parameter_value().double_value
        self.in_max = self.get_parameter('in_max').get_parameter_value().double_value
        self.out_min = self.get_parameter('out_min').get_parameter_value().double_value
        self.out_max = self.get_parameter('out_max').get_parameter_value().double_value

        self.DEBUG = self.get_parameter('DEBUG').get_parameter_value().integer_value
        self.debug_speed = self.get_parameter('debug_speed').get_parameter_value().double_value

        speed_array = self.get_parameter('speed_array').get_parameter_value().integer_array_value
        # speed_array = self.get_parameter('speed_array').get_parameter_value().double_array_value
        
        # speed_array = [int(x) for x in speed_array]

        # raise ValueError(speed_array)
        self.speed_dict = dict(zip(speed_array[::2], speed_array[1::2]))

        self.max_value = max(self.speed_dict.keys())
        self.min_value = min(self.speed_dict.keys())

        # self.distance_list = self.get_parameter('distance_list').get_parameter_value().double_value
        # self.speed_list = self.get_parameter('speed_list').get_parameter_value().double_value


        # self.get_logger().info(f'#################{self.rotate_scale}')
        # 变量部分
        self.now_yaw = 0
        self.last_yaw = 0

        self.now_distance = 0
        self.last_distance = 0

        self.speed_pid_controller = PIDController(
            mode=0,
            PID_params=self.PID,    #P,I,D
            max_out=self.max_out,
            max_iout=0.0
        )

        
         # TF 部分
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.temp_distance = 0


        # 串口部分
        self.ser = None
        self.serial_initialized = False
        possible_ports = ['/dev/ttyUSB0', '/dev/ttyUSB1', '/dev/ttyACM0', '/dev/ttyACM1']


        # 自动尝试打开串口
        for port in possible_ports:
            try:
                self.ser = serial.Serial(port, baudrate, timeout=1)
                if self.ser.is_open:
                    self.get_logger().info(f'成功打开串口: {port}，波特率 {baudrate}')
                    self.serial_initialized = True
                    break  # 成功打开后退出循环
            except (serial.SerialException, OSError) as e:
                self.get_logger().debug(f'无法打开串口 {port}: {e}')
                continue  # 继续尝试下一个端口

        # 如果所有端口都失败
        if not self.serial_initialized:
            error_msg = '无法打开任何串口设备，已尝试: ' + ', '.join(possible_ports)
            self.get_logger().error(error_msg)
            raise

        # # 串口部分
        # self.ser = None  
        # self.serial_initialized = False

        # # 初始化串口
        # try:
        #     self.ser = serial.Serial(port, baudrate, timeout=1)
        #     self.get_logger().info(f'串口 {port} 已打开，波特率 {baudrate}')
        # except Exception as e:
        #     self.get_logger().error(f'无法打开串口: {e}')
        #     raise
        # time.sleep(5)
        self.timer = self.create_timer(0.3, self.timer_callback)


    # def array_to_dict(self):

    #     for line in lines:
    #         if line.strip():  # 
    #             dist, speed = map(int, line.split(','))
    #             speed_dict[dist] = speed

    def get_info(self):
        '''
        获取yaw和distance
        '''
        try:
            t1 = self.tf_buffer.lookup_transform('base_link', 'rim1', rclpy.time.Time())
            t2 = self.tf_buffer.lookup_transform('base_link', 'rim2', rclpy.time.Time())

            x1, y1 = t1.transform.translation.x, t1.transform.translation.y
            x2, y2 = t2.transform.translation.x, t2.transform.translation.y

            d1 = math.hypot(x1, y1)
            d2 = math.hypot(x2, y2)

            if d1 < d2:
                x, y = x1, y1
                nearest = 'rim1'
                self.now_distance = d1
            else:
                x, y = x2, y2
                nearest = 'rim2'
                self.now_distance = d2

            yaw_rad = math.atan2(y, x)
            yaw_deg = (math.degrees(yaw_rad)- self.yaw_offset) *self.rotate_scale
            self.get_logger().info(f"航向值: {yaw_deg} , rotate_scale:{self.rotate_scale}")
            # dx = self.speed_pid_controller.calculate(ref=yaw_deg ,set_val=0)

            # self.now_yaw = -dx 
            self.now_yaw = yaw_deg

            self.last_yaw = self.now_yaw
            self.last_distance = self.now_distance

            self.get_logger().info(f"当前目标: {nearest}")
            # self.get_logger().info(f"偏航角: {yaw_deg:.2f}")



            # t1 = self.tf_buffer.lookup_transform('base_link', 'rim5', rclpy.time.Time())
            

            # x1, y1 = t1.transform.translation.x, t1.transform.translation.y
            

            # d1 = math.hypot(x1, y1)
            


            # x, y = x1, y1
            # # nearest = 'rim2'
            # self.now_distance = d1

            yaw_rad = math.atan2(y, x)
            yaw_deg = (math.degrees(yaw_rad)- self.yaw_offset) *self.rotate_scale
            self.get_logger().info(f"航向值: {yaw_deg} , rotate_scale:{self.rotate_scale}")
            # dx = self.speed_pid_controller.calculate(ref=yaw_deg ,set_val=0)

            # self.now_yaw = -dx 
            self.now_yaw = yaw_deg

            self.last_yaw = self.now_yaw
            self.last_distance = self.now_distance

            # self.get_logger().info(f"当前目标: {nearest}")

        except TransformException as ex:
            self.now_yaw = self.last_yaw
            self.now_distance = self.last_distance
            self.get_logger().error(f"TF 异常: {ex}")

    def get_know_v_moca(self):
        '''
        由记录的表格求解速度
        '''
        self.temp_distance = int((self.now_distance+self.rim_err) * 10)

        # max_value = max(self.speed_dict.keys())
        # min_value = min(self.speed_dict.keys())

        self.temp_distance = min(self.max_value,max(self.temp_distance,self.min_value))
        # temp_distance = 43
        # raise ValueError(f"temp_distance:{temp_distance}")
        # distance_list = [i for i in range(24,44)]
        # speed_list = [675,679,679,679,680,685,689,690,692,692,700,705,705,705,706,708,715,720,725,730]
        # speed_dict = {
            
        #         24: 675,
        #         25: 679,
        #         26: 679,
        #         27: 679,
        #         28: 685,
        #         29: 685,
        #         30: 690,
        #         31: 692, 
        #         32: 695, 
        #         33: 695,
        #         34: 700,
        #         35: 708, 
        #         36: 708,
        #         37: 710, 
        #         38: 710,
        #         39: 718, 
        #         40: 720, 
        #         41: 725, 
        #         42: 726,
        #         43: 728,
        #         44: 730,
        #         45: 734,
        #         46:738,
        #         47:748,
        #         48:754,
        #         49:758

        # }
        return self.speed_dict[self.temp_distance]
            
    def get_pitch(self):
        
        in_min = self.in_min
        in_max = self.in_max

        in_value = max(min(self.now_distance,in_max),in_min)
        out_min = self.out_min
        out_max = self.out_max

        # self.get_logger().info(f'####in_min:{in_min}  in_max:{in_max}')

        return out_min + (in_value - in_min) * (out_max - out_min) / (in_max - in_min)

    def get_v(self):
        '''
        由距离计算速度
        '''
        #重力加速度
        g = 9.8
        #投球高度 m
        h1 = 0.8
        #篮筐高度 m
        h2 = 2.43

        #Δy
        delta_y = h2 - h1

        #投球角度
        theta = np.radians(70)
        #更换相同单位
        d = self.now_distance


        cos_theta = np.cos(theta)
        tan_theta = np.tan(theta)
        # 检查输入合法性：确保 d * tan(theta) > delta_y
        if d * tan_theta <= delta_y:
            # print('err')
            return -1

        v = np.sqrt(
            (g * d**2) / (2*(d*tan_theta - delta_y) * (cos_theta ** 2))
        )

        return v*100
        

    def get_flag(self,yaw):
        '''
        计算flag位,在范围内为可发射，不在为自动校准中
        '''
        if self.MODE == 0:
            if self.now_distance * 10 > self.max_value or self.now_distance*10 < self.min_value:
                return 0

        else:
            if self.now_distance  > self.in_max or self.now_distance < self.in_min:
                return 0

        if -self.shoot_range < yaw < self.shoot_range:
            return 2
        else:
            return 1
        



    def uart_send(self):
        #获取yaw和distance
        self.get_info()
        flag = 0
        #初始化发送值
        yaw= int(self.now_yaw)
        pitch=int(self.get_pitch()* self.speed_scale)
        speed = int( self.get_know_v_moca() * self.speed_scale)
        flag = self.get_flag(yaw)

        # #防止超限
        speed = max(min(speed, 0x7FFF), -0x8000)
        yaw = max(min(yaw, 0x7FFF), -0x8000)
        pitch = max(min(pitch, 0x7FFF), -0x8000)


        if self.DEBUG:
            speed = int(self.debug_speed)
            # yaw = 0
            # pitch = 0
            # flag = 2

        #转换为 2 字节（有符号，大端）
        speed_bytes = struct.pack('>h', speed) 
        yaw_bytes = struct.pack('>h', yaw)
        pitch_bytes = struct.pack('>h', pitch)

        # 构造数据包
        packet = bytes([
            0xCC,
            yaw_bytes[0], yaw_bytes[1],
            pitch_bytes[0],pitch_bytes[1],
            speed_bytes[0], speed_bytes[1],
            flag,
            0xEE
        ])
        self.get_logger().info(f'发送数据包: {packet.hex()}')

        # 发送数据
        self.ser.write(packet)
        
        
        self.get_logger().info(f'初速度 x={speed:.2f}, 航向角 z={yaw:.2f},距离{self.now_distance:.2f} temp:{self.temp_distance},俯仰角:{pitch:.2f}')


    def timer_callback(self):
        try:
            self.uart_send()
        except Exception as e:
            self.get_logger().info(f'错误:{e}')
        # self.get_logger().info(f'运行成功！')


def main(args=None):
    rclpy.init(args=args)

    cmd_vel_subscriber = CmdVelSubscriber()

    try:
        rclpy.spin(cmd_vel_subscriber)
    except KeyboardInterrupt:
        pass


    cmd_vel_subscriber.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()