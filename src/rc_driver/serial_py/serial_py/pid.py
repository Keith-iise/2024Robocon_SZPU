#!/usr/bin/env python3
class PidTypeDef:
    def __init__(self):
        self.mode = 0
        self.Kp = 0.0
        self.Ki = 0.0
        self.Kd = 0.0
        self.max_out = 0.0
        self.max_iout = 0.0
        self.set = 0.0
        self.fdb = 0.0
        self.out = 0.0
        self.Pout = 0.0
        self.Iout = 0.0
        self.Dout = 0.0
        self.Dbuf = [0.0, 0.0, 0.0]  # 0:最新, 1:上一次, 2:上上次
        self.error = [0.0, 0.0, 0.0]  # 0:最新, 1:上一次, 2:上上次

def limit_max(input_val, max_val):
    if input_val > max_val:
        return max_val
    elif input_val < -max_val:
        return -max_val
    return input_val

class PIDController:
    def __init__(self, mode, PID_params, max_out, max_iout):
        self.pid = PidTypeDef()
        self.pid.mode = mode
        self.pid.Kp, self.pid.Ki, self.pid.Kd = PID_params
        self.pid.max_out = max_out
        self.pid.max_iout = max_iout
        self.reset()

    def reset(self):
        """重置所有状态"""
        self.pid.error = [0.0, 0.0, 0.0]
        self.pid.Dbuf = [0.0, 0.0, 0.0]
        self.pid.out = 0.0
        self.pid.Pout = 0.0
        self.pid.Iout = 0.0
        self.pid.Dout = 0.0
        self.pid.fdb = 0.0
        self.pid.set = 0.0

    def calculate(self, ref, set_val):
        """计算PID输出"""
        # 更新误差历史
        self.pid.error[2] = self.pid.error[1]
        self.pid.error[1] = self.pid.error[0]
        self.pid.set = set_val
        self.pid.fdb = ref
        self.pid.error[0] = set_val - ref

        if self.pid.mode == 0:  # PID_POSITION
            # 位置式PID计算
            self.pid.Pout = self.pid.Kp * self.pid.error[0]

            # 积分项累加并限幅
            self.pid.Iout += self.pid.Ki * self.pid.error[0]
            self.pid.Iout = limit_max(self.pid.Iout, self.pid.max_iout)

            # 微分项计算
            self.pid.Dbuf[2] = self.pid.Dbuf[1]
            self.pid.Dbuf[1] = self.pid.Dbuf[0]
            self.pid.Dbuf[0] = self.pid.error[0] - self.pid.error[1]
            self.pid.Dout = self.pid.Kd * self.pid.Dbuf[0]

            # 合成输出并限幅
            self.pid.out = self.pid.Pout + self.pid.Iout + self.pid.Dout
            self.pid.out = limit_max(self.pid.out, self.pid.max_out)

        elif self.pid.mode == 1:  # PID_DELTA
            # 增量式PID计算
            delta_error = self.pid.error[0] - self.pid.error[1]
            self.pid.Pout = self.pid.Kp * delta_error
            self.pid.Iout = self.pid.Ki * self.pid.error[0]

            # 二阶微分计算
            self.pid.Dbuf[2] = self.pid.Dbuf[1]
            self.pid.Dbuf[1] = self.pid.Dbuf[0]
            self.pid.Dbuf[0] = self.pid.error[0] - 2 * self.pid.error[1] + self.pid.error[2]
            self.pid.Dout = self.pid.Kd * self.pid.Dbuf[0]

            # 增量输出
            self.pid.out += self.pid.Pout + self.pid.Iout + self.pid.Dout
            self.pid.out = limit_max(self.pid.out, self.pid.max_out)

        return self.pid.out

# 示例用法
if __name__ == "__main__":
    # 初始化PID参数：Kp=1.0, Ki=0.5, Kd=0.2，输出限幅±100，积分限幅±50
    pid = PIDController(
        mode=0,  # 位置式PID
        PID_params=[1.0, 0.5, 0.2],
        max_out=100.0,
        max_iout=50.0
    )

    # 模拟控制循环
    target = 50.0
    feedback = 0.0
    for _ in range(100):
        #                       当前值           目标值
        output = pid.calculate(ref=feedback, set_val=target)
        # 这里应添加被控对象的模拟逻辑，例如：
        feedback += output * 0.1  # 简单积分过程
        print(f"Output: {output:.2f}, Feedback: {feedback:.2f}")
