from machine import *
from smartcar import *
from seekfree import *
from display import *
import gc
import struct
import math
import time
# ===================== LED =====================
led = Pin('C4', Pin.OUT, value=True)
switch2 = Pin('D9' , Pin.IN , pull = Pin.PULL_UP_47K, value = True)
state2  = switch2.value()
# cs = Pin('B29' , Pin.OUT, pull=Pin.PULL_UP_47K, value=1)
# cs.high()
# cs.low()
# rst = Pin('B31', Pin.OUT, pull=Pin.PULL_UP_47K, value=1)
# dc  = Pin('B5' , Pin.OUT, pull=Pin.PULL_UP_47K, value=1)
# blk = Pin('C21', Pin.OUT, pull=Pin.PULL_UP_47K, value=1)
# drv = LCD_Drv(SPI_INDEX=2, BAUDRATE=60000000, DC_PIN=dc, RST_PIN=rst, LCD_TYPE=LCD_Drv.LCD200_TYPE)
# lcd = LCD(drv)
# lcd.color(0xFFFF, 0x0000)
# # mode 接口设置屏幕显示模式 [0:竖屏,1:横屏,2:竖屏180旋转,3:横屏180旋转]
# lcd.mode(2)
# lcd.clear(0x0000)
# wifi=WIFI_SPI("out of action","ljq920qaz",WIFI_SPI.TCP_CONNECT,"192.168.140.98","8086")
# wifi.info()
# time.sleep_ms(100)
# ===================== IMU =====================
imu = IMU660RX()
imu_data = imu.get()
imu_ticker = ticker(0)
imu_ticker.capture_list(imu)
imu_ticker.start(5)
yaw = 0.0
gz = 0.0
gyro_z_zero = 0.0
gz_filtered = 0.0
GYRO_SCALE = 16.4

last_time = 0

GYRO_DEAD_ZONE = 0.35     # Static noise dead zone, tune 0.2-0.8
GYRO_LPF = 0.75           # Larger = smoother but slower
MAX_DT = 0.05             # Limit abnormal loop interval


def normalize_angle(angle):
    angle = angle % 360
    if angle > 180:
        angle -= 360
    return angle


def calibrate_gyro():
    global gyro_z_zero, gz_filtered, yaw, last_time

    samples = []
    discard = 100   # 丢弃前100个样本（IMU刚上电不稳定）
    # Keep the car completely still during calibration.
    for i in range(2000 + discard):
        raw = imu_data[5]
        if i >= discard:
            samples.append(raw)
        time.sleep_ms(5)

    # 剔除两端10%的离群值，取中间平均
    samples.sort()
    trim = len(samples) // 10
    trimmed = samples[trim:-trim]
    gyro_z_zero = sum(trimmed) / len(trimmed) / GYRO_SCALE

    gz_filtered = 0.0
    yaw = 0.0
    last_time = time.ticks_ms()


def update_imu():
    global gz_filtered, gyro_z_zero

    raw_gz = imu_data[5] / GYRO_SCALE - gyro_z_zero

    # 死区内的静态漂移跟踪：车旋转静止时，极缓慢修正零偏
    if abs(raw_gz) < GYRO_DEAD_ZONE:
        raw_gz = 0.0
        # 用当前原始读数（去零偏前）和当前零偏的残差，缓慢拉近
        current_raw = imu_data[5] / GYRO_SCALE
        gyro_z_zero += 0.001 * (current_raw - gyro_z_zero)

    gz_filtered = GYRO_LPF * gz_filtered + (1.0 - GYRO_LPF) * raw_gz


last_dt = 0.01  # 默认值，每圈由get_yaw更新

def get_yaw():
    global yaw, gz, last_time, last_dt

    now = time.ticks_ms()

    if last_time == 0:
        last_time = now
        return yaw

    dt = time.ticks_diff(now, last_time) / 1000.0
    last_time = now

    if dt <= 0:
        return yaw

    if dt > MAX_DT:
        dt = MAX_DT

    last_dt = dt
    gz = gz_filtered
    yaw += gz * dt
    yaw = normalize_angle(yaw)

    return yaw
# ===================== PID =====================
class PIDController:
    def __init__(self, kp, ki, kd, integral_max):
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.integral_max = integral_max
        self.integral = 0
        self.pre_error = 0
    def compute(self, current, target):
        error = target - current
        self.integral += error
        if self.integral > self.integral_max:
            self.integral = self.integral_max
        if self.integral < -self.integral_max:
            self.integral = -self.integral_max
        derivative = error - self.pre_error
        self.pre_error = error
        return self.kp*error + self.ki*self.integral + self.kd*derivative
left_pid  = PIDController(40,0.8,5,7000)
right_pid = PIDController(40,0.8,5,7000)
back_pid  = PIDController(40,0.8,5,7000)
# ===================== 位置环PID（外环） =====================
pos_x_pid   = PIDController(0.3, 0.01, 0.5, 500)   # 水平位置 → vx
pos_y_pid   = PIDController(0.25, 0.01, 0.5, 500)  # 距离     → vy
pos_ang_pid = PIDController(0.8, 0.02, 0.3, 300)   # 角度     → w
# ===================== 电机 =====================
motor_l = MOTOR_CONTROLLER(MOTOR_CONTROLLER.PWM_C28_DIR_C29,13000,duty=0,invert=True     )
motor_r = MOTOR_CONTROLLER(MOTOR_CONTROLLER.PWM_D4_DIR_D5,13000,duty=0,invert= False  )
motor_b = MOTOR_CONTROLLER(MOTOR_CONTROLLER.PWM_C30_DIR_C31,13000,duty=0,invert=False  )

#这一步，分别给三个电机正的占空比，看看是否正转
encoder_l = encoder("D13","D14")#方向正确
encoder_r = encoder("C0","C1",1)#方向正确
encoder_b = encoder("C2","C3",1)#方向正确
# ===================== 编码器10ms =====================
encl_data = 0
encr_data = 0
encb_data = 0
encoder_flag = False
ticker_count=0
def encoder_handler(time):
    global encoder_flag,ticker_count
    encoder_flag = True
    ticker_count = (ticker_count + 1) if (ticker_count < 801) else (1)
pit = ticker(2)
pit.capture_list(encoder_l,encoder_r,encoder_b)
pit.callback(encoder_handler)
pit.start(10)
# ===================== 三轮运动学 =====================
speed_left = 0
speed_right = 0
speed_back = 0
def car_posture(vx,vy,w):#顺时针旋转为三轮的正向
    global speed_left,speed_right,speed_back
    speed_left  = (1/3)*vx + (math.sqrt(3)/3)*vy + (1/3)*w
    speed_right = (1/3)*vx - (math.sqrt(3)/3)*vy + (1/3)*w
    speed_back  = (1/3)*w  - (2/3)*vx
# ===================== 姿态控制 =====================
last_angle_err = 0
def angle_control(target,current,kp,kd):
    global last_angle_err
    err = target-current
    if err>180:
        err -=360
    if err<-180:
        err +=360
    out = kp*err + kd*(err-last_angle_err)
    last_angle_err = err
    return out
last_angle_speed_error = 0
def angle_speed(target,current,kp,kd):
    global last_angle_speed_error
    err = target-current
    out = kp*err + kd*(err-last_angle_speed_error)
    last_angle_speed_error = err
    return out
# ===================== 全向控制 =====================
def all_round_control(move_speed,move_angle,goal_angle):
    vx = move_speed*math.sin(math.radians(move_angle))
    vy = move_speed*math.cos(math.radians(move_angle))
    w = angle_control(goal_angle,yaw,10,2)*3 + angle_speed(0,gz_filtered,3,2)
    car_posture(vx,vy,w)
# ===================== 电机输出 =====================
def motor_output():
    lpwm = left_pid.compute(encl_data,speed_left)
    rpwm = right_pid.compute(encr_data,speed_right)
    bpwm = back_pid.compute(encb_data,speed_back)
    lpwm = max(-8000,min(8000,lpwm))
    rpwm = max(-8000,min(8000,rpwm))
    bpwm = max(-8000,min(8000,bpwm))
    motor_l.duty(lpwm)
    motor_r.duty(rpwm)
    motor_b.duty(bpwm)
# ===================== UART =====================
# wireless=WIRELESS_UART(460800)
# wireless.info()
# time.sleep_ms(500)
# #

uart_tran=UART(2)
uart_tran.init(460800)
errx=0
def uart_send(errx,erry):
    packet = struct.pack("<BBhh",
                         0xAB,
                         0x56,
                        (errx),
                        (errx))
    uart_tran.write(packet)
master_ready=0
dat=0
angle=0
rx_tran_buf = bytearray()
def read_data():
    global angle, dat, rx_tran_buf
    while uart_tran.any():
        rx_tran_buf += uart_tran.read(1)
        while len(rx_tran_buf) >= 6:
            if rx_tran_buf[0] == 0xAB and rx_tran_buf[1] == 0x56:
                angle, dat = struct.unpack('<hh', rx_tran_buf[2:6])
                rx_tran_buf = rx_tran_buf[6:]
            else:
                rx_tran_buf.pop(0)

uart6 = UART(7)
uart6.init(115200)
cx = 0
cy=0
ag=0
area = 0
state = 0
rx_buf = bytearray()
# def read_openart():
#     global cx, area, state, rx_buf
#     while uart6.any():
#         rx_buf += uart6.read(1)
#         while len(rx_buf) >= 8:
#             if rx_buf[0] == 0xAA and rx_buf[1] == 0x55:
#                 packet = rx_buf[:8]
#                 try:
#                     state, cx, area = struct.unpack('<hhh', packet[2:8])
#                 except:
#                     pass
#                 rx_buf = rx_buf[8:]
#             else:
#                 rx_buf.pop(0)
def read_openart():
    global ag, cy, cx, rx_buf
    while uart6.any():
        rx_buf += uart6.read(1)
        while len(rx_buf) >= 8:
            if rx_buf[0] == 0xAA and rx_buf[1] == 0x55:
                packet = rx_buf[:8]
                try:
                    ag, cy, cx = struct.unpack('<hhh', packet[2:8])
                except:
                    pass
                rx_buf = rx_buf[8:]
            else:
                rx_buf.pop(0)
# ===================== 视觉控制 =====================
target_area_bear= 6000#6000小熊
target_area_red=1000
target_area_green=1000
target_area_blue=1000
target_area_type=0
last_cx = 0
last_area = 0
tyaw=0
# 
orbit_mode = False
center_mode = False
orbit_start_yaw = 0
aligned = False

def follow_object(cx, area, xyaw):
    global last_cx, last_area

    KP_X = 0.15
    KD_X = 1.2
    KP_Y = 0.02
    KD_Y = 0.6

    CX_DEAD = 5
    AREA_DEAD = 120
    MAX_VX = 25
    MAX_VY = 25

    dcx = cx - last_cx
    last_cx = cx
    vx = KP_X * cx + KD_X * dcx

    darea = area - last_area
    last_area = area
    vy = KP_Y * area + KD_Y * darea

    if abs(cx) < CX_DEAD:
        vx = 0

    if abs(area) < AREA_DEAD:
        vy = 0

    # Target is not centered: approach slower, but do not fully stop.
    if abs(cx) > 25:
        vy *= 0.35

    vx = max(-MAX_VX, min(MAX_VX, vx))
    vy = max(-MAX_VY, min(MAX_VY, vy))

    w = yaw_lock(xyaw)
    return vx, vy, w

cx_filtered = 0
area_filtered = 0
cx_pred=0
def vision_filter(cx, area):
    global cx_filtered, area_filtered,cx_pred
    # 低通滤波
    cx_filtered = 0.6 * cx + 0.4 * cx_filtered
    area_filtered = 0.7 * area + 0.3 * area_filtered
    # 简单预测，提前补偿
    dx = cx - cx_filtered
    cx_pred = cx_filtered + dx * 0.8
    return cx_pred, area_filtered
target_yaw=0
last_yaw_err = 0
true_yaw=0
def yaw_lock(target_yaw):

    global yaw, last_yaw_err, true_yaw, last_dt
    true_yaw = target_yaw
    kp = 1.35
    kd = 6

    # 先算误差并归一化
    err = true_yaw - yaw
    if err > 180:
        err -= 360
    if err < -180:
        err += 360

    # 用真实的dt算微分（避免dt=0除零）
    safe_dt = last_dt if last_dt > 0.001 else 0.01
    derr = (err - last_yaw_err) / safe_dt
    last_yaw_err = err

    w = kp * err + kd * derr
    return w

IMG_WIDTH = 320
# PID参数
CX_KP = 0.8
DIST_KP = 0.5
ANGLE_KP = 1.5
def follow_light_board(left_x,left_y,right_x,right_y,
                       target_distance):
    center_x = (left_x + right_x) / 2
    center_y = (left_y + right_y) / 2
    # 水平误差
    cx_error = center_x - IMG_WIDTH/2
    light_distance = math.sqrt(
        (right_x-left_x)**2 +
        (right_y-left_y)**2
    )
    distance_error = target_distance - light_distance
    
    angle = math.atan2(
    left_y-right_y,
    right_x-left_x)
    # 左右移动
    vx = CX_KP * cx_error
    # 前后距离
    vy = DIST_KP * distance_error
    # 旋转
    w = angle * ANGLE_KP
    vx = max(-30,min(30,vx))
    vy = max(-30,min(30,vy))
    w  = max(-30,min(30,w))
    return vx,vy,w
last_cx_ff = 0
last_cy_ff = 0
FF_X = 0.6   # 水平前馈系数
FF_Y = 0.5   # 距离前馈系数

def infrared_follow(cx, cy, angle):
    """
    位置环（外环）：红外灯板跟随
    cx    — 水平位置误差（像素）
    cy    — 距离误差（像素）
    angle — 角度误差（度）
    返回 vx, vy, w — 目标速度指令，送入速度环
    """
    global last_cx_ff, last_cy_ff

    # 位置PID计算，目标值=0（理想状态：居中、正确距离、正确角度）
    pid_vx = -pos_x_pid.compute(0, cx)      # 水平偏移 → 横向速度
    pid_vy = -pos_y_pid.compute(0, cy)      # 距离误差 → 前后速度
    target_w  = -pos_ang_pid.compute(0, angle) # 角度误差 → 旋转速度

    # 前馈：误差变化率 → 预测目标移动速度
    vx_ff = FF_X * (cx - last_cx_ff)
    vy_ff = FF_Y * (cy - last_cy_ff)
    last_cx_ff = cx
    last_cy_ff = cy

    # PID + 前馈
    target_vx = pid_vx + vx_ff
    target_vy = pid_vy + vy_ff

    # 限幅
    target_vx = max(-30, min(30, target_vx))
    target_vy = max(-30, min(30, target_vy))
    target_w  = max(-30, min(30, target_w))

    return target_vx, target_vy, target_w
calibrate_gyro()
print("system start")
# ===================== 主循环 =====================
slave_ready=0#双车通信等待条件
readsign=1
count = 0
count2=0
state2_init = False
#副车
while True:
    # ===== 传感器：有数据就更新，不限频率 =====
    update_imu()
    get_yaw()
    read_openart()
    read_data()

    # ===== 控制：统一100Hz，与编码器同频 =====
    if encoder_flag:
        led.toggle()
        encl_data = encoder_l.get()
        encr_data = encoder_r.get()
        encb_data = encoder_b.get()
        encoder_flag = False

        # 外环 位置环：红外跟随 → 目标速度
        vx, vy, w = infrared_follow(cx, cy, ag)
        # 运动学分解 + 角度锁
        car_posture(vx, vy, yaw_lock(angle))
        # 内环 速度环 + PWM
        motor_output()
        if ticker_count%3==0:
            pass
            #wifi.send_str("Data:{:<f},{:<f},{:<f},{:<f}\n".format(state,cx,area,yaw))   
            print(back_pid.integral,",",encl_data,",",encr_data,",",encb_data)
            #print(yaw)
#         wireless.send_str("Data:{:<f},{:<f},{:<f},{:<f}\n".format(state,cx,area,yaw))
    if switch2.value() != state2:
        print("Test program stop.")
        break
    gc.collect()