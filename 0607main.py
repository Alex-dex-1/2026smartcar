from smartcar import *
from seekfree import *
from display import *
from machine import *
import gc
import struct
import math
import time
# ===================== LED =====================
led = Pin('C4', Pin.OUT, value=True)
switch2 = Pin('D9' , Pin.IN , pull = Pin.PULL_UP_47K, value = True)
state2  = switch2.value()
#===========================WIFI SPI====================
# WIFI_SPI.help()
# time.sleep_ms(500)
# wifi = WIFI_SPI("out of action", "ljq920qaz", WIFI_SPI.TCP_CONNECT, "192.168.140.98", "8086")
# wifi.info()
# time.sleep_ms(500)
# data_wave = [0,0,0,0,0,0,0,0]
#========================================================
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
# ===================== IMU =====================
imu = IMU660RX()
imu_data = imu.get()
imu_ticker = ticker(0)
imu_ticker.capture_list(imu)
imu_ticker.start(5)
yaw = 0.0
gz=0
gyro_z_zero = 0.0
gz_filtered = 0.0
GYRO_SCALE = 16.4
def calibrate_gyro():
    global gyro_z_zero
    sum_gz = 0
    for i in range(1000):
        sum_gz += imu_data[5]
        time.sleep_ms(5)
    gyro_z_zero = sum_gz / 1000 / GYRO_SCALE
def update_imu():
    global gz_filtered
    raw = imu_data[5] / GYRO_SCALE - gyro_z_zero
    gz_filtered = 0.6 * raw + 0.4 * gz_filtered
last_time=0
def get_yaw():
    global yaw, gz, last_time
    now = time.ticks_ms()
    dt = (time.ticks_diff(now, last_time)) / 1000.0
    last_time = now
    gz = imu_data[5] / 16.4 - gyro_z_zero
    if abs(gz) < 0.1:
        gz = 0
    yaw += gz * dt
    return yaw
def normalize_angle(angle):
    angle = angle % 360
    if angle > 180:
        angle -= 360
    return angle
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
left_pid  = PIDController(8,0.8,5,15000)
right_pid = PIDController(8,0.8,5,15000)
back_pid  = PIDController(8,0.5,5,15000)
# ===================== 电机 =====================
motor_l = MOTOR_CONTROLLER(MOTOR_CONTROLLER.PWM_C30_DIR_C31,13000,duty=0,invert=False )
motor_r = MOTOR_CONTROLLER(MOTOR_CONTROLLER.PWM_C28_DIR_C29,13000,duty=0,invert=False)
motor_b = MOTOR_CONTROLLER(MOTOR_CONTROLLER.PWM_D4_DIR_D5 ,13000,duty=0,invert=False  )
#这一步，分别给三个电机正的占空比，看看是否正转
encoder_l = encoder("D13","D14",1)#方向正确
encoder_r = encoder("D15","D16")#方向正确
encoder_b = encoder("C2","C3")#方向正确
# ===================== 编码器10ms =====================
encl_data = 0
encr_data = 0
encb_data = 0
encoder_flag = False
ticker_count=0
def encoder_handler(time):
    global encoder_flag,ticker_count
    encoder_flag = True
    ticker_count = (ticker_count + 1) if (ticker_count < 100) else (1)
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
# WIFI_SPI.help()
# wifi = WIFI_SPI("天才的iphone16pro","11111114",WIFI_SPI.TCP_CONNECT,"172.20.10.1","8086")
uart_tran=UART(2)
uart_tran.init(460800)
errx=0
rx_tran_buf = bytearray()

def uart_send(errx,erry):
    packet = struct.pack("<BBhh",
                         0xAB,
                         0x56,
                        (errx),
                        (erry))
    uart_tran.write(packet)
slave_ready=0
dat=0
def read_data():
    global slave_ready,dat,rx_tran_buf
    while uart_tran.any():
        rx_tran_buf += uart_tran.read(1)
        while len(rx_tran_buf) >= 6:
            if rx_tran_buf[0] == 0xAB and rx_tran_buf[1] == 0x56:
                slave_ready,dat= struct.unpack('<hh', rx_tran_buf[2:6])
                rx_tran_buf = rx_tran_buf[6:]
            else:
                rx_tran_buf.pop(0)

uart6 = UART(5)
uart6.init(115200)
cx = 0
area = 0
state = 99
rx_buf = bytearray()
def read_openart():
    global cx, area, state, rx_buf
    while uart6.any():
        rx_buf += uart6.read(1)
        while len(rx_buf) >= 8:
            if rx_buf[0] == 0xAA and rx_buf[1] == 0x55:
                packet = rx_buf[:8]
                try:
                    state, cx, area = struct.unpack('<hhh', packet[2:8])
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
# orbit_mode = False
# def follow_object(cx, area, xyaw):
#     global last_cx, last_area
#     KP_X = 0.75
#     KD_X = 200
#     KP_Y = 0.02
#     KD_Y = 10   
#     # ===== 左右 PD =====
#     dcx = cx - last_cx
#     last_cx = cx
#     vx = KP_X * cx + KD_X * dcx
#     # ===== 前后 PD =====
#     darea = area - last_area
#     last_area = area
#     vy = KP_Y * area + KD_Y * darea
#     # ===== 死区 =====
#     if abs(cx) < 4:
#         vx = 0
#     else: vy=0
#     if abs(area) < 70:
#         vy = 0    
#     w = yaw_lock(0)    
#     return vx, vy, w
#========================================================
# orbit_mode = False
# orbit_start_yaw = 0
# def follow_object(cx, area, xyaw):
#     global last_cx, last_area
#     global orbit_mode, orbit_start_yaw, yaw
#     KP_X = 0.75
#     KD_X = 100
#     KP_Y = 0.015
#     KD_Y = 10
#     OFFSET = -60 
#     # ===== 进入绕行条件 =====
#     if not orbit_mode:
#         if abs(cx) <35 and abs(area) < 700 and area !=0:
#             orbit_mode = True
#             orbit_start_yaw = yaw
#     else:
#         # ===== 退出绕行（转90°）=====
#         if abs(yaw - orbit_start_yaw) > abs(xyaw):
#             orbit_mode = False
#     # ===== D项 =====
#     dcx = cx - last_cx
#     last_cx = cx
#     darea = area - last_area
#     last_area = area
#     # ===== 横向控制 =====
#     if orbit_mode:
#         vx = KP_X * (cx - OFFSET) + KD_X * dcx  
#     else:
#         vx = KP_X * cx + KD_X * dcx              
#     # ===== 前后控制 =====
#     vy = KP_Y * area + KD_Y * darea
#     # ===== 死区 =====
#     if abs(cx) < 5:
#         vx = 0
#     if abs(area) < 120:
#         vy = 0    
#     if orbit_mode:
#         w = yaw_lock(xyaw)
#     else:
#         w = 0
# 
#     return vx, vy, w
# #========================================


orbit_mode = False
orbit_start_yaw = 0
aligned = False

def angle_diff(a, b):

    d = a - b

    while d > 180:
        d -= 360

    while d < -180:
        d += 360

    return d


orbit_mode = False
center_mode = False
orbit_start_yaw = 0
aligned = False

orbit_mode = False
center_mode = False
orbit_start_yaw = 0
aligned = False

def follow_object(cx, area, xyaw):
    global last_cx, last_area
    global orbit_mode, center_mode, orbit_start_yaw
    global yaw, aligned

    KP_X = 0.35
    KD_X = 2
    KP_Y = 0.015
    KD_Y = 2
    OFFSET = -30

    if not orbit_mode and not center_mode:
        if abs(cx) < 15 and abs(area) < 200 and area != 0:
            aligned = True

        if aligned:
            orbit_mode = True
            orbit_start_yaw = yaw

    elif orbit_mode:
        if abs(angle_diff(yaw, orbit_start_yaw)) > abs(xyaw):
            orbit_mode = False
            center_mode = True
            aligned = False

    dcx = cx - last_cx
    last_cx = cx

    darea = area - last_area
    last_area = area

    if orbit_mode:
        vx = KP_X * (cx - OFFSET) + KD_X * dcx
    elif center_mode:
        vx = KP_X * cx + KD_X * dcx
    else:
        vx = KP_X * cx + KD_X * dcx

    vy = KP_Y * area + KD_Y * darea

    # 普通跟随阶段死区
    if not orbit_mode and not center_mode:
        if abs(cx) < 15:
            vx = 0

    # 归中阶段死区更小
    if center_mode:
        if abs(cx) < 4:
            vx = 0

    if abs(area) < 120:
        vy = 0

    if orbit_mode:
        w = yaw_lock(xyaw)
    elif center_mode:
        w = yaw_lock(xyaw)
    else:
        w = yaw_lock(0)

    # 归中完成
    if center_mode:
        if abs(cx) < 4 and abs(area) < 200:
            center_mode = False
            vx = 0
            vy = 0
            w = yaw_lock(xyaw)

    return vx, vy, w
# ===================== 视觉滤波 =====================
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

    global yaw, last_yaw_err,true_yaw
    true_yaw=target_yaw
    kp = 1.35
    kd = 6
    err = true_yaw - yaw
    if err > 180:
        err -= 360
    if err < -180:
        err += 360
    derr = err - last_yaw_err
    last_yaw_err = err
    return kp * err + kd * derr
calibrate_gyro()
last_time = time.ticks_ms()
print("system start")
turn=False 
# ===================== 主循环 =====================
master_ready=0#双车通信等待条件
while True:
    update_imu()
    get_yaw()
    #read_data()
     # ===== 串口接收（非阻塞）=====
    read_openart()
    # ===== 状态控制 =====
#     lpwm = left_pid.compute(encl_data,15)
#     rpwm = right_pid.compute(encr_data,15)
#     bpwm = back_pid.compute(encb_data,15)
#     lpwm = max(-8000,min(8000,lpwm))
#     rpwm = max(-8000,min(8000,rpwm))
#     bpwm = max(-8000,min(8000,bpwm))
#     motor_b.duty(bpwm)
#     motor_r.duty(rpwm)
#     motor_l.duty(lpwm)
    if state == 101:
        vx, vy, w = follow_object(cx, area,-150)
        #vx, vy, w = orbit_follow_object(cx, area)
        car_posture(vx, vy, w*0.2)
        motor_output()
    elif state == 100:
        vx, vy, w = follow_object(cx, area,-150)
        car_posture(vx*0.5, vy*0.5, w*0.1)
        motor_output()
    elif state==102:
        vx, vy, w = follow_object(cx, area,0)
        car_posture(vx*0.5, vy*0.5, w*0.1)
        motor_output()
    elif state == 2:
#          vx, vy, w = 0,10,yaw_lock(-90)
#          car_posture(vx, vy, w)
#          motor_output()
        vx, vy, w = 0, 0, yaw_lock(-150)
        car_posture(vx, vy, w)
        motor_output()
        if slave_ready==1:
            uart_send(1,0)
            vx, vy, w = 0, 25, yaw_lock(-150)
            car_posture(vx, vy, w)
            motor_output()
    elif state == 3:
        vx, vy, w = 0, 0, yaw_lock(0)
        car_posture(vx, vy, w)
        motor_output()
    elif state==6:
        vx, vy, w = -15, 0, yaw_lock(0)
        car_posture(vx, vy, w)
        motor_output()
#         if abs(yaw)<5:
#             turn=True 
    elif state==99:
        vx, vy, w = 13, 13, yaw_lock(0)
        car_posture(vx, vy, w)
        motor_output()
#         lpwm = left_pid.compute(encl_data,15)
#         rpwm = right_pid.compute(encr_data,15)
#         bpwm = back_pid.compute(encb_data,15)
#         motor_b.duty(bpwm)
#         motor_r.duty(rpwm)
#         motor_l.duty(lpwm)
    elif (state==98): 
        vx, vy, w = 0, 15, yaw_lock(0)
        car_posture(vx, vy, w)
        motor_output()
    else:
        vx, vy, w = 0, 0, yaw_lock(0)
        car_posture(vx, vy, w)
        motor_output()
#     
    if encoder_flag:
        led.toggle()
        encl_data = encoder_l.get()
        encr_data = encoder_r.get()
        encb_data = encoder_b.get()
        encoder_flag = False
        if ticker_count%3==0:
            read_data()
#         wireless.send_str("Data:{:<f},{:<f},{:<f},{:<f}\n".format(state,cx,area,yaw))
#         print(encl_data,",",encr_data,",",encb_data)
        #=========识别测试=========
        '''#电机极性测试
        lpwm = left_pid.compute(encl_data,15)
        rpwm = right_pid.compute(encr_data,15)
        bpwm = back_pid.compute(encb_data,15)
        motor_b.duty(bpwm)
        motor_r.duty(rpwm)
        motor_l.duty(lpwm)
        '''
        #屏幕显示
        '''
        lcd.str12(0,0,"{:d}".format(cx),0xF800)
        lcd.str12(0,12,"{:d}".format(encl_data),0xF800)
        lcd.str12(0,24,"{:d}".format(encr_data),0xF800)
        lcd.str12(0,36,"{:d}".format(encb_data),0xF800)
        '''
    #time.sleep_ms(2)
    if switch2.value() != state2:
        print("Test program stop.")
        break
    gc.collect()
#==============================================================================================================
# #==============================================================================================================
# from machine import *
# from smartcar import *
# from seekfree import *
# from display import *
# import gc
# import struct
# import math
# import time
# 
# # ===================== LED & LCD =====================
# led = Pin('C4', Pin.OUT, value=True)
# switch2 = Pin('D9', Pin.IN, pull=Pin.PULL_UP_47K, value=True)
# state2 = switch2.value()
# 
# # ===================== 无线串口 =====================
# wireless = WIRELESS_UART(460800)
# wireless.info()
# time.sleep_ms(500)
# 
# # ===================== IMU =====================
# imu = IMU660RX()
# imu_data = imu.get()
# imu_ticker = ticker(0)
# imu_ticker.capture_list(imu)
# imu_ticker.start(10)
# yaw = 0.0
# gz = 0
# gyro_z_zero = 0.0
# GYRO_SCALE = 16.4
# 
# def calibrate_gyro():
#     global gyro_z_zero
#     sum_gz = 0
#     for i in range(100):
#         sum_gz += imu_data[5]
#         time.sleep_ms(10)
#     gyro_z_zero = sum_gz / 100 / GYRO_SCALE
# 
# last_time = 0
# def get_yaw():
#     global yaw, gz, last_time
#     now = time.ticks_ms()
#     dt = (time.ticks_diff(now, last_time)) / 1000.0
#     last_time = now
#     gz = imu_data[5] / 16.4 - gyro_z_zero
#     if abs(gz) < 0.8:
#         gz = 0
#     yaw += gz * dt
#     return yaw
# 
# def normalize_angle(angle):
#     angle = angle % 360
#     if angle > 180:
#         angle -= 360
#     return angle
# 
# # ===================== PID =====================
# class PIDController:
#     def __init__(self, kp, ki, kd, integral_max):
#         self.kp = kp
#         self.ki = ki
#         self.kd = kd
#         self.integral_max = integral_max
#         self.integral = 0
#         self.pre_error = 0
#     def compute(self, current, target):
#         error = target - current
#         self.integral += error
#         if self.integral > self.integral_max: self.integral = self.integral_max
#         if self.integral < -self.integral_max: self.integral = -self.integral_max
#         derivative = error - self.pre_error
#         self.pre_error = error
#         return self.kp * error + self.ki * self.integral + self.kd * derivative
# 
# # 【减速】编码器PID系数不变，保持对电机响应的控制力
# left_pid  = PIDController(18, 0.5, 8, 15000)
# right_pid = PIDController(18, 0.5, 8, 15000)
# back_pid  = PIDController(18, 0.5, 8, 15000)
# 
# # ===================== 卡尔曼滤波 =====================
# class kalman:
#     def __init__(self, init_x, Q, R):
#         self.x = init_x
#         self.v = 0.0
#         self.p = [[1.0, 0.0], [0.0, 1.0]]
#         self.Q = Q; self.R = R
#         self.last_time = 0; self.last_dt = 0.01
#     def update(self, z, now_ms):
#         if self.last_time == 0: dt = 0.01
#         else:
#             dt = (now_ms - self.last_time) / 1000.0
#             if dt > 0.5: dt = 0.5
#         self.last_time = now_ms
#         x_pred = self.x + self.v * dt
#         v_pred = self.v
#         p00, p01, p10, p11 = self.p[0][0], self.p[0][1], self.p[1][0], self.p[1][1]
#         p00_pre = p00 + dt*(p01+p10) + dt*dt*p11 + self.Q
#         p01_pre = p01 + dt*p11
#         p10_pre = p10 + dt*p11
#         p11_pre = p11 + self.Q
#         if z is not None:
#             K0 = p00_pre/(p00_pre+self.R)
#             K1 = p10_pre/(p00_pre+self.R)
#             self.x = x_pred + K0*(z-x_pred)
#             self.v = v_pred + K1*(z-x_pred)
#             self.p[0][0] = (1-K0)*p00_pre
#             self.p[0][1] = (1-K0)*p01_pre
#             self.p[1][0] = -K1*p00_pre + p10_pre
#             self.p[1][1] = -K1*p01_pre + p11_pre
#         else:
#             self.x = x_pred; self.v = v_pred
#             self.p = [[p00_pre, p01_pre], [p10_pre, p11_pre]]
#     def Kalman_Get(self): return self.x
# 
# # ===================== 电机 =====================
# motor_l = MOTOR_CONTROLLER(MOTOR_CONTROLLER.PWM_C30_DIR_C31, 13000, duty=0, invert=True)
# motor_r = MOTOR_CONTROLLER(MOTOR_CONTROLLER.PWM_C28_DIR_C29, 13000, duty=0, invert=False)
# motor_b = MOTOR_CONTROLLER(MOTOR_CONTROLLER.PWM_D4_DIR_D5, 13000, duty=0, invert=False)
# 
# encoder_l = encoder("D13", "D14")
# encoder_r = encoder("D15", "D16")
# encoder_b = encoder("C2", "C3")
# 
# # ===================== 编码器 =====================
# encl_data = 0; encr_data = 0; encb_data = 0; encoder_flag = False
# def encoder_handler(time):
#     global encoder_flag
#     encoder_flag = True
# pit = ticker(2)
# pit.capture_list(encoder_l, encoder_r, encoder_b)
# pit.callback(encoder_handler)
# pit.start(10)
# 
# # ===================== 运动学 =====================
# speed_left = 0; speed_right = 0; speed_back = 0
# def car_posture(vx, vy, w):
#     global speed_left, speed_right, speed_back
#     speed_left  = (1/3)*vx + (math.sqrt(3)/3)*vy + (1/3)*w
#     speed_right = (1/3)*vx - (math.sqrt(3)/3)*vy + (1/3)*w
#     speed_back  = (1/3)*w  - (2/3)*vx
# 
# def motor_output():
#     lpwm = left_pid.compute(encl_data, speed_left)
#     rpwm = right_pid.compute(encr_data, speed_right)
#     bpwm = back_pid.compute(encb_data, speed_back)
#     motor_l.duty(max(-8000, min(8000, lpwm /2)))
#     motor_r.duty(max(-8000, min(8000, rpwm /2)))
#     motor_b.duty(max(-8000, min(8000, bpwm /2)))
# 
# def motors_stop():
#     motor_l.duty(0); motor_r.duty(0); motor_b.duty(0)
# 
# # ===================== OpenArt =====================
# uart6 = UART(5)
# uart6.init(115200)
# cx = 0; area = 0; openart_state = 99
# kf_cx = kalman(0.0, 10.0, 50.0)
# kf_area = kalman(0.0, 100.0, 500.0)
# cx_smooth = 0.0; area_smooth = 0.0
# 
# def read_openart():
#     global cx, area, openart_state, cx_smooth, area_smooth
#     data = uart6.read(8)
#     if data and len(data) == 8 and data[0] == 0xAA and data[1] == 0x55:
#         openart_state, cx, area = struct.unpack('<hhh', data[2:8])
#         now = time.ticks_ms()
#         kf_cx.update(cx, now)
#         kf_area.update(area, now)
#         cx_smooth = kf_cx.Kalman_Get()
#         area_smooth = kf_area.Kalman_Get()
# 
# # ===================== 视觉跟随 =====================
# # 【减速】跟随PID系数调小，降低视觉跟踪速度
# KP_X = 0.75; KD_X = 200     # 原为 2.5, 500
# KP_Y = 0.02; KD_Y = 10     # 原为 0.08, 25
# last_cx = 0; last_area = 0
# last_yaw_err = 0; _yaw_lock_dt = 0.01
# 
# def yaw_lock(target_yaw):
#     global last_yaw_err, _yaw_lock_dt
#     kp = 1.35; kd = 6
#     err = (target_yaw - yaw) % 360
#     if err > 180: err -= 360
#     w = kp * err + kd * ((err - last_yaw_err) / 0.01)
#     last_yaw_err = err
#     return w
# 
# def follow_object(cx_in, area_in):
#     global last_cx, last_area
#     dcx = cx_in - last_cx; last_cx = cx_in
#     vx = KP_X * cx_in + KD_X * dcx
#     darea = area_in - last_area; last_area = area_in
#     vy = KP_Y * area_in + KD_Y * darea
#     if abs(cx_in) < 10: vx = 0
#     if abs(area_in) < 100: vy = 0
#     return vx, vy, yaw_lock(0)
# 
# # ===================== 主程序 =====================
# calibrate_gyro()
# get_yaw()
# print("Start - Single Car (Slow v2)")
# 
# # ===== 阶段与状态变量 =====
# # 阶段定义:
# #   0 = 视觉跟随（接近目标）
# #   1 = 停顿5s
# #   2 = 绕目标正向旋转90° → 停2s
# #   3 = 向前推 → 检测state=5 → 停1s → 自转180°
# #   4 = 停1s → 直行2s → 回到phase 0
# phase = 0
# rotated = False       # phase 2: 是否已开始旋转
# paused = False        # phase 1: 是否已开始停顿
# pause_start_ms = 0
# follow_start_ms = time.ticks_ms()
# FOLLOW_TIMEOUT = 30000
# 
# # 旋转参数（phase 2）
# # 【减速+反向】旋转速度调慢，方向改为反向90°
# rotate_target_yaw = 0.0
# rotate_start_ms = 0
# rotate_done = False       # 旋转是否已完成（之后进入2秒停顿）
# rotate_done_ms = 0        # 旋转完成时刻
# ROTATE_MAX_MS = 10000     # 旋转超时增加到10秒（速度慢了需要更长时间）
# ROTATE_W = 80             # 【减速】角速度 200 → 120 → 80（用户说还是太快）
# ROTATE_VX = -50           # 【减速】横向速度 -150 → -80 → -50（配合更慢旋转）
# 
# # 向前推参数（phase 3）
# PUSH_VY = 180             # 【减速】推送速度 300 → 180
# push_arrived = False      # 是否已到达目标（openart_state == 5）
# push_stop_ms = 0          # 停车开始时刻
# 
# # 自转180°参数（phase 3→4）
# rotated_180 = False       # 是否已开始自转180°
# rotate_180_target = 0.0   # 180°目标角度
# rotate_180_start = 0      # 180°开始时间
# ROTATE_180_MAX_MS = 10000 # 180°超时
# 
# # phase 4: 停1s→直行2s→回phase0
# phase4_stopped = False    # 是否已完成停车
# phase4_stop_ms = 0        # 停车开始时刻
# phase4_moved = False      # 是否已开始直行
# phase4_move_start_ms = 0  # 直行开始时刻
# PHASE4_VY = 300           # 直行速度（比PUSH_VY快一点）
# 
# def reset_to_phase0():
#     """重置所有状态，回到寻找目标"""
#     global phase, rotated, paused, push_arrived, rotated_180, rotate_done
#     global phase4_stopped, phase4_moved
#     global follow_start_ms, last_yaw_err
#     phase = 0
#     rotated = False
#     paused = False
#     push_arrived = False
#     rotated_180 = False
#     rotate_done = False
#     phase4_stopped = False
#     phase4_moved = False
#     last_yaw_err = 0    # 重置微分项，避免yaw_lock冲击
#     follow_start_ms = time.ticks_ms()
#     print("=== Back to phase 0 ===")
# 
# while True:
#     get_yaw()
# 
#     # 读摄像头
#     if uart6.any():
#         read_openart()
# 
#     # 读编码器
#     if encoder_flag:
#         led.toggle()
#         encl_data = encoder_l.get()
#         encr_data = encoder_r.get()
#         encb_data = encoder_b.get()
#         now_ms = time.ticks_ms()
#         kf_cx.update(None, now_ms)
#         kf_area.update(None, now_ms)
#         encoder_flag = False
# 
#     # ===== 阶段控制 =====
# 
#     # ---------- phase 0: 视觉跟随（减速版） ----------
#     if phase == 0:
#         if openart_state == 1:
#             vx, vy, w = follow_object(cx_smooth, area_smooth)
#             car_posture(vx, vy, w)
#             motor_output()
#             if abs(area_smooth) < 200:
#                 print("Arrived! area_smooth={:<.1f}".format(area_smooth))
#                 phase = 1
#                 paused = False
#                 pause_start_ms = time.ticks_ms()
#             elif time.ticks_diff(time.ticks_ms(), follow_start_ms) > FOLLOW_TIMEOUT:
#                 print("Follow timeout!")
#                 phase = 1
#                 paused = False
#                 pause_start_ms = time.ticks_ms()
#         else:
#             car_posture(0, 0, 0)
#             motor_output()
# 
#     # ---------- phase 1: 停顿5s（原0.5s） ----------
#     elif phase == 1:
#         motors_stop()
#         if not paused:
#             pause_start_ms = time.ticks_ms()
#             paused = True
#         if time.ticks_diff(time.ticks_ms(), pause_start_ms) > 5000:   # 500 → 5000（5秒）
#             phase = 2
# 
#     # ---------- phase 2: 绕目标正向旋转90° → 停2s → 进phase3 ----------
#     elif phase == 2:
#         # 首次进入：开始旋转
#         if not rotated:
#             rotate_target_yaw = normalize_angle(yaw + 90)
#             rotate_start_ms = time.ticks_ms()
#             rotated = True
#             rotate_done = False
#             print("Rotating 90... target_yaw={:<.1f}".format(rotate_target_yaw))
# 
#         if not rotate_done:
#             # ========== 旋转中 ==========
#             err = rotate_target_yaw - yaw
#             err = err % 360
#             if err > 180: err -= 360
# 
#             if abs(err) < 3.0:
#                 motors_stop()
#                 rotate_done = True
#                 rotate_done_ms = time.ticks_ms()
#                 print("Rotate 90 done! Pausing 2s...")
#             elif time.ticks_diff(time.ticks_ms(), rotate_start_ms) > ROTATE_MAX_MS:
#                 motors_stop()
#                 rotate_done = True
#                 rotate_done_ms = time.ticks_ms()
#                 print("Rotate 90 timeout! Pausing 2s...")
#             else:
#                 car_posture(ROTATE_VX, 0, ROTATE_W)
#                 motor_output()
#         else:
#             # ========== 旋转完成，停2秒 ==========
#             if time.ticks_diff(time.ticks_ms(), rotate_done_ms) > 2000:
#                 phase = 3
#                 last_yaw_err = 0
#                 print("Rotate pause done! Enter phase 3.")
#             else:
#                 motors_stop()
# 
#     # ---------- phase 3: 向前推 → 检测state=5 → 停1s→转180°→回phase0 ----------
#     elif phase == 3:
#         # 检测到目标位置 (openart_state == 5)
#         if openart_state == 5 and not push_arrived:
#             motors_stop()
#             push_arrived = True
#             push_stop_ms = time.ticks_ms()
#             print("State=5 detected! Stopping...")
# 
#         if push_arrived:
#             # ---------- 停车中 ----------
#             if not rotated_180:
#                 if time.ticks_diff(time.ticks_ms(), push_stop_ms) > 1000:
#                     rotate_180_target = normalize_angle(yaw + 180)
#                     rotate_180_start = time.ticks_ms()
#                     rotated_180 = True
#                     print("Rotating 180... target={:<.1f}".format(rotate_180_target))
#                 else:
#                     motors_stop()
#             else:
#                 # ---------- 自转180° ----------
#                 err_180 = normalize_angle(rotate_180_target - yaw)
#                 if abs(err_180) < 3.0:
#                     motors_stop()
#                     phase = 4
#                     phase4_stopped = False  # 进入 phase 4 的停车子阶段
#                     print("Rotate 180 done! Enter phase 4.")
#                 elif time.ticks_diff(time.ticks_ms(), rotate_180_start) > ROTATE_180_MAX_MS:
#                     motors_stop()
#                     phase = 4
#                     phase4_stopped = False
#                     print("Rotate 180 timeout! Enter phase 4.")
#                 else:
#                     car_posture(0, 0, ROTATE_W)
#                     motor_output()
#         else:
#             # ---------- 向前推（减速版） ----------
#             car_posture(0, PUSH_VY, yaw_lock(0))
#             motor_output()
# 
#     # ---------- phase 4: 停1s → 直行2s → 回到 phase 0 ----------
#     elif phase == 4:
#         if not phase4_stopped:
#             # ========== 停1秒 ==========
#             motors_stop()
#             phase4_stop_ms = time.ticks_ms()
#             phase4_stopped = True
#             print("Phase 4: pause 1s...")
# 
#         if not phase4_moved:
#             if time.ticks_diff(time.ticks_ms(), phase4_stop_ms) > 1000:
#                 # 停够1秒，开始直行
#                 phase4_move_start_ms = time.ticks_ms()
#                 phase4_moved = True
#                 print("Phase 4: moving forward 2s...")
#             else:
#                 motors_stop()   # 还在停车中
#         else:
#             # ========== 直行2秒 ==========
#             if time.ticks_diff(time.ticks_ms(), phase4_move_start_ms) > 2000:
#                 # 直行完成，回到 phase 0 寻找目标
#                 reset_to_phase0()
#             else:
#                 car_posture(0, PHASE4_VY, yaw_lock(0))
#                 motor_output()
# 
#     # ===== 无线调试 =====
#     wireless.send_str("Data:{:<f},{:<f},{:<f},{:<f},{:<f}\n".format(openart_state, phase, cx_smooth, area_smooth, yaw))
# 
#     # 退出
#     if switch2.value() != state2:
#         motors_stop()
#         break
#     gc.collect()

