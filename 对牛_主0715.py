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
gz = 0.0
gyro_z_zero = 0.0
gz_filtered = 0.0
GYRO_SCALE = 16.4          # Datasheet +/-2000dps (LSB per deg/s)
GYRO_TRIM = 1.20           # Calibration trim: real_deg / measured_deg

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

    SETTLE = 200            # Discard first N samples (sensor settling)
    SAMPLES = 2000          # Total samples for averaging
    VAR_THRESHOLD = 0.5     # Max raw-ADC variance to confirm stationary

    # --- Settling phase ---
    for i in range(SETTLE):
        _ = imu_data[5]
        time.sleep_ms(5)

    # Collect mean and variance without storing every sample on the heap.
    sum_raw = 0
    sum_sq = 0
    for i in range(SAMPLES):
        raw = imu_data[5]
        sum_raw += raw
        sum_sq += raw * raw
        time.sleep_ms(5)

    mean_raw = sum_raw / SAMPLES
    variance = sum_sq / SAMPLES - mean_raw * mean_raw
    if variance < 0:
        variance = 0

    if variance > VAR_THRESHOLD:
        print("WARNING: Gyro variance={:.2f} > {:.2f}. Car may not be stationary!"
              .format(variance, VAR_THRESHOLD))

    gyro_z_zero = mean_raw / GYRO_SCALE * GYRO_TRIM
    gz_filtered = 0.0
    yaw = 0.0
    last_time = time.ticks_ms()

    print("Gyro calib: zero={:.3f} dps, var={:.2f}, trim={:.2f}"
          .format(gyro_z_zero, variance, GYRO_TRIM))

def update_imu():
    global gz_filtered

    raw_gz = imu_data[5] / GYRO_SCALE * GYRO_TRIM - gyro_z_zero

    if abs(raw_gz) < GYRO_DEAD_ZONE:
        raw_gz = 0.0

    gz_filtered = GYRO_LPF * gz_filtered + (1.0 - GYRO_LPF) * raw_gz

def get_yaw():
    global yaw, gz, last_time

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
    def reset(self):
        self.integral = 0
        self.pre_error = 0
left_pid  = PIDController(8,0.8,5,15000)
right_pid = PIDController(8,0.8,5,15000)
back_pid  = PIDController(8,0.5,5,15000)
# ===================== 电机 =====================
motor_l = MOTOR_CONTROLLER(MOTOR_CONTROLLER.PWM_C28_DIR_C29,13000,duty=0,invert=False)
motor_r = MOTOR_CONTROLLER(MOTOR_CONTROLLER.PWM_C30_DIR_C31,13000,duty=0,invert= False)
motor_b = MOTOR_CONTROLLER(MOTOR_CONTROLLER.PWM_D4_DIR_D5,13000,duty=0,invert=True)

#这一步，分别给三个电机正的占空比，看看是否正转
encoder_l = encoder("D13","D14")#方向正确
encoder_r = encoder("C0","C1",1)#方向正确
encoder_b = encoder("C2","C3",1)#方向正确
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
    lpwm = max(-10000,min(10000,lpwm))
    rpwm = max(-10000,min(10000,rpwm))
    bpwm = max(-10000,min(10000,bpwm))
    motor_l.duty(lpwm)
    motor_r.duty(rpwm)
    motor_b.duty(bpwm)
# ===================== UART =====================
# uart_tran=UART(2)
# uart_tran.init(460800)
# errx=0
# erry=0
# slave_ready=0
# dat=0
# _tran_buf = bytearray(32)
# def uart_send(errx,erry):
    
# wireless=WIRELESS_UART(460800)
# wireless.info()
# time.sleep_ms(500)
# #
# WIFI_SPI.help()
# wifi = WIFI_SPI("天才的iphone16pro","11111114",WIFI_SPI.TCP_CONNECT,"172.20.10.1","8086")
uart_tran=UART(2)
uart_tran.init(460800, timeout=0)

TX_PERIOD_MS = 50
UART_PARSE_LIMIT = 32
_tx_buf = bytearray(4)
_tx_last_ms = None

def uart_send(ready):
    global _tx_last_ms
    now = time.ticks_ms()
    if _tx_last_ms is not None and time.ticks_diff(now, _tx_last_ms) < TX_PERIOD_MS:
        return
    _tx_last_ms = now
    ready = ready & 0xFFFF
    _tx_buf[0] = 0xAB
    _tx_buf[1] = 0x56
    _tx_buf[2] = ready & 0xFF
    _tx_buf[3] = ready >> 8
    uart_tran.write(_tx_buf)
slave_ready = 0

# Reusable byte and frame buffers prevent heap allocation in the UART loop.
_tran_byte = bytearray(1)
_tran_buf = bytearray(4)
_tran_pos = 0

def read_data():
    global slave_ready, _tran_pos
    frame_received = False
    parsed = 0
    while uart_tran.any() and parsed < UART_PARSE_LIMIT:
        count = uart_tran.readinto(_tran_byte)
        if count is None or count <= 0:
            return frame_received
        parsed += 1

        value = _tran_byte[0]
        if _tran_pos == 0:
            if value == 0xAB:
                _tran_buf[0] = value
                _tran_pos = 1
        elif _tran_pos == 1:
            if value == 0x56:
                _tran_buf[1] = value
                _tran_pos = 2
            elif value != 0xAB:
                _tran_pos = 0
        else:
            _tran_buf[_tran_pos] = value
            _tran_pos += 1
            if _tran_pos == 4:
                raw = _tran_buf[2] | (_tran_buf[3] << 8)
                slave_ready = raw - 65536 if raw >= 32768 else raw
                _tran_pos = 0
                frame_received = True
    return frame_received

uart6 = UART(7)
uart6.init(115200)
cx = 0
area = 0
state = 0

_openart_byte = bytearray(1)
_openart_buf = bytearray(8)
_openart_pos = 0

def read_openart():
    global cx, area, state, _openart_pos
    parsed = 0
    while uart6.any() and parsed < UART_PARSE_LIMIT:
        count = uart6.readinto(_openart_byte)
        if count is None or count <= 0:
            return
        parsed += 1

        value = _openart_byte[0]
        if _openart_pos == 0:
            if value == 0xAA:
                _openart_buf[0] = value
                _openart_pos = 1
        elif _openart_pos == 1:
            if value == 0x55:
                _openart_buf[1] = value
                _openart_pos = 2
            elif value != 0xAA:
                _openart_pos = 0
        else:
            _openart_buf[_openart_pos] = value
            _openart_pos += 1
            if _openart_pos == 8:
                raw = _openart_buf[2] | (_openart_buf[3] << 8)
                state = raw - 65536 if raw >= 32768 else raw
                raw = _openart_buf[4] | (_openart_buf[5] << 8)
                cx = raw - 65536 if raw >= 32768 else raw
                raw = _openart_buf[6] | (_openart_buf[7] << 8)
                area = raw - 65536 if raw >= 32768 else raw
                _openart_pos = 0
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
count=0
gc_cycle = 0
GC_PERIOD = 100
while True:
    update_imu()
    get_yaw()

    if encoder_flag:
        led.toggle()
        encl_data = encoder_l.get()
        encr_data = encoder_r.get()
        encb_data = encoder_b.get()
        encoder_flag = False

        read_data()
        read_openart()

        # ===== 状态控制 =====
        if state == 101:
            slave_ready = 0
            vx, vy, w = follow_object(cx, area, -150)
            car_posture(vx, vy, w * 0.2)
            motor_output()
        elif state == 100:
            slave_ready = 0
            vx, vy, w = follow_object(cx, area, -150)
            car_posture(vx * 0.5, vy * 0.5, w * 0.1)
            motor_output()
        elif state == 102:
            slave_ready = 0
            vx, vy, w = follow_object(cx, area, -150)
            car_posture(vx * 0.5, vy * 0.5, w * 0.1)
            motor_output()
        elif state == 2:
            uart_send(1)
            if slave_ready == 1:
                vx, vy, w = 0, 25, yaw_lock(-150)
                car_posture(vx, vy, w)
                motor_output()
            else:
                vx, vy, w = 0, 0, yaw_lock(-150)
                car_posture(vx, vy, w)
                motor_output()
        elif state == 3:
            slave_ready = 0
            vx, vy, w = 0, 0, yaw_lock(0)
            car_posture(vx, vy, w)
            motor_output()
        elif state == 6:
            slave_ready = 0
            vx, vy, w = 20, 0, yaw_lock(-80)
            car_posture(vx, vy, w)
            motor_output()
        elif state == 7:
            vx, vy, w = 0, 20, yaw_lock(-80)
            car_posture(vx, vy, w)
            motor_output()
        elif state == 9:
            vx, vy, w = -15, 0, yaw_lock(-80)
            car_posture(vx, vy, w)
            motor_output()
        elif state == 99:
            master_ready = 0
            count += encl_data / 10
            if count > 5000:
                vx, vy, w = 15, 0, yaw_lock(0)
                car_posture(vx, vy, w)
                motor_output()
            else:
                vx, vy, w = 0, 15, yaw_lock(0)
                car_posture(vx, vy, w)
                motor_output()
        elif state == 98:
            slave_ready = 0
            vx, vy, w = 0, 15, yaw_lock(0)
            car_posture(vx, vy, w)
            motor_output()
        else:
            slave_ready = 0
            vx, vy, w = 0, 0, yaw_lock(0)
            car_posture(vx, vy, w)
            motor_output()

        # print(encl_data, ",", encr_data, ",", encb_data, ",", int(yaw))
        gc_cycle += 1
        if gc_cycle >= GC_PERIOD:
            gc.collect()
            gc_cycle = 0

    if switch2.value() != state2:
        print("Test program stop.")
        break
#==============================================================================================================
