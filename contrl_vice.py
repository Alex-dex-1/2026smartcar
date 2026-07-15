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

GYRO_DEAD_ZONE = 0.35
GYRO_LPF = 0.75
MAX_DT = 0.05


def normalize_angle(angle):
    angle = angle % 360
    if angle > 180:
        angle -= 360
    return angle


def calibrate_gyro():
    global gyro_z_zero, gz_filtered, yaw, last_time

    sum_gz = 0.0

    for i in range(1500):
        sum_gz += imu_data[5]
        time.sleep_ms(5)

    gyro_z_zero = sum_gz / 1500 / GYRO_SCALE
    gz_filtered = 0.0
    yaw = 0.0
    last_time = time.ticks_ms()


def update_imu():
    global gz_filtered

    raw_gz = imu_data[5] / GYRO_SCALE - gyro_z_zero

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
left_pid  = PIDController(40,0.8,5,7000)
right_pid = PIDController(40,0.8,5,7000)
back_pid  = PIDController(40,0.8,5,7000)
# ===================== 电机 =====================
motor_l = MOTOR_CONTROLLER(MOTOR_CONTROLLER.PWM_C28_DIR_C29,13000,duty=0,invert=True)
motor_r = MOTOR_CONTROLLER(MOTOR_CONTROLLER.PWM_D4_DIR_D5,13000,duty=0,invert=False)
motor_b = MOTOR_CONTROLLER(MOTOR_CONTROLLER.PWM_C30_DIR_C31,13000,duty=0,invert=True)

encoder_l = encoder("D13","D14")
encoder_r = encoder("C0","C1",1)
encoder_b = encoder("C2","C3",1)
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
def car_posture(vx,vy,w):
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
# ===================== UART 双车通信 =====================
uart_tran=UART(2)
uart_tran.init(460800)
errx=0
erry=0
master_confirm=0   # 主车发来的确认标志（read_data 解析出来存在这里）
dat=0

def uart_send(errx,erry):
    packet = struct.pack("<BBhh",
                         0xAB,
                         0x56,
                        (errx),
                        (erry))
    uart_tran.write(packet)

# 双车通信预分配缓冲
_tran_buf = bytearray(16)
_tran_w = 0

def read_data():
    global master_confirm, dat, _tran_w
    n = uart_tran.any()
    if n == 0:
        return

    space = len(_tran_buf) - _tran_w
    chunk = uart_tran.read(min(n, space))
    if chunk is None:
        return
    for b in chunk:
        _tran_buf[_tran_w] = b
        _tran_w += 1

    pos = 0
    while pos + 5 < _tran_w:
        if _tran_buf[pos] == 0xAB and _tran_buf[pos + 1] == 0x56:
            raw = _tran_buf[pos + 2] | (_tran_buf[pos + 3] << 8)
            master_confirm = raw - 0x10000 if raw >= 0x8000 else raw
            raw = _tran_buf[pos + 4] | (_tran_buf[pos + 5] << 8)
            dat            = raw - 0x10000 if raw >= 0x8000 else raw
            pos += 6
            break
        pos += 1

    if pos > 0 and pos < _tran_w:
        for i in range(pos, _tran_w):
            _tran_buf[i - pos] = _tran_buf[i]
        _tran_w -= pos
    elif pos >= _tran_w:
        _tran_w = 0
    if _tran_w >= len(_tran_buf):
        _tran_w = 0
# ===================== 摄像头 UART =====================
uart6 = UART(7)
uart6.init(115200)
cx = 0
area = 0
state = 0
_openart_buf = bytearray(16)
_openart_w = 0

def read_openart():
    global cx, area, state, _openart_w

    n = uart6.any()
    if n == 0:
        return

    space = len(_openart_buf) - _openart_w
    chunk = uart6.read(min(n, space))
    if chunk is None:
        return
    for b in chunk:
        _openart_buf[_openart_w] = b
        _openart_w += 1

    pos = 0
    while pos + 7 < _openart_w:
        if _openart_buf[pos] == 0xAA and _openart_buf[pos + 1] == 0x55:
            raw = _openart_buf[pos + 2] | (_openart_buf[pos + 3] << 8)
            state = raw - 0x10000 if raw >= 0x8000 else raw
            raw = _openart_buf[pos + 4] | (_openart_buf[pos + 5] << 8)
            cx    = raw - 0x10000 if raw >= 0x8000 else raw
            raw = _openart_buf[pos + 6] | (_openart_buf[pos + 7] << 8)
            area  = raw - 0x10000 if raw >= 0x8000 else raw
            pos += 8
        else:
            pos += 1

    if pos > 0 and pos < _openart_w:
        for i in range(pos, _openart_w):
            _openart_buf[i - pos] = _openart_buf[i]
        _openart_w -= pos
    elif pos >= _openart_w:
        _openart_w = 0
    if _openart_w >= len(_openart_buf):
        _openart_w = 0
# ===================== 视觉控制（和主车相同）=====================
target_area_bear= 6000
target_area_red=1000
target_area_green=1000
target_area_blue=1000
target_area_type=0
last_cx = 0
last_area = 0
tyaw=0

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

    KP_X = 0.15
    KD_X = 1.2
    KP_Y = 0.02
    KD_Y = 0.6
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

    if not orbit_mode and not center_mode:
        if abs(cx) < 15:
            vx = 0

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
    cx_filtered = 0.6 * cx + 0.4 * cx_filtered
    area_filtered = 0.7 * area + 0.3 * area_filtered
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
    derr = (err - last_yaw_err) / 0.01
    last_yaw_err = err
    return kp * err + kd * derr
calibrate_gyro()
last_time = time.ticks_ms()
print("vice system start")
handshake_done = False  # 双车握手完成标志

# ===================== 主循环 =====================
count=0
while True:
    update_imu()
    get_yaw()
    read_openart()
    if state != 2:
        handshake_done = False
    # ===== 状态控制 =====
    if state == 101:
        vx, vy, w = follow_object(cx, area,0)
        car_posture(vx, vy, w)
        motor_output()
    elif state == 100:
        vx, vy, w = follow_object(cx, area,0)
        car_posture(vx, vy, w)
        motor_output()
    elif state==102:
        vx, vy, w = follow_object(cx, area,0)
        car_posture(vx, vy, w)
        motor_output()
    # ★★★ 从车 state==2：和主车逻辑相反 ★★★
    elif state == 2:
        # ---- 从车发给主车："我准备好了" ----
        if not handshake_done:
            uart_send(1, 0)   # 每轮发 ready 信号，直到主车回复

        # ---- 读取主车的确认 ----
        read_data()

        if not handshake_done and master_confirm == 1:
            # 收到主车确认 → 标记完成
            handshake_done = True
            master_confirm = 0

        if handshake_done:
            # ★ 收到主车标志后才走（速度你自己调）
            vx, vy, w = 0, 25, yaw_lock(-150)
        else:
            # 还在等主车确认，原地待命
            vx, vy, w = 0, 0, yaw_lock(-150)

        car_posture(vx, vy, w)
        motor_output()
    elif state == 3:
        vx, vy, w = 0, 0, yaw_lock(0)
        car_posture(vx, vy, w)
        motor_output()
    elif state==6:
        vx, vy, w = 20, 0, yaw_lock(-80)
        car_posture(vx, vy, w)
        motor_output()
    elif state==7:
        vx, vy, w = 0,20, yaw_lock(-80)
        car_posture(vx, vy, w)
        motor_output()
    elif state==9:
        vx, vy, w = -15,0, yaw_lock(-80)
        car_posture(vx, vy, w)
        motor_output()
    elif state==99:
        count+=encl_data/10
        if count>5000:
            vx, vy, w = 15, 0, yaw_lock(0)
            car_posture(vx, vy, w)
            motor_output()
        else:
            vx, vy, w = 0, 15, yaw_lock(0)
            car_posture(vx, vy, w)
            motor_output()
    elif (state==98):
        vx, vy, w = 0, 15, yaw_lock(0)
        car_posture(vx, vy, w)
        motor_output()
    else:
        vx, vy, w = 0, 0, yaw_lock(0)
        car_posture(vx, vy, w)
        motor_output()

    if encoder_flag:
        led.toggle()
        encl_data = encoder_l.get()
        encr_data = encoder_r.get()
        encb_data = encoder_b.get()
        encoder_flag = False

    if switch2.value() != state2:
        print("Test program stop.")
        break

    gc.collect()
