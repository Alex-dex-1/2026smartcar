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

    sum_gz = 0.0

    # Keep the car completely still during calibration.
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
                        (erry))
    uart_tran.write(packet)
master_ready=0
dat=0
master_rx_buf = bytearray()
def read_data():
    global master_ready,dat,master_rx_buf
    while uart_tran.any():
        master_rx_buf += uart_tran.read(1)
        while len(master_rx_buf) >= 6:
            if master_rx_buf[0] == 0xAB and master_rx_buf[1] == 0x56:
                try:
                    master_ready,dat= struct.unpack('<hh', master_rx_buf[2:6])
                except:
                    pass
                master_rx_buf = master_rx_buf[6:]
            else:
                master_rx_buf.pop(0)

uart6 = UART(7)
uart6.init(115200)
cx = 0
area = 0
state = 99
openart_state = state
rx_buf = bytearray()
def read_openart():
    global cx, area, openart_state, rx_buf
    while uart6.any():
        rx_buf += uart6.read(1)
        while len(rx_buf) >= 8:
            if rx_buf[0] == 0xAA and rx_buf[1] == 0x55:
                packet = rx_buf[:8]
                try:
                    openart_state, cx, area = struct.unpack('<hhh', packet[2:8])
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
# ====== 需要外部变量 ======
# encl_data, encr_data 需要你主循环更新

move_active = False
last_l = 0
last_r = 0
move_distance = 0.0

WHEEL_K = 0.01679   # 37.4mm轮径 + 7 count/圈

def move_forward_distance(target_distance, encl_data, encr_data):
    global move_active, last_l, last_r, move_distance

    SPEED = -25
    STOP_ERR = 0.2   # 2cm

    # 初始化
    if not move_active:
        move_active = True
        last_l = encl_data
        last_r = encr_data
        move_distance = 0

    # 编码器增量
    dl = encl_data - last_l
    dr = encr_data - last_r

    last_l = encl_data
    last_r = encr_data

    # 距离（平均轮）
    delta = (dl - dr) * 0.5 * WHEEL_K
    move_distance += delta

    error = target_distance - move_distance

    # 到达
    if move_distance <= target_distance:
        move_active = False
        return 0, 0, 0, True

    # P控制（前进）
    vy = SPEED
    vx = 0
    w = yaw_lock(0)   # 保持直行（如果没有yaw_lock可改0）

    # 限幅
    vy = max(-30, min(30, vy))

    return vx, vy, w, False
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

# 
# orbit_mode = False
# orbit_start_yaw = 0
# aligned = False
# 
# def angle_diff(a, b):
# 
#     d = a - b
# 
#     while d > 180:
#         d -= 360
# 
#     while d < -180:
#         d += 360
# 
#     return d
# 
# 
# def follow_object(cx, area, xyaw):
#     global last_cx, last_area
#     global orbit_mode, orbit_start_yaw
#     global yaw, aligned
#     KP_X = 0.35
#     KD_X = 2
#     KP_Y = 0.015
#     KD_Y = 2
#     OFFSET = -30
#     if not orbit_mode:
#         if abs(cx) < 8 and abs(area) < 120 and area != 0:
#             aligned = True
#         if aligned:
#             orbit_mode = True
#             orbit_start_yaw = yaw
#     else:
#         if abs(angle_diff(yaw, orbit_start_yaw)) > abs(xyaw):
#             orbit_mode = False
#             aligned = False
#     dcx = cx - last_cx
#     last_cx = cx
#     darea = area - last_area
#     last_area = area
#     if orbit_mode:
#         vx = KP_X * (cx - OFFSET) + KD_X * dcx
#     else:
#         vx = KP_X * cx + KD_X * dcx
#     vy = KP_Y * area + KD_Y * darea
#     if not orbit_mode:
#         if abs(cx) < 15:
#             vx = 0
#     if  abs(area) < 120:
#         vy = 0
#     if orbit_mode:
#         w = yaw_lock(xyaw)
#     else:
#         w = yaw_lock(0)
#     return vx, vy, w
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
    err = normalize_angle(true_yaw - yaw)
    derr = (err - last_yaw_err) / 0.01
    w = kp * err + kd * derr
    last_yaw_err = err
    return w

STATE_FOLLOW_FAST = 101
STATE_FOLLOW_SLOW = 100
STATE_HANDOFF = 2
STATE_SIDE_MOVE = 6
STATE_START = 99
STATE_RELEASE = 98

STATE2_TRANSPORT_MS = 7000
STATE2_START_TIMEOUT_MS = 1200
STATE2_VX = 0
STATE2_VY = -15
STATE2_YAW = 0

slave_ready = 0
readsign = 1
count = 0
sign = 1
state_enter_ms = 0
state2_enter_ms = 0
state2_transport_start_ms = 0
state2_started = False
state2_done = False
state2_last_encoder_tick = -1


def reset_motion_control():
    global last_angle_err, last_angle_speed_error, last_yaw_err
    left_pid.reset()
    right_pid.reset()
    back_pid.reset()
    last_angle_err = 0
    last_angle_speed_error = 0
    last_yaw_err = 0


def stop_motion():
    car_posture(0, 0, 0)
    motor_output()


def reset_state2():
    global count, sign, state2_started, state2_done, state2_last_encoder_tick
    global state2_enter_ms, state2_transport_start_ms, master_ready, dat, readsign, master_rx_buf
    count = 0
    sign = 1
    state2_started = False
    state2_done = False
    state2_last_encoder_tick = ticker_count
    state2_enter_ms = time.ticks_ms()
    state2_transport_start_ms = 0
    master_ready = 0
    dat = 0
    readsign = 0
    master_rx_buf = bytearray()


def on_state_enter(new_state):
    reset_motion_control()
    if new_state == STATE_HANDOFF:
        reset_state2()


def set_state(new_state):
    global state, state_enter_ms
    if new_state == state:
        return
    state = new_state
    state_enter_ms = time.ticks_ms()
    on_state_enter(new_state)


def state2_locked():
    if state != STATE_HANDOFF:
        return False
    if state2_done:
        return False
    return True


def apply_openart_state():
    global readsign
    if state2_locked():
        readsign = 0
        return
    readsign = 1
    if state == STATE_HANDOFF and state2_done and openart_state == STATE_HANDOFF:
        set_state(STATE_RELEASE)
        return
    set_state(openart_state)


def handle_state2():
    global state2_started, state2_done, readsign, state2_transport_start_ms

    if state2_done:
        readsign = 1
        uart_send(0, 0)
        stop_motion()
        return

    readsign = 0
    uart_send(1, 0)

    if not state2_started:
        if master_ready == 0 or time.ticks_diff(time.ticks_ms(), state2_enter_ms) >= STATE2_START_TIMEOUT_MS:
            state2_started = True
            state2_transport_start_ms = time.ticks_ms()
            reset_motion_control()
        else:
            stop_motion()
            return

    if time.ticks_diff(time.ticks_ms(), state2_transport_start_ms) >= STATE2_TRANSPORT_MS:
        state2_done = True
        readsign = 1
        uart_send(0, 0)
        stop_motion()
        return

    car_posture(STATE2_VX, STATE2_VY, yaw_lock(STATE2_YAW))
    motor_output()


def run_current_state():
    if state == STATE_FOLLOW_FAST:
        vx, vy, w = follow_object(cx, area, 0)
        car_posture(vx, vy, w)
        motor_output()
    elif state == STATE_FOLLOW_SLOW:
        vx, vy, w = follow_object(cx, area, 0)
        car_posture(vx * 0.5, vy * 0.5, w * 0.1)
        motor_output()
    elif state == STATE_HANDOFF:
        handle_state2()
    elif state == STATE_SIDE_MOVE:
        vx, vy, w = 30, 0, yaw_lock(0)
        car_posture(vx, vy, w)
        motor_output()
    elif state == STATE_START:
        vx, vy, w = 15, 15, yaw_lock(0)
        car_posture(vx, vy, w)
        motor_output()
    elif state == STATE_RELEASE:
        uart_send(0, 0)
        vx, vy, w = 0, 15, yaw_lock(0)
        car_posture(vx, vy, w)
        motor_output()
    else:
        stop_motion()


def service_encoder_tick():
    global encoder_flag, encl_data, encr_data, encb_data
    if not encoder_flag:
        return
    led.toggle()
    encl_data = encoder_l.get()
    encr_data = encoder_r.get()
    encb_data = encoder_b.get()
    encoder_flag = False
    if ticker_count % 3 == 0:
        print(encl_data,",",encr_data,",",encb_data,",",state,",",openart_state,",",master_ready,",",state2_started,",",state2_done)
calibrate_gyro()
state_enter_ms = time.ticks_ms()
print("system start")
while True:
    update_imu()
    get_yaw()
    read_data()
    read_openart()
    service_encoder_tick()
    apply_openart_state()
    run_current_state()
    if switch2.value() != state2:
        stop_motion()
        print("Test program stop.")
        break
    gc.collect()
# ===================== 主循环 =====================
slave_ready=0#双车通信等待条件
readsign=1
count=0
sign=1
while False:
    update_imu()
    get_yaw()
    #read_data()
#     lpwm = left_pid.compute(encl_data,15)
#     rpwm = right_pid.compute(encr_data,20)
#     bpwm = back_pid.compute(encb_data,10)
#     lpwm = max(-8000,min(8000,lpwm))
#     rpwm = max(-8000,min(8000,rpwm))
#     bpwm = max(-8000,min(8000,bpwm))
#     motor_b.duty(bpwm)
#     motor_r.duty(rpwm)
#     motor_l.duty(lpwm)
     # ===== 串口接收（非阻塞）=====
    #read_openart()
    if readsign==1:
        read_openart()
    # ===== 状态控制 =====
    if state == 101 :
        vx, vy, w = follow_object(cx, area,0)
        #vx, vy, w = orbit_follow_object(cx, area)
        car_posture(vx, vy, w)
        motor_output()
    elif state == 100 :
        vx, vy, w = follow_object(cx, area,0)
        car_posture(vx*0.5, vy*0.5, w*0.1)
        motor_output()
    elif state == 2:
#          vx, vy, w = 0,10,yaw_lock(-90)
#          car_posture(vx, vy, w)
#          motor_output()
#         uart_send(1,0)
        uart_send(1,0)
        readsign=0
        if master_ready==0:
            if sign == 1 :
                car_posture(0, -15, yaw_lock(0))
                motor_output()
            else:
                readsign=1
            step=(encl_data-encr_data)/10
            count+=step
            if count < -10000:
                sign = 0
    elif state == 6:
        vx, vy, w = 30, 0, yaw_lock(0)
        car_posture(vx, vy, w)
        motor_output()
        #time.sleep(500) 
    elif state==99:
        vx, vy, w = 15, 15, yaw_lock(0)
        car_posture(vx, vy, w)
        motor_output()
#         lpwm = left_pid.compute(encl_data,15)
#         rpwm = right_pid.compute(encr_data,15)
#         bpwm = back_pid.compute(encb_data,15)
#         motor_b.duty(bpwm)
#         motor_r.duty(rpwm)
#         motor_l.duty(lpwm)
    elif state==98:
        uart_send(0,0)
        vx, vy, w = 0, 15, yaw_lock(0)
        car_posture(vx, vy, w)
        motor_output()
    else:
        vx, vy, w = 0, 0, 0
        car_posture(vx, vy, w)
        motor_output()
    if encoder_flag:
        led.toggle()
        encl_data = encoder_l.get()
        encr_data = encoder_r.get()
        encb_data = encoder_b.get()
        encoder_flag = False
        if ticker_count%3==0:
            read_data()
            
#             print(back_pid.integral,",",encl_data,",",encr_data,",",encb_data)
            #print(yaw)
#         wireless.send_str("Data:{:<f},{:<f},{:<f},{:<f}\n".format(state,cx,area,yaw))
            print(encl_data,",",encr_data,",",encb_data,",",count,",",readsign)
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
