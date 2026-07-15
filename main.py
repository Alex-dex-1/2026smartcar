import sensor, image, time
from machine import UART
import math, struct
import pyb

# ================= 摄像头 =================
sensor.reset()
sensor.set_pixformat(sensor.RGB565)
sensor.set_framesize(sensor.QVGA)
sensor.skip_frames(time=2000)

sensor.set_auto_gain(False)
sensor.set_auto_whitebal(False)

uart = UART(2, 115200)
clock = time.clock()

# ================= 状态 =================
SEARCH_OBJECT = 1
SEARCH_LINE   = 2
FOLLOW_LINE   = 3
#UNFIND        = 4
#DAOCHE        = 5
TURNING       =6
mode = SEARCH_OBJECT
FIND_CUBE=100
FIND_BOOL=101
state=FIND_BOOL
# ================= 阈值 =================
green_threshold = (56, 100, -90, -22, -20, 95)
yellow_threshold = (41, 100, -55, 24, 9, 81)
threshold_rad_cube=(0, 86, 11, 94, -21, 127)
boolaim_area = 4700
cubeaim_area=10000
# ================= 全局变量 =================
current_line = None
send_count = 0
stable_count = 0
last_mode = -1
turning_start_time=0
WAIT_TIME_MS=4000
SEND_INTERVAL_MS = 500
next_send_time = time.ticks_ms()   # 记录下次发送时刻

# ================= 串口发送（统一协议） =================
def send_packet(mode, data1, data2):
    global send_count, last_mode

    send_count += 1

    # ⭐ 降频 + 状态变化立即发
    if send_count % 3 != 0 and mode == last_mode:
        return

    last_mode = mode

    # int16协议
    packet = struct.pack("<BBhhh", 0xAA, 0x55,
                         int(mode),
                         int(data1),
                         int(data2))

    uart.write(packet)

# ================= 工具函数 =================
def line_to_theta_and_rho(line):
    if line.rho() < 0:
        if line.theta() < 90:
            return (math.sin(math.radians(line.theta())),
                    math.cos(math.radians(line.theta() + 180)) * -line.rho())
        else:
            return (math.sin(math.radians(line.theta() - 180)),
                    math.cos(math.radians(line.theta() + 180)) * -line.rho())
    else:
        if line.theta() < 90:
            if line.theta() < 45:
                return (math.sin(math.radians(180 - line.theta())),
                        math.cos(math.radians(line.theta())) * line.rho())
            else:
                return (math.sin(math.radians(line.theta() - 180)),
                        math.cos(math.radians(line.theta())) * line.rho())
        else:
            return (math.sin(math.radians(180 - line.theta())),
                    math.cos(math.radians(line.theta())) * line.rho())

def line_error(line, img):
    t, r = line_to_theta_and_rho(line)
    return int(t * 100), int(r - (img.width() // 2))

# ================= 找目标 =================
def search_object(img):
    global mode, stable_count

    if state==FIND_CUBE:
        first_rad_blob = None
        max_pixels = 0
        rad_cubes=[]
        rad_cubes=img.find_blobs([threshold_rad_cube],merge=True)
        if rad_cubes:
            for blob in rad_cubes:
                # 计算长宽比（宽/高）
                w = blob.w()
                h = blob.h()
                if h == 0:
                    continue
                ratio = w / h
                # 立方体投影：近乎正方形，可根据实际调整范围
                if 0.7 < ratio < 1.3:
                    # 如果你希望只保留最大的那个立方体
                    if blob.pixels() > max_pixels:
                        max_pixels = blob.pixels()
                        first_rad_blob = blob
        if first_rad_blob:
            img.draw_rectangle(first_rad_blob.rect(), color=(0,255,0),thickness=3)
            img.draw_circle(first_rad_blob.cx(),first_rad_blob.cy(),5,color=(0,0,255),fill=True)
            rad_cube1_s=rad_cubes[0].pixels()
            print(f"目标面积为：{rad_cube1_s}")
            cube_cx = first_rad_blob.cx()
            cube_area = first_rad_blob.pixels()

            cube_error_x = cube_cx - img.width()//2
            cubearea_error = cubeaim_area - cube_area

            img.draw_rectangle(first_rad_blob.rect(), color=(255,0,0))
            img.draw_cross(cube_cx, first_rad_blob.cy(), color=(255,0,0))

            send_packet(FIND_CUBE, cube_error_x, cubearea_error)
            print("目标:", cube_error_x, cubearea_error)

            if abs(cubearea_error) < 300:
                stable_count += 1
                if stable_count > 20:
                    mode = SEARCH_LINE
                    send_packet(mode,0,0)
                    stable_count = 0
                    print("→ SEARCH_LINE")
            else:
                stable_count = 0
        else:
            #print("未找到沙包！！！")
            send_packet(99,0,0)


    if state==FIND_BOOL:
        first_bool_blob=None
        max_pixels=0

        bools = img.find_blobs([green_threshold],
                             pixels_threshold=30,
                           area_threshold=30,
                           merge=True)
        if bools:
            for blob in bools:
                ratio = blob.w() / blob.h()
                if 0.6 < ratio < 1.4:
                    if blob.pixels() > max_pixels:
                        max_pixels = blob.pixels()
                        first_bool_blob = blob

        if first_bool_blob:
            bool_cx = first_bool_blob.cx()
            bool_area = first_bool_blob.pixels()

            bool_error_x = bool_cx - img.width()//2
            bool_area_error = boolaim_area - bool_area

            img.draw_rectangle(first_bool_blob.rect(), color=(255,0,0))
            img.draw_cross(bool_cx, first_bool_blob.cy(), color=(255,0,0))

            send_packet(FIND_BOOL, bool_error_x, bool_area_error)

            print("目标:",bool_error_x,bool_area_error)

            # ⭐ 防抖进入下一状态
            if abs(bool_area_error) < 200:
                stable_count += 1
                if stable_count > 20:
                    mode = SEARCH_LINE
                    send_packet(mode,0,0)
                    stable_count = 0
                    print("→ SEARCH_LINE")
            else:
                stable_count = 0

        else:
            send_packet(99, 0, 0)
            #print("没找到物体")

# ================= 找线 =================
def search_line(img):
    global mode, current_line

    lines = img.find_line_segments(
        roi=(img.width()//5*4, 0, img.width(), img.height())
    )

    if lines:
        current_line = lines[0]
        img.draw_line(current_line.line(), color=(0,255,255))
        mode = FOLLOW_LINE
        print("→ FOLLOW_LINE")
        send_packet(mode, 0, 0)
    else:
        current_line = None
        send_packet(mode, 0, 0)
# =================找线1==================
#使用固定二值化遍历找线
def fit_line_alternative(points: List[Edge]) -> LineEquation:
    """
    另一种形式的直线拟合：x = k*y + b
    这有时更适合图像坐标系
    Args:
        points: 边缘点列表
    Returns:
        LineEquation: 拟合的直线方程
    """
    valid_points = [p for p in points if p.flag]
    n = len(valid_points)
    if n < 2:
        return LineEquation(0, 0, 0)
    # 计算x = k*y + b
    sum_x = 0.0
    sum_y = 0.0
    sum_xy = 0.0
    sum_yy = 0.0
    for point in valid_points:
        x = float(point.col)
        y = float(point.row)
        sum_x += x
        sum_y += y
        sum_xy += x * y
        sum_yy += y * y
    denominator = n * sum_yy - sum_y * sum_y
    if abs(denominator) < 1e-6:
        # 水平线
        line = LineEquation(0, sum_x / n, 0)
    else:
        k = (n * sum_xy - sum_x * sum_y) / denominator
        b = (sum_x - k * sum_y) / n
        line = LineEquation(k, b, 0)
    # 计算误差
    error = 0.0
    for point in valid_points:
        x = float(point.col)
        y = float(point.row)
        x_pred = line.slope * y + line.intercept
        error += (x - x_pred) * (x - x_pred)
    line.error = math.sqrt(error / n) if n > 0 else 0.0
    return line

def search_line1(img):
    height=img_two.height()
    width=img_two.width()
    h_half=height//2
    w_half=width//2
    border=[]
    img_two=img.binary([yellow_threshold])
    for y in (height//2):#一行一行扫
        for x in (width//2):
            pixel=img_two.get_pixel(x+w_half,y)#从中间往右侧开始扫
            next_pixel=img_two.get_pixel(x+w_half+1,y)
            gap_pixel=img_two.get_pixel(x+w_half+5,y)#threshold=6线的宽度
            if pixel==255 and gap_pixel==255:
                append.border((x+w_half,y))
                img.draw_circle((x+w_half,y,1),color=(255,0,0),fill=True)
                break
    if len(border)>150:
        avg = sum(item[0] for item in border) / len(border)
        print("线x位置的平均值：", avg)
        mode = FOLLOW_LINE
        print("→ FOLLOW_LINE")
        send_packet(mode, 0, 0)

#===================找线2===============
def search_line2(img):
    # 初始条件
    global mode,turning_start_time
    yellow_threshold = (41, 100, -55, 24, 9, 81)
    directions=[
        (1,0),(1,-1),(0,-1),
        (-1,-1),(-1,0),(-1,1),
        (0,1),(1,1)
    ]
    width = 320
    height = 240

    clock.tick()
    #start_time = pyb.millis()  # 开始记录时间

    border_line = []  # 存放边界点
    found_start = False
    current_point = (0, 0)

    # 阈值分割
    img_binary = img.binary([yellow_threshold])

    #current_time = pyb.millis()
    #elapsed_seconds = (current_time - start_time) / 1000.0
    #print(f"阈值处理耗时: {elapsed_seconds:.2f} 秒")

    # 1. 寻找起始点
    for x in range(160):
        located = 319 - x  # 从右向左扫描
        start_pixel = img_binary.get_pixel(located,239 )
        if start_pixel == (255,255,255):
            current_point = (located, 239)
            print(f"找到起始点: ({located}, 239)")
            img.draw_circle((located, 239, 1), color=(255, 0, 0), fill=True)
            border_line.append(current_point)
            found_start = True
            break

    if not found_start:
        print("未找到起始点")
        send_packet(mode, 0, 0)  # 发送未找到信号
        return [], 0, False  # 返回失败状态

    # 2. 八邻域追踪（持续追踪直到找不到下一个点）
    x, y = current_point
    max_iterations = 200  # 限制最大迭代次数

    for iteration in range(max_iterations):
        found_next = False

        for dx, dy in directions:
            nx = x + dx
            ny = y + dy

            # 检查是否在图像范围内（右下角区域）
            if width//3 <= nx < width and height//2 <= ny < height:
                if img_binary.get_pixel(nx, ny) == (255,255,255):  # 找到下一个点
                    current_point = (nx, ny)
                    img.draw_circle((nx, ny, 1), color=(255, 0, 0), fill=True)
                    border_line.append(current_point)
                    x, y = nx, ny  # 更新当前点
                    found_next = True
                    break

        if not found_next:
            print(f"第{iteration}次迭代后找不到下一个点，结束追踪")
            break

    # 3. 计算统计信息
    sum_point = len(border_line)
    print(f"找到{sum_point}个边界点")

    avg_x = 0
    state_changed = False

    if sum_point > 0:
        x_coords = [point[0] for point in border_line]
        avg_x = sum(x_coords) / len(x_coords)
        print(f"边界点x坐标平均值: {avg_x:.2f}")
        if mode==SEARCH_LINE:
            # 4. 根据点数判断状态
            if 90 < sum_point < 150 and avg_x > 190:
                    mode = FOLLOW_LINE  # 3
                    print("→ FOLLOW_LINE")
                    send_packet(mode, sum_point,avg_x )
                    #print("检测到竖线，改变状态")
                    state_changed = True
            else:
                send_packet(mode,sum_point,avg_x)
        '''
        elif mode==FOLLINE:
            if sum_point > 160 and avg_x>250 :
                mode = TURNING  # 6
                print("Start_TURNING")
                send_packet(mode, 0, 0)
                #print("检测到横线，改变状态")
                state_changed = True
            else:
                send_packet(mode,sum_point,avg_x)
            '''
    else:
        #print("未找到任何边界点")
        send_packet(mode, 0, 0)  # 发送未找到信号

#=================找线3========================
#===============判定横线========================
def search_line3(img):
    # 初始条件
    global mode, turning_start_time
    yellow_threshold = (41, 100, -55, 24, 9, 81)
    # 八邻域方向：从下开始顺时针 (下、左下、左、左上、上、右上、右、右下)
    directions = [
        (0, 1), (-1, 1), (-1, 0), (-1, -1),  # 下, 左下, 左, 左上
        (0, -1), (1, -1), (1, 0), (1, 1)     # 上, 右上, 右, 右下
    ]

    width = 320
    height = 240

    clock.tick()
    start_time = pyb.millis()

    border_line = []
    found_start = False
    current_point = (0, 0)

    # 阈值分割
    img_binary = img.binary([yellow_threshold])

    #current_time = pyb.millis()
    #elapsed_seconds = (current_time - start_time) / 1000.0
    #print(f"阈值处理耗时: {elapsed_seconds:.2f} 秒")

    # 1. 寻找起始点 —— 右下角区域
    for y in range(160):
        located = 240 - y  # 从右向左扫描
        start_pixel = img_binary.get_pixel(319,located)
        if start_pixel == (255,255,255):
            current_point = (319,located)
            #print(f"找到起始点: (319,{located})")
            img.draw_circle((319,located, 1), color=(255, 0, 0), fill=True)
            border_line.append(current_point)
            found_start = True
            break

    if not found_start:
        print("未找到起始点")
        send_packet(mode, 0, 0)
        return [], 0, False

    # 2. 八邻域追踪（从下顺时针搜索）
    x, y = current_point
    max_iterations = 170

    for iteration in range(max_iterations):
        found_next = False

        for dx, dy in directions:           # 使用新的顺序
            nx = x + dx
            ny = y + dy

            if width // 2 <= nx < width and height//3*2 <= ny < height:
                if img_binary.get_pixel(nx, ny) == (255, 255, 255):
                    current_point = (nx, ny)
                    img.draw_circle((nx, ny, 1), color=(255, 0, 0), fill=True)
                    border_line.append(current_point)
                    x, y = nx, ny
                    found_next = True
                    break

        if not found_next:
            #print(f"第{iteration}次迭代后找不到下一个点，结束追踪")
            break

    # 3. 计算统计信息
    sum_point = len(border_line)
    print(f"找到{sum_point}个边界点")

    avg_y = 0
    state_changed = False

    if sum_point > 0:
        y_coords = [point[1] for point in border_line]
        avg_y = sum(y_coords) / len(y_coords)
        print(f"边界点Y坐标平均值: {avg_y:.2f}")
        if mode==SEARCH_LINE:
            if 130< sum_point and avg_y >180:
                    #print("检测到横线，开始倒车")
                    mode=FOLLOW_LINE
                    print("→ FOLLOW_LINE")
                    send_packet(mode,sum_point,avg_y)
                    state_changed = True
            else:
                    send_packet(mode,sum_point,avg_y)
    else:

        send_packet(mode, 0, 0)

    return border_line, sum_point, state_changed

# ================= 巡线 =================
def follow_line(img):
    global mode, current_line

    if current_line:
        img.draw_line(current_line.line(), color=(0,0,255))

        x, r_error = line_error(current_line, img)

        print("角度:", x, "偏移:", r_error)

        # ⭐ 正常发 FOLLOW_LINE 数据（不再乱发5）
        send_packet(mode, x, r_error)

    else:
        print("丢线 → SEARCH_LINE")
        mode = SEARCH_LINE

# ================= 主循环 =================
while True:
    clock.tick()
    img = sensor.snapshot()
    #current_time = pyb.millis()
    if mode == SEARCH_OBJECT:
        search_object(img)

    elif mode == SEARCH_LINE:
        search_line3(img)

    elif mode==FOLLOW_LINE:
        mode=SEARCH_OBJECT
        state=FIND_CUBE
    '''
        now = time.ticks_ms()
        if time.ticks_diff(now, next_send_time) >= 0:
        '''

        #next_send_time = time.ticks_add(now, SEND_INTERVAL_MS)

    '''
    elif mode==TURNING:
        now = time.ticks_ms()
        if time.ticks_diff(now, next_send_time) >= 0:
            mode=SEARCH_OBJECT
            state=FIND_BOOL
        next_send_time = time.ticks_add(now, SEND_INTERVAL_MS)
    '''
    '''
    #===另一套倒车直接返回的状态===
    if mode==SEARCH_OBJECT:
        search_object(img)
    elif mode==SEARCH_LINE:
        search_line3(img)
    elif mode==DAOCHE:
        mode=SEARCH_OBJECT
        time.sleep_ms(50)
    '''


    print("FPS:", clock.fps())

