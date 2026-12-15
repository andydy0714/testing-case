import sys
import drone
from pymavlink import mavextra,mavutil
import time

side_length = 80.0  #正方形邊長

# 状态
state = "INIT"          # INIT -> FLYING -> RTL -> LANDED
fault_injected = False
corner_index = 0

try:
    my_drone = drone.Drone("tcp:127.0.0.1:5760")
    my_drone.wait_ekf_ready(timeout=90)
    my_drone.set_mode(mode_name="GUIDED", timeout=10)
    my_drone.arm(timeout=30)
    my_drone.takeoff(altitude_m=15, timeout=60)
    lat0, lon0, alt0 = my_drone.get_position()
    print(f"當前位置: 緯度 {lat0:.7f}, 經度 {lon0:.7f}, 高度 {alt0:.2f} m")

    # 注意 gps_offset 參數順序：(lat, lon, east, north)
    lat_n,  lon_n  = mavextra.gps_offset(lat0, lon0, 0.0,  side_length)     # 往北80公尺
    lat_ne, lon_ne = mavextra.gps_offset(lat_n, lon_n, side_length,  0.0)   # 從北點再往东80公尺
    lat_e,  lon_e  = mavextra.gps_offset(lat_ne, lon_ne, 0.0, -side_length) # 再往南80公尺
    lat_back, lon_back = mavextra.gps_offset(lat_e, lon_e, -side_length, 0.0) # 再往西80公尺，回到起點

    corners =[
        (lat_n, lon_n),    # 第二個角點
        (lat_ne, lon_ne),  # 第三個角點
        (lat_e, lon_e),    # 第四個角點
        (lat_back, lon_back) # 回到起點
    ]

    # 送第二個角點目標
    my_drone.goto_send(*corners[corner_index], alt_m=15)   # 只送目標，不阻塞
    state = "FLYING"
    mission_start = time.monotonic()
    last_print =0.0

    while state != "LANDED":
        msg = my_drone.conn.recv_match(blocking=True, timeout=2)
        if msg is None:
            continue

        t = msg.get_type()

        if t == "SYS_STATUS":
            voltage = msg.voltage_battery / 1000.0
            if voltage < 11.0 and state == "FLYING":
                print(f"電壓過低: {voltage:.2f}V, 立即中止任務")
                my_drone.set_mode(mode_name="RTL", timeout=10)
                state = "RTL"

        elif t == "GLOBAL_POSITION_INT":
            if state == "FLYING":
                distance = mavextra.distance_lat_lon(msg.lat/1e7, msg.lon/1e7, *corners[corner_index])
                now = time.monotonic()
                if now - last_print >= 1.0:
                    print(f"距離第 {corner_index+2} 個角點 {distance:.2f} m")
                    last_print = now
                if distance <2.0:
                    print(f"到達第 {corner_index+2} 個角點")
                    corner_index +=1
                    if corner_index < len(corners):
                        my_drone.goto_send(*corners[corner_index], alt_m=15)
                    else:
                        my_drone.set_mode(mode_name="RTL", timeout=10)
                        state = "RTL"

        elif t == "HEARTBEAT":
            if state == "RTL" and not (msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED):
                state = "LANDED"
                print("無人機已著陸並上鎖")

        if not fault_injected and time.monotonic() - mission_start > 20:
            print("製造故障,設定電壓為10.5V")
            my_drone.set_param("SIM_BATT_VOLTAGE", 10.5)
            fault_injected = True



except drone.DroneError as e:
    print(f"Drone error: {e}")
    sys.exit(1)
    