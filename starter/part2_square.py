import sys
import drone
from pymavlink import mavextra

side_length = 80.0  #正方形邊長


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
        (lat0, lon0),      # 起點
        (lat_n, lon_n),    # 第二個角點
        (lat_ne, lon_ne),  # 第三個角點
        (lat_e, lon_e),    # 第四個角點
        (lat_back, lon_back) # 回到起點
    ]

    print(f"開始飛一個正方形圖案,從當前位置(第一個角點)出發,邊長{side_length}公尺")
    print("飛往第二個角點...")
    my_drone.goto(*corners[1], alt_m=15)
    print(f"到達第二個角點:緯度 {lat_n},經度 {lon_n}")
    print("飛往第三個角點...")
    my_drone.goto(*corners[2], alt_m=15)
    print(f"到達第三個角點:緯度 {lat_ne},經度 {lon_ne}")
    print("飛往第四個角點...")
    my_drone.goto(*corners[3], alt_m=15)
    print(f"到達第四個角點:緯度 {lat_e},經度 {lon_e}")
    print("飛往起點...")
    my_drone.goto(*corners[4], alt_m=15)
    print(f"回到起點:緯度 {lat_back},經度 {lon_back}")

    my_drone.set_mode(mode_name="RTL", timeout=10)
    my_drone.wait_disarmed()

except drone.DroneError as e:
    print(f"Drone error: {e}")
    sys.exit(1)
    