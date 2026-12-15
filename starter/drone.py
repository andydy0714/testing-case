"""你的無人機控制器的骨架。

這個檔案處理無聊的管道工作（連線、心跳、遙測串流）。飛行邏輯是你的部分。可以自由重構——這只是一個起點，不是約束。
"""
from __future__ import annotations

import time

from pymavlink import mavutil, mavextra


class DroneError(Exception):
    """當無人機拒絕命令或某一步超時時拋出。"""

class Drone:
    def __init__(self, connection_string: str = "tcp:127.0.0.1:5760") -> None:
        self.conn = mavutil.mavlink_connection(connection_string) #用於設定連結以（初期）監聽訊息或在通道上發送訊息
        if self.conn.wait_heartbeat(timeout=30) is None: #如果沒收到心跳訊息
            raise DroneError("no heartbeat — is SITL running?")
        self.conn.mav.request_data_stream_send(  #發送request_data_stream訊息
            self.conn.target_system,
            self.conn.target_component,
            mavutil.mavlink.MAV_DATA_STREAM_ALL, #啟用所有資料串流
            4,
            1,
        )

    
        # ------------------------------------------------------------------
        # TODO: 實作下面的方法（並新增你需要的其他任何東西）。
        # 提示：
        #   - self.conn.mode_mapping() 將模式名稱（"GUIDED"）對應到模式 ID。
        #   - 命令以 COMMAND_LONG 發出；自動駕駛儀以攜帶結果碼的
        #     COMMAND_ACK 回覆。收到確認並不等同於動作已完成——
        #     還需要透過遙測資料確認。
        #   - self.conn.recv_match(type=..., blocking=True, timeout=...)
        #     是你等待特定訊息的好幫手。
        # ------------------------------------------------------------------

    def set_mode(self, mode_name: str, timeout: float = 10.0) -> None:
        """切換飛行模式並確認切換發生了。"""

        print(f"切換模式到 {mode_name}...")
        start = time.monotonic()

        mode_id= self.conn.mode_mapping()[mode_name] #將模式名稱比如"GUIDED"對應到模式ID然後記錄
        self.conn.mav.command_long_send(  #發送command_long訊息
            self.conn.target_system,
            self.conn.target_component,
            mavutil.mavlink.MAV_CMD_DO_SET_MODE, #MAV_CMD_DO_SET_MODE切換模式的指令
            0, #首次傳送
            mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, #自訂模式
            mode_id, #模式ID
            0,0,0,0,0, #自定模式指令沒用到的參數
        )

        remaining = timeout - (time.monotonic() - start)
        ack=self.conn.recv_match(
            type ="COMMAND_ACK",
            condition=f"COMMAND_ACK.command == {mavutil.mavlink.MAV_CMD_DO_SET_MODE}",
            blocking=True,
            timeout=remaining
        ) #接收command_ack訊息，確認切換模式的命令是否有效
        if ack is None:
            raise DroneError("等待切換模式命令的 COMMAND_ACK 逾時")
        if ack.result != mavutil.mavlink.MAV_RESULT_ACCEPTED:
            raise DroneError(f"切換模式的命令未被接受,結果碼：{ack.result}")

        while time.monotonic() - start < timeout: #在逾時前確認心跳訊息
            remaining = timeout - (time.monotonic() - start) #計算逾時前剩餘的時間
            heartbeat =self.conn.recv_match(type = "HEARTBEAT",blocking=True,timeout = remaining) #接收心跳訊息
            if heartbeat is None:
                raise DroneError("等待心跳訊息逾時")
            if heartbeat.custom_mode == mode_id: #確認心跳訊息的custom_mode是否與目標模式ID相同
                print(f"切換模式 '{mode_name}' 成功!")
                return 
                

        raise DroneError(f"等待切換到 {mode_name} 逾時")
                    
    def arm(self, timeout: float = 30.0) -> None:
        """解鎖電機。透過確認訊息和遙測資料確認。""" 

        print("解鎖電機...")     
        start = time.monotonic()

        self.conn.mav.command_long_send(
            self.conn.target_system,
            self.conn.target_component,
            mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, #解鎖電機的指令
            0, #首次傳送
            1, #解鎖電機
            0, #不强制解鎖
            0,0,0,0,0,0 #解鎖電機的指令沒用到的參數
        )

        remaining = timeout - (time.monotonic() - start)
        ack = self.conn.recv_match(
            type="COMMAND_ACK", 
            condition=f"COMMAND_ACK.command == {mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM}", 
            blocking=True, 
            timeout=remaining
        ) #接收command_ack訊息，確認解鎖電機的命令是否有效
        if ack is None:
            raise DroneError("等待解鎖電機命令的 COMMAND_ACK 逾時")
        if ack.result != mavutil.mavlink.MAV_RESULT_ACCEPTED:
            raise DroneError(f"解鎖電機的命令未被接受,結果碼：{ack.result}")

        while time.monotonic() - start < timeout: #在逾時前確認心跳訊息
            remaining = timeout - (time.monotonic() - start) #計算逾時前剩餘的時間
            heartbeat =self.conn.recv_match(type="HEARTBEAT",blocking=True,timeout=remaining) #接收心跳訊息
            if heartbeat is None:
                raise DroneError("等待心跳訊息逾時")
            if heartbeat.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED: 
                #確認心跳訊息的base_mode是否與目標模式ID相同 
                print("解鎖電機成功!")
                return
            
        raise DroneError(f"等待解鎖電機逾時")
    

    def takeoff(self, altitude_m: float, timeout: float = 60.0) -> None:
        """起飛並阻塞直到距離目標高度 0.5 公尺以內。"""

        print(f"準備起飛...")
        start = time.monotonic()

        self.conn.mav.command_long_send(
            self.conn.target_system,
            self.conn.target_component,
            mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, #起飛的指令
            0, #首次傳送
            0,0,0,0,0,0, #起飛的指令沒用到的的參數
            altitude_m 
        )

        remaining = timeout - (time.monotonic() - start)
        ack = self.conn.recv_match(
            type="COMMAND_ACK",
            condition=f"COMMAND_ACK.command == {mavutil.mavlink.MAV_CMD_NAV_TAKEOFF}",
            blocking=True,
            timeout=remaining,
        ) #接收command_ack訊息，確認起飛的命令是否有效
        if ack is None:
            raise DroneError("等待起飛命令的 COMMAND_ACK 逾時")
        if ack.result != mavutil.mavlink.MAV_RESULT_ACCEPTED:
            raise DroneError(f"起飛的命令未被接受,結果碼：{ack.result}")

        last_print = 0.0
        while time.monotonic() - start < timeout:
            remaining = timeout -(time.monotonic() - start)

            altitude = self.conn.recv_match(type="GLOBAL_POSITION_INT", blocking=True, timeout=remaining) 
            #接收GLOBAL_POSITION_INT訊息，確認高度是否達到目標高度
            if altitude is None:
                raise DroneError("等待 GLOBAL_POSITION_INT 逾時")
            
            current_alt_m = altitude.relative_alt / 1000.0 #將高度訊息轉換為公尺

            now = time.monotonic()
            if now - last_print >= 1.0:
                print(f"起飛中,高度：{current_alt_m:.2f} m")
                last_print = now

            if abs(current_alt_m - altitude_m ) <= 0.5: #確認高度是否達到目標高度(0.5公尺以內)
                print("REACHED")
                return
        
        raise DroneError(f"起飛逾時：未在 {timeout} 秒內到達目標高度 {altitude_m} 公尺") #逾時抛出錯誤
    
    
    def goto(self, lat: float, lon: float, alt_m: float, timeout: float = 120.0) -> None:
        """命令無人機飛往一個全域位置（GUIDED 模式）。"""

        start = time.monotonic()

        type_mask = (
        mavutil.mavlink.POSITION_TARGET_TYPEMASK_VX_IGNORE
        | mavutil.mavlink.POSITION_TARGET_TYPEMASK_VY_IGNORE
        | mavutil.mavlink.POSITION_TARGET_TYPEMASK_VZ_IGNORE
        | mavutil.mavlink.POSITION_TARGET_TYPEMASK_AX_IGNORE
        | mavutil.mavlink.POSITION_TARGET_TYPEMASK_AY_IGNORE
        | mavutil.mavlink.POSITION_TARGET_TYPEMASK_AZ_IGNORE
        | mavutil.mavlink.POSITION_TARGET_TYPEMASK_YAW_IGNORE
        | mavutil.mavlink.POSITION_TARGET_TYPEMASK_YAW_RATE_IGNORE
        )

        self.conn.mav.set_position_target_global_int_send(
            0, 
            self.conn.target_system,
            self.conn.target_component,
            mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT, #設定全域（WGS84）座標系 + 相對母線位置的高度
            type_mask, #只要x,y,z位置
            int(lat * 1e7), #緯度
            int(lon * 1e7), #經度
            alt_m, #高度
            0,0,0, #NED參考系中的X,Y,Z速度不用
            0,0,0, #NED參考系中的X,Y,Z加速度不用
            0,0 #偏航和偏航率設定點不用
        )

        last_print = 0.0
        while True:
            remaining =timeout - (time.monotonic() - start)
            if remaining <= 0:
                raise DroneError(f"飛往目標位置逾時：未在 {timeout} 秒內到達目標位置")

            goto_msg = self.conn.recv_match(type="GLOBAL_POSITION_INT", blocking=True, timeout=remaining) 
            #接收GLOBAL_POSITION_INT訊息，確認位置是否達到目標位置

            if goto_msg is None:
                raise DroneError("等待 GLOBAL_POSITION_INT 逾時")

            distance = mavextra.distance_lat_lon(goto_msg.lat/1e7, goto_msg.lon/1e7, lat, lon)

            now = time.monotonic()
            if now - last_print > 1.0:
                print(f"距離目標位置 {distance:.2f} 公尺")
                last_print = now

            if distance <= 2: #確認位置是否達到目標位置(2公尺以內)
                print("REACHED")
                return

    def wait_ekf_ready(self, timeout: float = 90.0) -> None:
        """等待EKF收斂到可起飛狀態,持續監聽 EKF_STATUS_REPORT，直到關鍵估計旗標全部置位，且沒有表示 EKF 異常的錯誤旗標。"""
        
        start = time.monotonic()
        print("等待 EKF 收斂...")

        # 必須為 1 的旗標：姿態、水平/垂直速度、相對水平位置、預測相對水平位置
        required = (
        mavutil.mavlink.EKF_ATTITUDE
        | mavutil.mavlink.EKF_VELOCITY_HORIZ
        | mavutil.mavlink.EKF_VELOCITY_VERT
        | mavutil.mavlink.EKF_POS_HORIZ_REL
        | mavutil.mavlink.EKF_POS_HORIZ_ABS
        | mavutil.mavlink.EKF_POS_VERT_ABS
        | mavutil.mavlink.EKF_PRED_POS_HORIZ_REL
        )

        # 必須為 0 的旗標：EKF 處於恆定位置模式表示位置不可信
        error = mavutil.mavlink.EKF_CONST_POS_MODE

        while time.monotonic() - start < timeout:
            remaining = timeout - (time.monotonic() - start)
            ekf_msg = self.conn.recv_match(type="EKF_STATUS_REPORT", blocking=True, timeout=remaining) 
            #接收EKF_STATUS_REPORT訊息

            if ekf_msg is None:
                raise DroneError("等待 EKF_STATUS_REPORT 逾時")

            if (ekf_msg.flags & required) == required and (ekf_msg.flags & error) == 0: 
                #確認EKF_STATUS_REPORT訊息的flags是否符合要求
                print("EKF READY")
                return

    def get_position(self, timeout: float = 10.0) -> tuple:
        """取得無人機的當前位置（緯度、經度、高度）。"""
        
        start = time.monotonic()

        while time.monotonic() - start < timeout:
            remaining = timeout - (time.monotonic() - start)
            pos_msg = self.conn.recv_match(type="GLOBAL_POSITION_INT", blocking=True, timeout=remaining) 
            #接收GLOBAL_POSITION_INT訊息

            if pos_msg is None:
                raise DroneError("等待 GLOBAL_POSITION_INT 逾時")

            lat = pos_msg.lat / 1e7
            lon = pos_msg.lon / 1e7
            alt_m = pos_msg.relative_alt / 1000.0

            return lat, lon, alt_m

        raise DroneError(f"取得位置逾時：未在 {timeout} 秒內取得位置")        

    def wait_disarmed(self, timeout: float = 180.0) -> None:
        """等待無人機上鎖（例如 RTL 著陸後）。"""
        
        start = time.monotonic()

        while time.monotonic() - start < timeout:
            remaining = timeout - (time.monotonic() - start)
            heartbeat = self.conn.recv_match(
                type="HEARTBEAT", blocking=True, timeout=remaining
            )
            if heartbeat is None:
                raise DroneError("等待心跳訊息逾時")
            if not (heartbeat.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED):
                print("已著陸並上鎖")
                return

        raise DroneError(f"等待上鎖逾時：未在 {timeout} 秒內上鎖")

    def goto_send(self, lat: float, lon: float, alt_m: float) -> None:
        """命令無人機飛往一個全域位置（GUIDED 模式）,只送 SET_POSITION_TARGET_GLOBAL_INT，不阻塞等待"""

        type_mask = (
        mavutil.mavlink.POSITION_TARGET_TYPEMASK_VX_IGNORE
        | mavutil.mavlink.POSITION_TARGET_TYPEMASK_VY_IGNORE
        | mavutil.mavlink.POSITION_TARGET_TYPEMASK_VZ_IGNORE
        | mavutil.mavlink.POSITION_TARGET_TYPEMASK_AX_IGNORE
        | mavutil.mavlink.POSITION_TARGET_TYPEMASK_AY_IGNORE
        | mavutil.mavlink.POSITION_TARGET_TYPEMASK_AZ_IGNORE
        | mavutil.mavlink.POSITION_TARGET_TYPEMASK_YAW_IGNORE
        | mavutil.mavlink.POSITION_TARGET_TYPEMASK_YAW_RATE_IGNORE
        )

        self.conn.mav.set_position_target_global_int_send(
            0, 
            self.conn.target_system,
            self.conn.target_component,
            mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT, #設定全域（WGS84）座標系 + 相對母線位置的高度
            type_mask, #只要x,y,z位置
            int(lat * 1e7), #緯度
            int(lon * 1e7), #經度
            alt_m, #高度
            0,0,0, #NED參考系中的X,Y,Z速度不用
            0,0,0, #NED參考系中的X,Y,Z加速度不用
            0,0 #偏航和偏航率設定點不用
        ) 

    def set_param(self, name: str, value: float, timeout: float = 10.0) -> None:
        """設定飛控參數並確認成功。"""

        print(f"設定參數 {name} = {value}...")
        start = time.monotonic()

        self.conn.mav.param_set_send(
            self.conn.target_system,
            self.conn.target_component,
            name.encode("ascii"),
            value,
            mavutil.mavlink.MAV_PARAM_TYPE_REAL32
        )

        while time.monotonic() - start < timeout:
            remaining = timeout - (time.monotonic() - start)
            param_msg = self.conn.recv_match(type="PARAM_VALUE", blocking=True, timeout=remaining)

            if param_msg is None:
                raise DroneError("等待 PARAM_VALUE 逾時")

            if param_msg.param_id.strip("\x00") == name:
                if abs(param_msg.param_value - value) < 1e-3:
                    print(f"參數 {name} 設定成功!")
                    return
                else:
                    raise DroneError(f"參數 {name} 設定失敗")

        raise DroneError(f"等待參數 {name} 設定逾時")

    








