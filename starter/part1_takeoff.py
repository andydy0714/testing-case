import sys
import drone

try:
    my_drone = drone.Drone("tcp:127.0.0.1:5760")
    my_drone.wait_ekf_ready(timeout=90)
    my_drone.set_mode(mode_name="GUIDED", timeout=10)
    my_drone.arm(timeout=30)
    my_drone.takeoff(altitude_m=15, timeout=60)
    
except drone.DroneError as e:
    print(f"Drone error: {e}")
    sys.exit(1)
    

