import rclpy
from as2_python_api.drone_interface import DroneInterface

rclpy.init()

# Підключення до дрона за його простором імен (namespace)
drone = DroneInterface(drone_id="drone0", use_sim_time=True)

# Підготовка та зліт
drone.arm()
drone.offboard()
drone.takeoff(height=1.0, speed=0.5)

# Політ у задані точки
drone.go_to(3.0, 0.0, 1.0, speed=1.0)
drone.go_to(3.0, 3.0, 1.0, speed=1.0)

# Посадка та завершення роботи
drone.land(speed=0.5)
drone.shutdown()
rclpy.shutdown()
