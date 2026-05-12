import sys
import select
import os
import time
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64
from fanuc_msgs.srv import GetBoolIO, SetBoolIO, SetPayloadValue, GetPosReg, GetNumReg, SetNumReg
from fanuc_msgs.msg import IOType, ForceSensor

class FanucUltimateShowcase(Node):
    def __init__(self):
        super().__init__('fanuc_ultimate_showcase')
        
        # Publishers
        self.speed_pub = self.create_publisher(Float64, '/speed_scaling_factor', 10)

        # Subscribers
        self.latest_force = None
        self.force_sub = self.create_subscription(
            ForceSensor, 
            '/fanuc_force_sensor_broadcaster/force_sensor', 
            self.force_callback, 
            10
        )

        # Clients
        self.get_io_client = self.create_client(GetBoolIO, '/fanuc_gpio_controller/get_bool_io')
        self.set_io_client = self.create_client(SetBoolIO, '/fanuc_gpio_controller/set_bool_io')
        self.payload_client = self.create_client(SetPayloadValue, '/fanuc_gpio_controller/set_payload_value')
        self.get_pr_client = self.create_client(GetPosReg, '/fanuc_gpio_controller/get_pos_reg')
        self.get_num_client = self.create_client(GetNumReg, '/fanuc_gpio_controller/get_num_reg')
        self.set_num_client = self.create_client(SetNumReg, '/fanuc_gpio_controller/set_num_reg')

        self.get_logger().info("Connecting to FANUC services...")
        while not self.get_io_client.wait_for_service(timeout_sec=1.0):
            self.get_logger().warn("Waiting for I/O services...")

    def force_callback(self, msg):
        self.latest_force = msg

    def clear_screen(self):
        os.system('cls' if os.name == 'nt' else 'clear')

    def run_menu(self):
        while rclpy.ok():
            self.clear_screen()
            print("\n" + "="*45)
            print(" 🤖 FANUC ROS 2 MASTER CONTROL HUB ")
            print("="*45)
            print("1. Digital Registers (DI / DO)  [Live UI]")
            print("2. Robot Registers (RI / RO)    [Live UI]")
            print("3. Monitor Registers (NumReg)")
            print("4. Position Registers (PR)")
            print("5. Dynamic Payload Control")
            print("6. Speed Scaling")
            print("7. Live Force/Torque Sensor     [Live UI]")
            print("q. Exit")
            
            choice = input("\nSelect Feature: ").strip().lower()

            if choice == '1':
                self.io_submenu('Digital', 'DI', 'DO')
            elif choice == '2':
                self.io_submenu('Robot', 'RI', 'RO')
            elif choice == '3':
                self.monitor_registers()
            elif choice == '4':
                self.read_pos_reg()
            elif choice == '5':
                self.update_payload()
            elif choice == '6':
                self.set_speed()
            elif choice == '7':
                self.live_force_monitor()
            elif choice == 'q':
                break

    # --- 1 & 2: Digital / Robot I/O (ASCII UI) ---
    def io_submenu(self, name, in_type, out_type):
        while rclpy.ok():
            self.clear_screen()
            print("\n" + "-"*35)
            print(f"   {name} Registers Menu")
            print("-"*35)
            print(f"1. Live Monitor Inputs ({in_type})")
            print(f"2. Live Monitor Outputs ({out_type})")
            print(f"3. Write Output ({out_type})")
            print("b. Back to Main Menu")
            
            choice = input("\nSelect Action: ").strip().lower()

            if choice == '1':
                self.live_monitor(in_type)
            elif choice == '2':
                self.live_monitor(out_type)
            elif choice == '3':
                self.write_io(out_type)
            elif choice == 'b':
                break

    def live_monitor(self, io_type_str, count=8):
        while rclpy.ok():
            i, o, e = select.select([sys.stdin], [], [], 0.0)
            if i:
                sys.stdin.readline()
                break
            
            states = []
            for idx in range(1, count + 1):
                req = GetBoolIO.Request()
                req.io_type.type = io_type_str
                req.index = idx
                future = self.get_io_client.call_async(req)
                rclpy.spin_until_future_complete(self, future, timeout_sec=0.5)
                states.append(future.result().value if future.done() and future.result() else False)
            
            self.clear_screen()
            print(f"\n╔════════════════════════════════════╗")
            print(f"║     LIVE {io_type_str.ljust(4)} MONITOR DASHBOARD    ║")
            print(f"╠════════════════════════════════════╣")
            for i in range(0, count, 2):
                s1 = "🟢 ON " if states[i] else "🔴 OFF"
                idx1 = str(i+1).rjust(2)
                s2 = "🟢 ON " if (i+1 < count and states[i+1]) else "🔴 OFF"
                idx2 = str(i+2).rjust(2)
                print(f"║  [{idx1}] {s1}        [{idx2}] {s2}      ║")
            print(f"╚════════════════════════════════════╝")
            print("\n>>> Press [ENTER] to return to the menu <<<")
            time.sleep(0.2)

    def write_io(self, io_type_str):
        try:
            idx = int(input(f"\nEnter {io_type_str} Index to toggle: "))
            state_input = input("State (1=ON, 0=OFF): ").strip()
            if state_input not in ['0', '1']: return
            
            req = SetBoolIO.Request()
            req.io_type.type = io_type_str
            req.index = idx
            req.value = (state_input == '1')
            
            future = self.set_io_client.call_async(req)
            rclpy.spin_until_future_complete(self, future, timeout_sec=2.0)
            print(f"\n✅ {io_type_str}[{idx}] set to {'ON' if req.value else 'OFF'}")
            time.sleep(1.5)
        except ValueError:
            pass

    # --- 3. Monitor Registers (Unified Read/Write) ---
    def monitor_registers(self, count=8):
        while rclpy.ok():
            # Check for user input (enhanced to handle commands)
            i, o, e = select.select([sys.stdin], [], [], 0.0)
            if i:
                user_input = sys.stdin.readline().strip()
                if user_input == '':
                    break
                elif user_input.lower().startswith('w'):
                    # Write command: w<index> <value>
                    try:
                        parts = user_input[1:].split()
                        if len(parts) >= 2:
                            idx = int(parts[0])
                            val = float(parts[1])
                            req = SetNumReg.Request()
                            req.index = idx
                            req.value = val
                            future = self.set_num_client.call_async(req)
                            rclpy.spin_until_future_complete(self, future, timeout_sec=2.0)
                            if future.done():
                                result = future.result()
                                if result:
                                    print(f"\n✅ NumReg[{idx}] set to {val}")
                                else:
                                    print(f"\n❌ Failed to set NumReg[{idx}]")
                            else:
                                print(f"\n⏱️ Service call timed out")
                            time.sleep(1.5)
                    except Exception as e:
                        print(f"\n❌ Error: {e}")
                        print(f"Format: w<index> <value> (e.g., w1 5.5)")
                        time.sleep(1.5)
                    continue
            
            # Read all registers
            states = []
            for idx in range(1, count + 1):
                try:
                    req = GetNumReg.Request()
                    req.index = idx
                    future = self.get_num_client.call_async(req)
                    rclpy.spin_until_future_complete(self, future, timeout_sec=0.5)
                    
                    if future.done():
                        result = future.result()
                        if result and hasattr(result, 'value'):
                            value = result.value
                        else:
                            value = 0.0
                    else:
                        value = 0.0
                    states.append(value)
                except Exception as e:
                    self.get_logger().error(f"Error reading NumReg[{idx}]: {e}")
                    states.append(0.0)
            
            self.clear_screen()
            print(f"\n╔════════════════════════════════════╗")
            print(f"║     MONITOR REGISTERS LIVE VIEW    ║")
            print(f"╠════════════════════════════════════╣")
            for i in range(count):
                value_str = f"{states[i]:.2f}".rjust(10)
                idx_str = str(i+1).rjust(2)
                print(f"║  NumReg[{idx_str}]: {value_str}            ║")
            print(f"╠════════════════════════════════════╣")
            print(f"║ Commands:                          ║")
            print(f"║ w<idx> <val> = Write register      ║")
            print(f"║ [ENTER] = Exit                     ║")
            print(f"╚════════════════════════════════════╝")
            time.sleep(0.2)

    # --- 4. Position Registers ---
    def read_pos_reg(self):
        print("\n--- Position Registers ---")
        try:
            idx = int(input("Enter PR Index to read: "))
            req = GetPosReg.Request()
            req.index = idx
            future = self.get_pr_client.call_async(req)
            rclpy.spin_until_future_complete(self, future, timeout_sec=2.0)
            
            if future.done() and future.result():
                res = future.result()
                print(f"\n✅ PR[{idx}] Type: {res.representation}")
                print(f"Data: {res.coords if res.representation.lower() == 'cartesian' else res.joints}")
            else:
                print("\n❌ Failed to read PR.")
            time.sleep(2.5)
        except ValueError:
            pass

    # --- 5. Dynamic Payload ---
    def update_payload(self):
        print("\n--- Dynamic Payload Control ---")
        try:
            mass = float(input("Enter Payload Mass (kg): "))
            req = SetPayloadValue.Request()
            req.mass = mass
            future = self.payload_client.call_async(req)
            rclpy.spin_until_future_complete(self, future, timeout_sec=2.0)
            if future.done():
                print(f"\n✅ Payload updated to {mass}kg")
            time.sleep(1.5)
        except ValueError:
            pass

    # --- 6. Speed Scaling ---
    def set_speed(self):
        print("\n--- Speed Scaling ---")
        try:
            val = float(input("Enter Speed % (0-100): "))
            if 0.0 <= val <= 100.0:
                msg = Float64()
                msg.data = val
                self.speed_pub.publish(msg)
                print(f"\n✅ Speed scaled to {val}%")
            else:
                print("\n❌ Value out of bounds.")
            time.sleep(1.5)
        except ValueError:
            pass

    # --- 7. Live Force/Torque Monitor ---
    def live_force_monitor(self):
        self.latest_force = None
        while rclpy.ok():
            # Process incoming topic messages
            rclpy.spin_once(self, timeout_sec=0.1)

            # Check for Enter key to exit
            i, o, e = select.select([sys.stdin], [], [], 0.0)
            if i:
                sys.stdin.readline()
                break
            
            self.clear_screen()
            print(f"\n╔════════════════════════════════════╗")
            print(f"║     LIVE FORCE / TORQUE SENSOR     ║")
            print(f"╠════════════════════════════════════╣")
            
            if self.latest_force:
                # Format the raw message into string, truncate width if necessary
                data_str = str(self.latest_force).replace('\n', ' ')
                print(f"║ RAW MSG:                           ║")
                
                # Print the data in neat chunks so it fits the box
                chunk_size = 34
                for idx in range(0, len(data_str), chunk_size):
                    print(f"║ {data_str[idx:idx+chunk_size].ljust(34)} ║")
            else:
                print(f"║      Waiting for sensor data...    ║")
                print(f"║ (Ensure broadcaster is active!)    ║")

            print(f"╚════════════════════════════════════╝")
            print("\n>>> Press [ENTER] to return to the menu <<<")
            time.sleep(0.1)

def main():
    rclpy.init()
    node = FanucUltimateShowcase()
    try:
        node.run_menu()
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.destroy_node()
            rclpy.shutdown()

if __name__ == '__main__':
    main()
