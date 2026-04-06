import numpy as np
import roboticstoolbox as rtb
import spatialmath as sm  
import subprocess
import tempfile
import socket
import struct
import math
import argparse

class StreamMotionFileController:
    def __init__(self, filepath, loop_path=True):
        print("Initializing Standalone Stream Motion File Controller...")
        
        # --- 1. Load the Robot Model ---
        xacro_path = "/home/wh0p3/ws_fanuc/src/fanuc_driver/fanuc_hardware_interface/robot/crx10ia_l.urdf.xacro"
        try:
            print("Compiling URDF...")
            urdf_string = subprocess.check_output([
                'xacro', xacro_path, 'robot_ip:=127.0.0.1', 'use_mock:=true'
            ]).decode('utf-8')
            
            with tempfile.NamedTemporaryFile(mode='w', suffix='.urdf', delete=False) as temp_urdf:
                temp_urdf.write(urdf_string)
                temp_urdf_path = temp_urdf.name

            self.robot = rtb.ERobot.URDF(temp_urdf_path)
            print("CRX-10iA model loaded successfully.")
        except subprocess.CalledProcessError as e:
            print(f"Failed to compile URDF: {e}")
            raise

        self.primary_links = ['J3_link', 'J4_link', 'J5_link', 'J6_link', 'end_effector'] 
        
        # --- 2. Tuning Parameters ---
        self.dt = 0.008                  
        self.rho_0 = 800.0               
        self.v_max_joint = 0.5           
        self.r_obj = 100.0               
        self.k_att = 2.0                 
        self.k_rep = 50000000.0          
        self.waypoint_threshold = 10.0   # mm distance to trigger next waypoint
        
        # State variables
        self.q_curr = np.zeros(6)
        self.q_cmd = None  
        
        # Future RealSense Obstacles List (XYZ in mm)
        self.obstacles = [] 

        # --- 3. Load Trajectory ---
        self.path = self.load_trajectory_file(filepath)
        self.path_idx = 0
        self.loop_path = loop_path
        
        if len(self.path) == 0:
            raise ValueError("Trajectory file is empty or invalid!")
            
        print(f"Loaded {len(self.path)} waypoints. Waiting for FANUC UDP connection...")

        # --- 4. UDP Socket Setup ---
        self.udp_port = 1224  
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(("0.0.0.0", self.udp_port))
        self.sock.settimeout(1.0) 

    def load_trajectory_file(self, filepath):
        """Reads X, Y, Z, Roll, Pitch, Yaw (mm, degrees) from a text file."""
        path_data = []
        try:
            with open(filepath, 'r') as f:
                for line in f:
                    line = line.strip()
                    if not line or line.startswith('#'):
                        continue # Skip empty lines and comments
                    
                    parts = [float(val) for val in line.split(',')]
                    if len(parts) == 6:
                        pos = np.array([parts[0], parts[1], parts[2]])
                        # Convert RPY degrees to SpatialMath Rotation Matrix
                        r, p, y = math.radians(parts[3]), math.radians(parts[4]), math.radians(parts[5])
                        rot = sm.SE3.RPY([r, p, y], order='xyz').R
                        
                        path_data.append({'pos': pos, 'rot': rot})
        except Exception as e:
            print(f"Error reading file {filepath}: {e}")
        return path_data

    def run_udp_loop(self):
        while True:
            try:
                # 1. RECEIVE FROM FANUC
                data, addr = self.sock.recvfrom(1024)
                
                header = data[:32]
                payload = data[32:32 + (6 * 4)] 
                self.q_curr = np.array(struct.unpack('<6f', payload)) 

                # 2. RUN MATHEMATICAL BRAIN
                self.control_loop()

                # 3. SEND BACK TO FANUC
                if self.q_cmd is not None:
                    response_payload = struct.pack('<6f', *self.q_cmd.tolist())
                    response_packet = header + response_payload
                    self.sock.sendto(response_packet, addr)
                
            except socket.timeout:
                pass
            except Exception as e:
                print(f"UDP Loop Error: {e}")

    # --- THE MATHEMATICAL BRAIN ---
    def control_loop(self):
        if self.q_cmd is None:
            self.q_cmd = self.q_curr.copy()

        # Get current target from the loaded path
        target = self.path[self.path_idx]
        target_pos = target['pos']
        target_R = target['rot']

        T_tcp = self.robot.fkine(self.q_curr, end='end_effector')
        p_curr = T_tcp.t * 1000.0  
        R_curr = T_tcp.R           
        
        # Check if we have reached the current "carrot"
        dist_to_target = np.linalg.norm(target_pos - p_curr)
        if dist_to_target < self.waypoint_threshold:
            self.path_idx += 1
            if self.path_idx >= len(self.path):
                if self.loop_path:
                    self.path_idx = 0 # Loop back to start
                else:
                    self.path_idx = len(self.path) - 1 # Stay at the final point
            
            # Update to new target immediately
            target = self.path[self.path_idx]
            target_pos = target['pos']
            target_R = target['rot']

        # --- Part 1: Attractive Force ---
        e_p = (target_pos - p_curr) / 1000.0
        e_r = 0.5 * (np.cross(R_curr[:,0], target_R[:,0]) + 
                     np.cross(R_curr[:,1], target_R[:,1]) + 
                     np.cross(R_curr[:,2], target_R[:,2]))
        
        v_att_cartesian = np.concatenate([self.k_att * e_p, self.k_att * e_r])
        
        J_tcp_raw = self.robot.jacob0(self.q_curr, end='end_effector')
        J_tcp = np.zeros((6, self.robot.n))
        J_tcp[:, :J_tcp_raw.shape[1]] = J_tcp_raw
        
        q_dot_att = np.linalg.pinv(J_tcp) @ v_att_cartesian

        # --- Part 2: Repulsive Force (Ready for Camera Data) ---
        q_dot_avoid_total = np.zeros(self.robot.n) 
        
        if len(self.obstacles) > 0:
            active_points = []
            for name in self.primary_links:
                P = self.robot.fkine(self.q_curr, end=name).t * 1000.0
                J_raw = self.robot.jacob0(self.q_curr, end=name)[:3, :]
                J_padded = np.zeros((3, self.robot.n))
                J_padded[:, :J_raw.shape[1]] = J_raw
                active_points.append({'pos': P, 'jac': J_padded})
                
            for point in active_points:
                min_dist = float('inf')
                closest_obs_pt = None
                
                for obs_pt in self.obstacles:
                    dist = np.linalg.norm(point['pos'] - obs_pt)
                    if dist < min_dist:
                        min_dist = dist
                        closest_obs_pt = obs_pt
                
                if closest_obs_pt is not None:
                    d_eff = max(min_dist - self.r_obj, 1.0) 
                    if d_eff < self.rho_0:
                        rep_mag = self.k_rep * (1.0/d_eff - 1.0/self.rho_0) * (1.0/(d_eff**2))
                        dir_vec = (point['pos'] - closest_obs_pt) / min_dist
                        q_dot_avoid_total += np.linalg.pinv(point['jac']) @ (rep_mag * dir_vec)

        # --- Part 3: Resultant & Limits ---
        q_dot_res = q_dot_att + q_dot_avoid_total
        
        # Local Minima escape swirl
        if dist_to_target > 20.0 and np.linalg.norm(q_dot_res) < 0.05:
            q_dot_res += np.array([0.1, -0.1, 0.1, -0.1, 0.1, -0.1]) 

        q_dot_res[np.abs(q_dot_res) < 0.001] = 0.0
        q_dot_res = np.clip(q_dot_res, -self.v_max_joint, self.v_max_joint)

        self.delta_q = q_dot_res * self.dt
        self.q_cmd = self.q_cmd + self.delta_q

        if hasattr(self.robot, 'qlim') and self.robot.qlim is not None:
            self.q_cmd = np.clip(self.q_cmd, self.robot.qlim[0, :], self.robot.qlim[1, :])

if __name__ == '__main__':
    parser = argparse.ArgumentParser(description="FANUC Trajectory File Controller")
    parser.add_argument('--file', type=str, required=True, help="Path to the trajectory txt/csv file.")
    parser.add_argument('--noloop', action='store_true', help="Stop at the last point instead of repeating.")
    
    args = parser.parse_args()

    # Pass loop_path=False if --noloop is provided
    controller = StreamMotionFileController(filepath=args.file, loop_path=not args.noloop)
    try:
        controller.run_udp_loop()
    except KeyboardInterrupt:
        print("\nShutting down controller.")