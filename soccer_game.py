# Nama  : Laurensius Duta Wicaksono
# NRP   : 5022231070

import time
import math
import numpy as np
from coppeliasim_zmqremoteapi_client import RemoteAPIClient

# 1. Setup Connection
client = RemoteAPIClient()
sim = client.require('sim')

# 2. Start Simulation
sim.startSimulation()
print("Soccer Simulation Started...")

# --- 3. Object Handles ---
# Robot 1: Attacker (Chaser)
p3dx_att = sim.getObject('/Robot_Pemain')
att_RW = sim.getObject("/Robot_Pemain/rightMotor")
att_LW = sim.getObject("/Robot_Pemain/leftMotor")

# Robot 2: Goalkeeper (Blocker)
p3dx_gk = sim.getObject('/Robot_Lawan_01')
gk_RW = sim.getObject("/Robot_Lawan_01/rightMotor")
gk_LW = sim.getObject("/Robot_Lawan_01/leftMotor")

# Robot 3: Random/Circle
p3dx_rnd = sim.getObject('/Robot_Lawan_02')
rnd_RW = sim.getObject("/Robot_Lawan_02/rightMotor")
rnd_LW = sim.getObject("/Robot_Lawan_02/leftMotor")

target_sphere = sim.getObject('/Bola_Merah')

# --- 4. Constants & Gains ---
rw = 0.195/2 # Wheel radius
rb = 0.381/2 # Body radius
Kp = 0.6     # Gain linier
Ka = 2.5     # Gain angular

# --- 5. Posisi Gawang --- #
goal_pos = [5.125, 0] # Koordinat gawang lawan (sesuaikan dengan arena)
prep_dist = 0.5    # Jarak robot bersiap di belakang bola (meter)

# Fungsi untuk konversi kecepatan body ke roda
def set_speeds(v_x, omega):
    wr = (2 * v_x + omega * rb) / (2 * rw)
    wl = (2 * v_x - omega * rb) / (2 * rw)
    return wr, wl

try:
    while True:
        # A. Dapatkan posisi bola
        ball_pos = sim.getObjectPosition(target_sphere, sim.handle_world)
        
        # --- LOGIKA ROBOT 1: ATTACKER ---
        att_pos = sim.getObjectPosition(p3dx_att, sim.handle_world)
        ball_pos = sim.getObjectPosition(target_sphere, sim.handle_world)

        dx_goal_ball = ball_pos[0] - goal_pos[0]
        dy_goal_ball = ball_pos[1] - goal_pos[1]
        dist_goal_ball = math.sqrt(dx_goal_ball**2 + dy_goal_ball**2)

        target_x = ball_pos[0] + (dx_goal_ball / dist_goal_ball) * prep_dist
        target_y = ball_pos[1] + (dy_goal_ball / dist_goal_ball) * prep_dist

        dx_att = target_x - att_pos[0]
        dy_att = target_y - att_pos[1]
        dist_to_target = math.sqrt(dx_att**2 + dy_att**2)

        if dist_to_target < 0.2:
            dx_att = ball_pos[0] - att_pos[0]
            dy_att = ball_pos[1] - att_pos[1]
            v_att = 1.2
        else:
            v_att = Kp * dist_to_target

        att_euler = sim.getObjectOrientation(p3dx_att, sim.handle_world)
        alpha_att = math.atan2(dy_att, dx_att) - att_euler[2]
        alpha_att = math.atan2(math.sin(alpha_att), math.cos(alpha_att))
        w_att = Ka * alpha_att

        wr1, wl1 = set_speeds(min(v_att, 1.2), w_att)
        sim.setJointTargetVelocity(att_RW, wr1)
        sim.setJointTargetVelocity(att_LW, wl1)

        # --- LOGIKA ROBOT 2: GOALKEEPER ---
        # Kiper hanya bergerak naik-turun (Y) mengikuti bola di X tetap (misal: X = -4.0)
        gk_pos = sim.getObjectPosition(p3dx_gk, sim.handle_world)
        gk_euler = sim.getObjectOrientation(p3dx_gk, sim.handle_world)
        
        # Target kiper: Samakan Y dengan bola, hadapi arah X positif (0 radian)
        dy_gk = ball_pos[1] - gk_pos[1]
        
        v_gk = Kp * abs(dy_gk) if abs(dy_gk) > 0.1 else 0
        # Paksa kecepatan linier hanya jika robot menghadap ke arah pergerakan Y
        # Sederhananya, kita gunakan P-control untuk memposisikan Y
        w_gk = Ka * (math.atan2(dy_gk, 0.1) - gk_euler[2]) # Hadapi arah bola
        
        wr2, wl2 = set_speeds(min(v_gk, 0.5), w_gk)
        sim.setJointTargetVelocity(gk_RW, wr2)
        sim.setJointTargetVelocity(gk_LW, wl2)

        # --- LOGIKA ROBOT 3: RANDOM/CIRCLE ---
        # Berikan kecepatan tetap agar bergerak melingkar
        wr3, wl3 = set_speeds(0.4, 1.2) 
        sim.setJointTargetVelocity(rnd_RW, wr3)
        sim.setJointTargetVelocity(rnd_LW, wl3)

        time.sleep(0.05)

except KeyboardInterrupt:
    pass
finally:
    sim.stopSimulation()
    print("\nSoccer Match Stopped")