# 100 com node red

import pybullet as p
import pybullet_data
import time
import numpy as np
import threading
import json
import paho.mqtt.client as mqtt
import math

# --- CONFIGURAÇÕES ---
MQTT_BROKER = "test.mosquitto.org"
MQTT_TOPIC = "robotica/braco/telemetria"
SIM_STEP = 1. / 240.
NUM_TOYS = 50
TIME_LIMIT = 180 

# --- LAYOUT (BANDEJAS) ---
WALL_H_SOURCE = 0.05  
WALL_H_DEST   = 0.15  
SAFE_HEIGHT = 0.55     
BOX_A_CENTER = [0.60,  0.0, 0.15] 
BOX_B_CENTER = [0.40, -0.6, 0.10]
BOX_C_CENTER = [0.40,  0.6, 0.10]
SAFE_PICK_MARGIN = 0.18 

# Globais
cid_grip = None 
box_ids = [] 

# --- VARIÁVEIS DE MÉTRICAS (NOVAS) ---
metrics = {
    "energy_joules": 0.0,
    "position_error_accum": 0.0,
    "error_sample_count": 0,
    "max_overshoot_rad": 0.0,
    "last_stabilization_time_s": 0.0
}

# --- TELEMETRIA ---
data_lock = threading.Lock()
telemetry_data = {
    "tempo_restante": 0, "fase": "Iniciando", 
    "patos_guardados": 0, "cubos_guardados": 0,
    "status": "OK",
    # NOVAS MÉTRICAS PARA O NODE-RED:
    "erro_medio": 0.0,           # Erro médio de posição (m)
    "energia_total": 0.0,        # Energia acumulada (J)
    "angulo_overshoot": 0.0,     # Overshoot máximo registrado (rad)
    "tempo_estabilizacao": 0.0   # Último tempo de estabilização (s)
}
running = True

# --- MQTT ---
def mqtt_worker():
    global running
    client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, "Claw_Metrics_Pro")
    try:
        client.connect(MQTT_BROKER, 1883, 60)
    except: return
    last_t = 0
    while running:
        if time.time() - last_t > 0.5:
            try:
                # Atualiza os dados calculados antes de enviar
                with data_lock:
                    # Calcula média do erro se houver amostras
                    if metrics["error_sample_count"] > 0:
                        telemetry_data["erro_medio"] = round(metrics["position_error_accum"] / metrics["error_sample_count"], 4)
                    
                    telemetry_data["energia_total"] = round(metrics["energy_joules"], 2)
                    telemetry_data["angulo_overshoot"] = round(metrics["max_overshoot_rad"], 4)
                    telemetry_data["tempo_estabilizacao"] = round(metrics["last_stabilization_time_s"], 3)
                    
                    payload = json.dumps(telemetry_data, ensure_ascii=False)
                
                client.publish(MQTT_TOPIC, payload)
                last_t = time.time()
            except: pass
        time.sleep(0.1)

# --- CÁLCULO DE FÍSICA E SENSORES ---
def update_metrics(robot_id, target_joint_positions):
    """
    Calcula energia, erro e overshoot em tempo real.
    """
    joint_indices = list(range(7))
    states = p.getJointStates(robot_id, joint_indices)
    
    # 1. Energia (Potência = Torque * Velocidade)
    # state: [pos, vel, reaction_forces, applied_torque]
    # Nota: Em simulação, applied_torque é o esforço do motor.
    current_energy_step = 0.0
    current_max_overshoot = 0.0
    
    for i, state in enumerate(states):
        current_pos = state[0]
        current_vel = state[1]
        current_torque = state[3] 
        
        # E = P * t = (T * w) * dt
        power = abs(current_torque * current_vel)
        current_energy_step += power * SIM_STEP
        
        # 3. Overshoot (Diferença entre onde está e onde deveria estar a junta)
        # Se target_joint_positions for fornecido
        if target_joint_positions:
            deviation = abs(current_pos - target_joint_positions[i])
            if deviation > current_max_overshoot:
                current_max_overshoot = deviation

    metrics["energy_joules"] += current_energy_step
    
    if current_max_overshoot > metrics["max_overshoot_rad"]:
        metrics["max_overshoot_rad"] = current_max_overshoot

def measure_stabilization(robot_id):
    """
    Conta quanto tempo leva para as juntas pararem (vel < 0.01) após o movimento.
    """
    start_time = time.time()
    joint_indices = list(range(7))
    
    while True:
        states = p.getJointStates(robot_id, joint_indices)
        max_vel = max([abs(s[1]) for s in states]) # Maior velocidade atual
        
        if max_vel < 0.01: # Considerado parado
            break
        
        if time.time() - start_time > 2.0: # Timeout de 2s
            break
            
        p.stepSimulation()
        time.sleep(SIM_STEP)
        
    duration = time.time() - start_time
    metrics["last_stabilization_time_s"] = duration

# --- FUNÇÕES DE LIMPEZA ---
def shake_wrist(robot_id):
    shakes = [2.5, 0.5, 2.5, 0.5, 1.5]
    joint_indices = list(range(7))
    current_joints = [p.getJointState(robot_id, i)[0] for i in joint_indices]
    
    for val in shakes:
        current_joints[6] = val 
        p.setJointMotorControlArray(robot_id, joint_indices, p.POSITION_CONTROL, 
                                    targetPositions=current_joints, forces=[500]*7)
        for _ in range(5): 
            p.stepSimulation()
            update_metrics(robot_id, current_joints) # Contabiliza energia do shake
        time.sleep(0.02)

# --- MOVIMENTO INTELIGENTE COM MÉTRICAS ---
def move_smart(robot_id, target_pos, target_ori, steps=60, gripper_val=0.08, check_col=True):
    joint_indices = list(range(7))
    target_joints = p.calculateInverseKinematics(robot_id, 11, target_pos, target_ori)[:7]
    start_joints = [p.getJointState(robot_id, i)[0] for i in joint_indices]
    
    for s in range(steps):
        if check_col and check_collision(robot_id): return False 

        alpha = (s + 1) / steps
        interp = [start + alpha * (targ - start) for start, targ in zip(start_joints, target_joints)]
        
        p.setJointMotorControlArray(robot_id, joint_indices, p.POSITION_CONTROL, targetPositions=interp, forces=[600]*7)
        p.setJointMotorControl2(robot_id, 9, p.POSITION_CONTROL, targetPosition=gripper_val, force=800)
        p.setJointMotorControl2(robot_id, 10, p.POSITION_CONTROL, targetPosition=gripper_val, force=800)
        
        p.stepSimulation()
        
        # --- CÁLCULO DE MÉTRICAS A CADA PASSO ---
        update_metrics(robot_id, interp)
        
        # 2. Erro de Posição da Garra (End Effector)
        # Onde a garra está agora?
        curr_ee = p.getLinkState(robot_id, 11)[0]
        # Distância até o alvo (onde deveria estar no final)
        # Nota: Calculamos erro em relação ao alvo final ou interpolado? 
        # Geralmente erro de trajetória é em relação ao interpolado.
        # Vamos calcular em relação ao TARGET FINAL para ver o quanto falta.
        dist_to_target = math.sqrt(sum([(a-b)**2 for a,b in zip(curr_ee, target_pos)]))
        metrics["position_error_accum"] += dist_to_target
        metrics["error_sample_count"] += 1
        
        time.sleep(SIM_STEP)
    
    # Após o movimento terminar, mede a estabilização
    measure_stabilization(robot_id)
    
    return True

# --- FUNÇÕES AUXILIARES (IGUAIS AO ANTERIOR) ---
def check_collision(robot_id):
    for link in range(6, 12):
        for b_id in box_ids:
            pts = p.getContactPoints(bodyA=robot_id, linkIndexA=link, bodyB=b_id)
            if pts: return True
    return False

def emergency_recover(robot_id):
    print(">>> BATIDA! Subindo...")
    with data_lock: telemetry_data["status"] = "COLISÃO"
    curr = p.getLinkState(robot_id, 11)[0]
    escape = [curr[0], curr[1], 0.7]
    move_smart(robot_id, escape, p.getQuaternionFromEuler([math.pi,0,0]), steps=30, check_col=False)
    move_smart(robot_id, [0.5, 0, 0.7], p.getQuaternionFromEuler([math.pi,0,0]), steps=30, check_col=False)
    with data_lock: telemetry_data["status"] = "OK"

def attach_object(robot_id, obj_id):
    global cid_grip
    if cid_grip is not None: return False
    cid_grip = p.createConstraint(robot_id, 11, obj_id, -1, p.JOINT_FIXED, [0,0,0], [0,0,0], [0,0,0])
    p.changeConstraint(cid_grip, maxForce=500)
    return True

def detach_object():
    global cid_grip
    if cid_grip is not None:
        p.removeConstraint(cid_grip)
        cid_grip = None

# --- AMBIENTE ---
def create_env():
    global box_ids
    p.loadURDF("plane.urdf")
    
    def make_tray_or_box(pos, color, size_xy, wall_h):
        wall_thick = 0.02
        size_floor = [size_xy, size_xy, 0.02] 
        vis_floor = p.createVisualShape(p.GEOM_BOX, halfExtents=size_floor, rgbaColor=color)
        col_floor = p.createCollisionShape(p.GEOM_BOX, halfExtents=size_floor)
        b_floor = p.createMultiBody(0, col_floor, vis_floor, basePosition=pos)
        p.changeDynamics(b_floor, -1, lateralFriction=1.0)
        
        wall_configs = [
            [[0, size_xy, wall_h/2],  [size_xy, wall_thick, wall_h/2]],
            [[0, -size_xy, wall_h/2], [size_xy, wall_thick, wall_h/2]],
            [[size_xy, 0, wall_h/2],  [wall_thick, size_xy, wall_h/2]],
            [[-size_xy, 0, wall_h/2], [wall_thick, size_xy, wall_h/2]],
        ]
        
        for c in wall_configs:
            local_pos = c[0]
            final_pos = [pos[0]+local_pos[0], pos[1]+local_pos[1], pos[2]+local_pos[2] + 0.02]
            vis = p.createVisualShape(p.GEOM_BOX, halfExtents=c[1], rgbaColor=color)
            col = p.createCollisionShape(p.GEOM_BOX, halfExtents=c[1])
            bid = p.createMultiBody(0, col, vis, basePosition=final_pos)
            box_ids.append(bid)

    make_tray_or_box(BOX_A_CENTER, [0.8, 0.3, 0.3, 1], size_xy=0.25, wall_h=WALL_H_SOURCE) 
    make_tray_or_box(BOX_B_CENTER, [0.2, 0.8, 0.2, 1], size_xy=0.20, wall_h=WALL_H_DEST) 
    make_tray_or_box(BOX_C_CENTER, [0.2, 0.2, 0.9, 1], size_xy=0.20, wall_h=WALL_H_DEST) 

def spawn_toys():
    ids, types = [], {}
    limit_spawn = SAFE_PICK_MARGIN - 0.04
    for i in range(NUM_TOYS):
        pos = [
            BOX_A_CENTER[0] + np.random.uniform(-limit_spawn, limit_spawn),
            BOX_A_CENTER[1] + np.random.uniform(-limit_spawn, limit_spawn),
            BOX_A_CENTER[2] + 0.1 + np.random.uniform(0, 0.2)
        ]
        if i % 2 == 0:
            oid = p.loadURDF("duck_vhacd.urdf", pos, globalScaling=0.7)
            types[oid] = "duck"
        else:
            col = p.createCollisionShape(p.GEOM_BOX, halfExtents=[0.02]*3)
            vis = p.createVisualShape(p.GEOM_BOX, halfExtents=[0.02]*3, rgbaColor=[np.random.rand(), np.random.rand(), 1, 1])
            oid = p.createMultiBody(0.1, col, vis, basePosition=pos)
            types[oid] = "cube"
        
        p.changeDynamics(oid, -1, lateralFriction=1.2, rollingFriction=0.001)
        ids.append(oid)
    return ids, types

def find_target(toys):
    best_z, best_id, best_pos = -1, None, BOX_A_CENTER
    for t in toys:
        try:
            pos, _ = p.getBasePositionAndOrientation(t)
            if abs(pos[0] - BOX_A_CENTER[0]) < SAFE_PICK_MARGIN and abs(pos[1] - BOX_A_CENTER[1]) < SAFE_PICK_MARGIN:
                if pos[2] > best_z and pos[2] < (BOX_A_CENTER[2] + 0.5):
                    best_z = pos[2]
                    best_pos = pos
                    best_id = t
        except: continue
    return best_pos, best_id

# --- MAIN ---
def main():
    global running
    p.connect(p.GUI) 
    p.setAdditionalSearchPath(pybullet_data.getDataPath())
    p.setGravity(0, 0, -9.8)
    p.resetDebugVisualizerCamera(1.3, 90, -35, [0.5, 0, 0.2])

    create_env()
    robot_id = p.loadURDF("franka_panda/panda.urdf", useFixedBase=True)
    for i, val in enumerate([0, -0.6, 0, -2.5, 0, 2.0, 0.8]): p.resetJointState(robot_id, i, val)
    
    # ATIVA SENSORES DE TORQUE NAS JUNTAS (Importante para calcular energia!)
    for i in range(12):
        p.enableJointForceTorqueSensor(robot_id, i, enableSensor=1)

    toy_ids, toy_types = spawn_toys()
    for _ in range(50): p.stepSimulation() 
    threading.Thread(target=mqtt_worker, daemon=True).start()

    patos_cnt, cubos_cnt = 0, 0
    start_time = time.time()
    down_ori = p.getQuaternionFromEuler([math.pi, 0, 0])

    print("--- SIMULAÇÃO COM MÉTRICAS DE LOG ---")

    try:
        while p.isConnected():
            if time.time() - start_time > TIME_LIMIT: break

            target_pos, target_id = find_target(toy_ids)
            if target_id is None: 
                time.sleep(0.1); p.stepSimulation(); continue

            # === 1. APROXIMAÇÃO ===
            high_pos = [target_pos[0], target_pos[1], SAFE_HEIGHT]
            with data_lock: telemetry_data["fase"] = "Posicionando"
            if not move_smart(robot_id, high_pos, down_ori, steps=50):
                emergency_recover(robot_id); continue

            # === 2. DESCIDA ===
            with data_lock: telemetry_data["fase"] = "Pegando"
            if not move_smart(robot_id, target_pos, down_ori, steps=50):
                emergency_recover(robot_id); continue

            # === 3. PEGAR ===
            for _ in range(20):
                p.setJointMotorControl2(robot_id, 9, p.POSITION_CONTROL, 0, force=800)
                p.setJointMotorControl2(robot_id, 10, p.POSITION_CONTROL, 0, force=800)
                p.stepSimulation()
                update_metrics(robot_id, None) # Conta energia de segurar
                time.sleep(SIM_STEP)
            
            ee_pos = p.getLinkState(robot_id, 11)[0]
            obj_pos, _ = p.getBasePositionAndOrientation(target_id)
            dist = math.sqrt(sum([(a-b)**2 for a,b in zip(ee_pos, obj_pos)]))
            
            if dist < 0.12:
                attach_object(robot_id, target_id)
                with data_lock: telemetry_data["status_garra"] = "TRAVADO"
            else:
                move_smart(robot_id, high_pos, down_ori, steps=30, gripper_val=0.08, check_col=False)
                continue

            # === 4. SUBIDA E LIMPEZA ===
            with data_lock: telemetry_data["fase"] = "Subindo"
            if not move_smart(robot_id, high_pos, down_ori, steps=40, gripper_val=0.0):
                detach_object(); emergency_recover(robot_id); continue
            
            shake_wrist(robot_id)

            # === 5. TRANSPORTE ===
            r_type = toy_types.get(target_id, "cube")
            dest = BOX_B_CENTER if r_type == "duck" else BOX_C_CENTER
            dest_high = [dest[0], dest[1], SAFE_HEIGHT]
            
            with data_lock: telemetry_data["fase"] = "Levando"
            if not move_smart(robot_id, dest_high, down_ori, steps=60, gripper_val=0.0):
                detach_object(); emergency_recover(robot_id); continue

            # === 6. SOLTAR ===
            with data_lock: telemetry_data["fase"] = "Soltando"
            drop_pos = [dest[0], dest[1], 0.35]
            if not move_smart(robot_id, drop_pos, down_ori, steps=40, gripper_val=0.0):
                 detach_object(); emergency_recover(robot_id); continue

            detach_object()
            
            p.setJointMotorControl2(robot_id, 9, p.POSITION_CONTROL, 0.08, force=800)
            p.setJointMotorControl2(robot_id, 10, p.POSITION_CONTROL, 0.08, force=800)
            for _ in range(10): 
                p.stepSimulation(); update_metrics(robot_id, None)
            
            shake_wrist(robot_id)

            move_smart(robot_id, dest_high, down_ori, steps=30, gripper_val=0.08, check_col=False)

            if r_type == "duck": patos_cnt += 1
            else: cubos_cnt += 1
            if target_id in toy_ids: toy_ids.remove(target_id)
            with data_lock:
                telemetry_data["patos_guardados"] = patos_cnt
                telemetry_data["cubos_guardados"] = cubos_cnt

    except KeyboardInterrupt: pass
    finally: running = False

if __name__ == "__main__":
    main()