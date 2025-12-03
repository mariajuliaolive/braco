import pybullet as p
import pybullet_data
import time
import numpy as np
import threading
import json
import paho.mqtt.client as mqtt
import math

# --- CONFIGURAÇÕES ---
MQTT_BROKER = "broker.hivemq.com"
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

# --- VARIÁVEIS GLOBAIS DE CONTROLE ---
cid_grip = None 
box_ids = [] 
running = True
data_lock = threading.Lock()

# Dicionário para acumular os cálculos brutos da física
metrics = {
    "energy_joules": 0.0,            # Acumulador de energia
    "position_error_accum": 0.0,     # Acumulador de erro de distância
    "error_sample_count": 0,         # Contador de amostras para média
    "max_overshoot_rad": 0.0,        # Maior desvio angular registrado
    "last_stabilization_time_s": 0.0 # Último tempo medido para parar
}

# Dicionário final que será enviado ao Node-RED
telemetry_data = {
    "tempo_restante": 0, 
    "fase": "Iniciando", 
    "patos_guardados": 0, 
    "cubos_guardados": 0,
    "status": "OK",
    # As 4 métricas solicitadas:
    "erro_medio": 0.0, 
    "energia_total": 0.0,
    "angulo_overshoot": 0.0, 
    "tempo_estabilizacao": 0.0
}

# --- FUNÇÕES MQTT ---
def on_connect(client, userdata, flags, rc, properties=None):
    if rc == 0:
        print(f"\n[MQTT] Conectado ao broker: {MQTT_BROKER}")
        print(f"[MQTT] Tópico: {MQTT_TOPIC}\n")
    else:
        print(f"\n[MQTT] Erro de conexão: {rc}\n")

def mqtt_worker():
    """Thread dedicada para enviar dados ao Node-RED sem travar a simulação"""
    global running
    client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, "Robot_Arm_Logger")
    client.on_connect = on_connect
    
    try:
        client.connect(MQTT_BROKER, 1883, 60)
        client.loop_start()
    except Exception as e:
        print(f"[MQTT] Falha ao conectar: {e}")
        return

    last_send_time = 0
    while running:
        # Envia a cada 0.5 segundos para não sobrecarregar
        if time.time() - last_send_time > 0.5:
            try:
                with data_lock:
                    # 1. Cálculo do Erro Médio
                    if metrics["error_sample_count"] > 0:
                        avg_error = metrics["position_error_accum"] / metrics["error_sample_count"]
                        telemetry_data["erro_medio"] = round(avg_error, 5)
                    
                    # 2. Energia Total
                    telemetry_data["energia_total"] = round(metrics["energy_joules"], 2)
                    
                    # 3. Overshoot Máximo
                    telemetry_data["angulo_overshoot"] = round(metrics["max_overshoot_rad"], 5)
                    
                    # 4. Tempo de Estabilização
                    telemetry_data["tempo_estabilizacao"] = round(metrics["last_stabilization_time_s"], 3)
                    
                    # Prepara JSON
                    payload = json.dumps(telemetry_data, ensure_ascii=False)
                
                info = client.publish(MQTT_TOPIC, payload)
                last_send_time = time.time()
            except Exception as e: 
                print(f"[MQTT] Erro no loop: {e}")
        time.sleep(0.1)
    
    client.loop_stop()

# --- FÍSICA E CÁLCULO DE MÉTRICAS ---

def update_metrics_physics(robot_id, target_joint_positions=None):
    """Calcula energia instantânea e overshoot a cada passo da simulação"""
    joint_indices = list(range(7)) # Juntas do braço (exclui a garra)
    states = p.getJointStates(robot_id, joint_indices)
    
    current_energy_step = 0.0
    current_max_overshoot = 0.0
    
    for i, state in enumerate(states):
        # state[0] = posição, state[1] = velocidade, state[3] = torque aplicado
        current_pos = state[0]
        current_vel = state[1]
        current_torque = state[3] 
        
        # Métrica Energia: Potência (Watts) = Torque * Velocidade Angular
        # Energia (Joules) = Potência * Tempo do passo
        power = abs(current_torque * current_vel)
        current_energy_step += power * SIM_STEP
        
        # Métrica Overshoot: Diferença entre onde a junta está e onde o PID mandou ela ir
        if target_joint_positions:
            deviation = abs(current_pos - target_joint_positions[i])
            if deviation > current_max_overshoot: 
                current_max_overshoot = deviation

    # Atualiza globais
    metrics["energy_joules"] += current_energy_step
    
    # Mantém registro do pior overshoot observado na simulação inteira
    if current_max_overshoot > metrics["max_overshoot_rad"]:
        metrics["max_overshoot_rad"] = current_max_overshoot

def measure_stabilization(robot_id):
    """Mede quanto tempo o robô leva para parar totalmente após um movimento"""
    start_stab_time = time.time()
    joint_indices = list(range(7))
    
    # Loop de espera até a velocidade cair
    while True:
        states = p.getJointStates(robot_id, joint_indices)
        # Pega a velocidade máxima entre todas as juntas
        max_vel = max([abs(s[1]) for s in states])
        
        # Se a velocidade for quase zero ou passar de 2 segundos (timeout)
        if max_vel < 0.01 or (time.time() - start_stab_time) > 2.0: 
            break
            
        p.stepSimulation()
        # Nota: Não chamamos update_metrics aqui para não "sujar" o cálculo de overshoot 
        # com micro-vibrações de parada, mas poderíamos somar a energia de "freio".
        time.sleep(SIM_STEP)
        
    metrics["last_stabilization_time_s"] = time.time() - start_stab_time

def check_collision(robot_id):
    for link in range(6, 12):
        for b_id in box_ids:
            pts = p.getContactPoints(bodyA=robot_id, linkIndexA=link, bodyB=b_id)
            if pts: return True
    return False

def emergency_recover(robot_id):
    print(">>> COLISÃO DETECTADA! Iniciando recuperação...")
    with data_lock: telemetry_data["status"] = "COLISÃO"
    curr = p.getLinkState(robot_id, 11)[0]
    escape = [curr[0], curr[1], 0.7]
    move_smart(robot_id, escape, p.getQuaternionFromEuler([math.pi,0,0]), steps=30, check_col=False)
    move_smart(robot_id, [0.5, 0, 0.7], p.getQuaternionFromEuler([math.pi,0,0]), steps=30, check_col=False)
    with data_lock: telemetry_data["status"] = "OK"

def move_smart(robot_id, target_pos, target_ori, steps=60, gripper_val=0.08, check_col=True):
    joint_indices = list(range(7))
    # Cinemática Inversa para achar os ângulos alvo
    target_joints = p.calculateInverseKinematics(robot_id, 11, target_pos, target_ori)[:7]
    start_joints = [p.getJointState(robot_id, i)[0] for i in joint_indices]
    
    success = True
    
    for s in range(steps):
        if check_col and check_collision(robot_id): 
            success = False
            break 
            
        # Interpolação Linear (caminho suave)
        alpha = (s + 1) / steps
        interp = [start + alpha * (targ - start) for start, targ in zip(start_joints, target_joints)]
        
        # Manda o comando para os motores
        p.setJointMotorControlArray(robot_id, joint_indices, p.POSITION_CONTROL, targetPositions=interp, forces=[600]*7)
        # Controle da garra (dedos)
        p.setJointMotorControl2(robot_id, 9, p.POSITION_CONTROL, targetPosition=gripper_val, force=800)
        p.setJointMotorControl2(robot_id, 10, p.POSITION_CONTROL, targetPosition=gripper_val, force=800)
        
        p.stepSimulation()
        
        # --- CÁLCULO DAS MÉTRICAS EM TEMPO REAL ---
        update_metrics_physics(robot_id, interp)
        
        # Métrica Erro de Posição: Distância Cartesiana (Euclidiana) entre Real e Alvo
        curr_ee = p.getLinkState(robot_id, 11)[0]
        dist_to_target = math.sqrt(sum([(a-b)**2 for a,b in zip(curr_ee, target_pos)]))
        metrics["position_error_accum"] += dist_to_target
        metrics["error_sample_count"] += 1
        # ------------------------------------------

        time.sleep(SIM_STEP)
    
    # Após o movimento terminar, mede quanto tempo demora para estabilizar
    measure_stabilization(robot_id)
    return success

# --- FUNÇÕES AUXILIARES DE ROBÓTICA ---
def shake_wrist(robot_id):
    """Movimento de sacudir para soltar peças presas"""
    shakes = [2.5, 0.5, 2.5, 0.5, 1.5]
    joint_indices = list(range(7))
    current_joints = [p.getJointState(robot_id, i)[0] for i in joint_indices]
    for val in shakes:
        current_joints[6] = val 
        p.setJointMotorControlArray(robot_id, joint_indices, p.POSITION_CONTROL, targetPositions=current_joints, forces=[500]*7)
        for _ in range(5): p.stepSimulation(); update_metrics_physics(robot_id, current_joints)
        time.sleep(0.02)

def attach_object(robot_id, obj_id):
    global cid_grip
    if cid_grip is not None: return False
    cid_grip = p.createConstraint(robot_id, 11, obj_id, -1, p.JOINT_FIXED, [0,0,0], [0,0,0], [0,0,0])
    p.changeConstraint(cid_grip, maxForce=500)
    return True

def detach_object():
    global cid_grip
    if cid_grip is not None: p.removeConstraint(cid_grip); cid_grip = None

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
        pos = [BOX_A_CENTER[0] + np.random.uniform(-limit_spawn, limit_spawn), BOX_A_CENTER[1] + np.random.uniform(-limit_spawn, limit_spawn), BOX_A_CENTER[2] + 0.1 + np.random.uniform(0, 0.2)]
        if i % 2 == 0: oid = p.loadURDF("duck_vhacd.urdf", pos, globalScaling=0.7); types[oid] = "duck"
        else:
            col = p.createCollisionShape(p.GEOM_BOX, halfExtents=[0.02]*3)
            vis = p.createVisualShape(p.GEOM_BOX, halfExtents=[0.02]*3, rgbaColor=[np.random.rand(), np.random.rand(), 1, 1])
            oid = p.createMultiBody(0.1, col, vis, basePosition=pos); types[oid] = "cube"
        p.changeDynamics(oid, -1, lateralFriction=1.2, rollingFriction=0.001)
        ids.append(oid)
    return ids, types

def find_target(toys):
    best_z, best_id, best_pos = -1, None, BOX_A_CENTER
    for t in toys:
        try:
            pos, _ = p.getBasePositionAndOrientation(t)
            if abs(pos[0] - BOX_A_CENTER[0]) < SAFE_PICK_MARGIN and abs(pos[1] - BOX_A_CENTER[1]) < SAFE_PICK_MARGIN:
                if pos[2] > best_z and pos[2] < (BOX_A_CENTER[2] + 0.5): best_z = pos[2]; best_pos = pos; best_id = t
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
    for i in range(12): p.enableJointForceTorqueSensor(robot_id, i, enableSensor=1)
    toy_ids, toy_types = spawn_toys()
    for _ in range(50): p.stepSimulation() 
    
    # Inicia MQTT
    threading.Thread(target=mqtt_worker, daemon=True).start()

    patos_cnt, cubos_cnt = 0, 0
    start_time = time.time()
    down_ori = p.getQuaternionFromEuler([math.pi, 0, 0])
    print("--- SIMULAÇÃO INICIADA COM TELEMETRIA COMPLETA ---")

    try:
        while p.isConnected():
            if time.time() - start_time > TIME_LIMIT: break
            
            # Atualiza tempo restante no display
            with data_lock: telemetry_data["tempo_restante"] = int(TIME_LIMIT - (time.time() - start_time))

            target_pos, target_id = find_target(toy_ids)
            if target_id is None: time.sleep(0.1); p.stepSimulation(); continue

            high_pos = [target_pos[0], target_pos[1], SAFE_HEIGHT]
            
            with data_lock: telemetry_data["fase"] = "Posicionando"
            if not move_smart(robot_id, high_pos, down_ori, steps=50): emergency_recover(robot_id); continue

            with data_lock: telemetry_data["fase"] = "Pegando"
            if not move_smart(robot_id, target_pos, down_ori, steps=50): emergency_recover(robot_id); continue

            # Fecha Garra
            for _ in range(20):
                p.setJointMotorControl2(robot_id, 9, p.POSITION_CONTROL, 0, force=800)
                p.setJointMotorControl2(robot_id, 10, p.POSITION_CONTROL, 0, force=800)
                p.stepSimulation(); update_metrics_physics(robot_id, None); time.sleep(SIM_STEP)
            
            ee_pos = p.getLinkState(robot_id, 11)[0]; obj_pos, _ = p.getBasePositionAndOrientation(target_id)
            if math.sqrt(sum([(a-b)**2 for a,b in zip(ee_pos, obj_pos)])) < 0.12:
                attach_object(robot_id, target_id); 
                with data_lock: telemetry_data["status"] = "CARGA PRESA"
            else:
                move_smart(robot_id, high_pos, down_ori, steps=30, gripper_val=0.08, check_col=False); continue

            with data_lock: telemetry_data["fase"] = "Subindo"
            if not move_smart(robot_id, high_pos, down_ori, steps=40, gripper_val=0.0): detach_object(); emergency_recover(robot_id); continue
            shake_wrist(robot_id)

            r_type = toy_types.get(target_id, "cube")
            dest = BOX_B_CENTER if r_type == "duck" else BOX_C_CENTER
            dest_high = [dest[0], dest[1], SAFE_HEIGHT]
            
            with data_lock: telemetry_data["fase"] = "Levando"
            if not move_smart(robot_id, dest_high, down_ori, steps=60, gripper_val=0.0): detach_object(); emergency_recover(robot_id); continue

            with data_lock: telemetry_data["fase"] = "Soltando"
            drop_pos = [dest[0], dest[1], 0.35]
            if not move_smart(robot_id, drop_pos, down_ori, steps=40, gripper_val=0.0): detach_object(); emergency_recover(robot_id); continue
            detach_object()
            
            # Abre Garra
            p.setJointMotorControl2(robot_id, 9, p.POSITION_CONTROL, 0.08, force=800)
            p.setJointMotorControl2(robot_id, 10, p.POSITION_CONTROL, 0.08, force=800)
            for _ in range(10): p.stepSimulation(); update_metrics_physics(robot_id, None)
            
            shake_wrist(robot_id)
            move_smart(robot_id, dest_high, down_ori, steps=30, gripper_val=0.08, check_col=False)

            if r_type == "duck": patos_cnt += 1
            else: cubos_cnt += 1
            if target_id in toy_ids: toy_ids.remove(target_id)
            
            with data_lock: 
                telemetry_data["patos_guardados"] = patos_cnt
                telemetry_data["cubos_guardados"] = cubos_cnt
                telemetry_data["status"] = "OK"

    except KeyboardInterrupt: pass
    finally: running = False

if __name__ == "__main__":
    main()
