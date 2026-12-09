from pymavlink import mavutil

def configurar_parametro(vehicle, nome_parametro, valor):
    """
    Envia o comando MAVLink direto (PARAM_SET) sem travar o DroneKit
    tentando baixar a lista inteira de parâmetros.
    """
    msg = vehicle.message_factory.param_set_encode(
        0, 0,
        nome_parametro.encode('utf-8') if isinstance(nome_parametro, str) else nome_parametro,
        float(valor),
        mavutil.mavlink.MAV_PARAM_TYPE_REAL32
    )
    vehicle.send_mavlink(msg)
    vehicle.flush()

def enviar_velocidade(vehicle, velocity_x, velocity_y, velocity_z, yaw_rate=0.0):
    """
    Move o veículo especificando velocidades (m/s) e taxa de rotação (rad/s).
    velocity_x: positivo = frente / negativo = trás
    velocity_y: positivo = direita / negativo = esquerda
    velocity_z: positivo = baixo (descida) / negativo = cima (subida)
    yaw_rate: positivo = gira direita (horário) / negativo = gira esquerda (anti-horário)
    """
    msg = vehicle.message_factory.set_position_target_local_ned_encode(
        0,       # time_boot_ms (não usado)
        0, 0,    # target_system, target_component
        mavutil.mavlink.MAV_FRAME_BODY_NED, # Referencial: Baseado na frente do drone
        0b0000011111000111, # Máscara: Usa velocidade e Yaw Rate (para travar ou girar o eixo Z)
        0, 0, 0, # Posições X, Y, Z (ignoradas)
        velocity_x, velocity_y, velocity_z, # Velocidades X, Y, Z (m/s)
        0, 0, 0, # Acelerações (ignoradas)
        0, yaw_rate)    # Yaw (ignorado), Yaw rate
        
    vehicle.send_mavlink(msg)
    vehicle.flush()

def enviar_posicao_xy_velocidade_z(vehicle, norte_x, leste_y, baixo_z, vel_z, yaw_rad=None):
    """
    Trava a posição horizontal (Norte, Leste) em LOCAL_NED e comanda descida vertical
    via SubMode PosVelAccel do ArduPilot (vx=0, vy=0, vz=vel_z).
    """
    if yaw_rad is None:
        type_mask = 0b0000110111000000  # Pos + Vel usados; Acc, Yaw e YawRate ignorados
        yaw_cmd = 0.0
    else:
        type_mask = 0b0000100111000000  # Pos + Vel + Yaw travado; Acc e YawRate ignorados
        yaw_cmd = yaw_rad

    msg = vehicle.message_factory.set_position_target_local_ned_encode(
        0,       # time_boot_ms
        0, 0,    # target_system, target_component
        mavutil.mavlink.MAV_FRAME_LOCAL_NED,
        type_mask,
        norte_x, leste_y, baixo_z,
        0.0, 0.0, vel_z,
        0.0, 0.0, 0.0,
        yaw_cmd, 0.0
    )
    vehicle.send_mavlink(msg)
    vehicle.flush()

def ir_para_posicao_local(vehicle, frente_x, direita_y, baixo_z):
    """
    Move o drone para uma posição X, Y, Z (em metros) relativa ao ponto de decolagem.
    Referencial LOCAL_NED:
    frente_x: Positivo é Norte (Frente no Gazebo)
    direita_y: Positivo é Leste (Direita no Gazebo)
    baixo_z: Positivo é para BAIXO, negativo é para CIMA (Ex: -5.0 sobe 5m)
    """
    yaw_atual = vehicle.attitude.yaw
    
    # 0b0000101111111000 = Máscara para ignorar velocidade e aceleração, mas USAR o Yaw (Bit 10 zerado)
    msg = vehicle.message_factory.set_position_target_local_ned_encode(
        0,       # time_boot_ms
        0, 0,    # target_system, target_component
        mavutil.mavlink.MAV_FRAME_LOCAL_NED, 
        0b0000101111111000, 
        frente_x, direita_y, baixo_z, 
        0, 0, 0, # Velocidades (ignoradas)
        0, 0, 0, # Acelerações (ignoradas)
        yaw_atual, 0)    # Yaw e Yaw rate
        
    vehicle.send_mavlink(msg)
    vehicle.flush()

def girar_drone(vehicle, angulo_graus):
    """
    Gira o drone para um ângulo absoluto (0 a 360).
    Utilizado para bagunçar a rotação antes da fase 2 provar que funciona.
    """
    if angulo_graus < 0:
        angulo_graus += 360
        
    msg = vehicle.message_factory.command_long_encode(
        0, 0,    # target system, target component
        mavutil.mavlink.MAV_CMD_CONDITION_YAW, # command
        0,       # confirmation
        angulo_graus, # param 1, yaw in degrees
        0,       # param 2, yaw speed deg/s
        1,       # param 3, direction -1 ccw, 1 cw
        0,       # param 4, relative offset 1, absolute angle 0
        0, 0, 0) # param 5 ~ 7 not used
        
    vehicle.send_mavlink(msg)
    vehicle.flush()