# visao/rastreador.py
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, CameraInfo
from cv_bridge import CvBridge
import cv2
import os
import time
from ultralytics import YOLO

# Importa a função de movimento que criamos
from controle_voo.movimento import enviar_velocidade

class RastreadorYOLO(Node):
    def __init__(self, vehicle, logger=None, mostrar_janela=True, teste2_logger=None):
        super().__init__('rastreador_yolo')
        self.vehicle = vehicle
        self.logger = logger
        self.teste2_logger = teste2_logger
        self.mostrar_janela = mostrar_janela
        self.bridge = CvBridge()
        
        # 1. Carrega o modelo YOLO da Fase 1 (Melhor treinado: YOLO26n - mAP50-95 de 75.68%)
        caminho_modelo = os.path.join(os.path.dirname(__file__), '..', '..', 'modelos_IA', 'YOLO26n_Armadilha_TCC', 'weights', 'best.pt')
        self.get_logger().info(f"Carregando modelo YOLO de: {caminho_modelo}")
        self.yolo = YOLO(caminho_modelo)
        
        # 2. Configurações de Controle (Controlador PD em Cascata)
        # Kp com valor 0.4 (evita chegar muito rápido)
        # Kd com valor de 0.01 para agir como um compensador de latência visual extremamente fino.
        self.kp = 0.4  
        self.kd = 0.01 
        
        self.erro_x_anterior = 0.0
        self.erro_y_anterior = 0.0
        self.ultimo_tempo = None
        self.ultimo_log_headless = 0.0
        self.descendo = False # Estado da histerese de descida
        
        self.zona_segura = 0.4  # 40% do centro da tela (Retângulo interno)
        self.limite_fuga = 0.6  # 60% do centro da tela (Retângulo externo / histerese)
        self.velocidade_descida = 1.5  # m/s
        
        # Métricas de Validação Científica (Teste 3: Histerese e Retenção no FOV)
        self.max_afastamento_fov_pct = 0.0   # Maior afastamento do centro até a borda (0 a 100%)
        self.saiu_fisicamente_fov = False    # True apenas se a armadilha cruzar a borda física (> 100%)
        self.bloqueios_histerese = 0         # Quantas vezes a descida pausou para recentralizar
        
        # 3. Configurações de Perda de Alvo e Varredura de Busca (Fase 1)
        self.tempo_inicio_sem_alvo = None
        self.tempo_espera_parado = 2.5       # Segundos aguardando parado sem se mexer antes de iniciar busca ativa
        self.tempo_inicio_busca = None
        self.vel_busca_horizontal = 0.4      # Velocidade nos eixos X e Y durante varredura (m/s)
        self.vel_busca_vertical = 0.25       # Velocidade no eixo Z durante varredura (m/s)
        
        # 4. Configurações do Filtro EKF
        self.usar_filtro = True
        if self.usar_filtro:
            from visao.filtro import FiltroAlvoEKF
            self.filtro = FiltroAlvoEKF(dt_inicial=0.1)
            
        # Parâmetros intrínsecos dinâmicos da câmera 
        # Esses valores são iniciados com valores padrão da SIYI A8 mini, mas atualizados pelo ROS2
        self.fx = 1124.0
        self.fy = 1124.0
        self.cx = 960.0
        self.cy = 540.0
        
        # 4. Inscreve no tópico da câmera do Gazebo
        self.subscription = self.create_subscription(
            Image, '/camera/image', self.image_callback, 10
        )
        
        # 5. Inscreve no tópico de CameraInfo para pegar os parâmetros em tempo real (Ponto 2)
        self.info_subscription = self.create_subscription(
            CameraInfo, '/camera/camera_info', self.camera_info_callback, 10
        )
        
        self.nome_janela = "Visao VANT - Descida em Funil"
        if self.mostrar_janela:
            cv2.namedWindow(self.nome_janela, cv2.WINDOW_AUTOSIZE)
        self.get_logger().info("Nó de rastreamento iniciado! Procurando armadilha...")

    def camera_info_callback(self, msg):
        # A matriz K é 3x3: [fx, 0, cx, 0, fy, cy, 0, 0, 1]
        self.fx = msg.k[0]
        self.cx = msg.k[2]
        self.fy = msg.k[4]
        self.cy = msg.k[5]

    def image_callback(self, msg):
        # --- CÁLCULO DE TEMPO (dt) e LIMITADOR DE 20 FPS ---
        tempo_atual = time.time()
        if self.ultimo_tempo is not None:
            if (tempo_atual - self.ultimo_tempo) < 0.05:
                return # Ignora o frame para manter ~20 FPS
            dt = tempo_atual - self.ultimo_tempo
        else:
            dt = 0.05
        self.ultimo_tempo = tempo_atual
        
        # Converte ROS para OpenCV
        cv_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        altura_img, largura_img, _ = cv_image.shape
        
        # Verifica a altitude atual
        altitude = max(0.1, self.vehicle.location.global_relative_frame.alt) # Evita divisão por zero
        if altitude <= 2.0:
            self.get_logger().info("Altitude de 2 metros atingida! Parando o VANT para a Fase 2.")
            enviar_velocidade(self.vehicle, 0.0, 0.0, 0.0) # Zera as velocidades
            raise SystemExit # Encerra o loop do ROS para a próxima fase do projeto
            
        # Roda o YOLO na imagem ORIGINAL (antes de desenharmos qualquer coisa por cima)
        resultados = self.yolo.predict(cv_image, verbose=False, conf=0.7)
        
        # Parâmetros Intrínsecos da Câmera do Gazebo (Pinhole Model) obtidos via Tópico ROS2
        cx = self.cx
        cy = self.cy
        fx = self.fx
        fy = self.fy
        
        # --- DESENHO DAS ZONAS (HUD Visão) - IBVS ---
        # Agora desenhamos as zonas baseadas na PROPORÇÃO DA TELA (Pixels), garantindo que o alvo nunca saia do FOV
        dx_segura = int(self.zona_segura * largura_img / 2)
        dy_segura = int(self.zona_segura * altura_img / 2)
        pt1_segura = (int(cx) - dx_segura, int(cy) - dy_segura)
        pt2_segura = (int(cx) + dx_segura, int(cy) + dy_segura)
        cv2.rectangle(cv_image, pt1_segura, pt2_segura, (100, 255, 100), 1) # Verde Claro
        cv2.putText(cv_image, "Zona Segura (40%)", (pt1_segura[0] + 8, pt1_segura[1] + 20),
                    cv2.FONT_HERSHEY_DUPLEX, 0.5, (100, 255, 100), 1, cv2.LINE_AA)
        
        dx_fuga = int(self.limite_fuga * largura_img / 2)
        dy_fuga = int(self.limite_fuga * altura_img / 2)
        pt1_fuga = (int(cx) - dx_fuga, int(cy) - dy_fuga)
        pt2_fuga = (int(cx) + dx_fuga, int(cy) + dy_fuga)
        cv2.rectangle(cv_image, pt1_fuga, pt2_fuga, (0, 165, 255), 1) # Laranja
        cv2.putText(cv_image, "Limite de Fuga (60%)", (pt1_fuga[0] + 8, pt1_fuga[1] + 20),
                    cv2.FONT_HERSHEY_DUPLEX, 0.5, (0, 165, 255), 1, cv2.LINE_AA)
        
        # Desenha uma cruz no centro exato da imagem
        cv2.drawMarker(cv_image, (int(cx), int(cy)), (255, 255, 255), markerType=cv2.MARKER_CROSS, markerSize=14, thickness=1)
        cv2.putText(cv_image, "MIRA", (int(cx) + 10, int(cy) - 8),
                    cv2.FONT_HERSHEY_DUPLEX, 0.45, (255, 255, 255), 1, cv2.LINE_AA)

        texto_status = ""
        erro_xy_m = None
        afastamento_pct_log = None
        
        if len(resultados[0].boxes) > 0:
            # Reseta temporizadores de perda de alvo e varredura de busca
            self.tempo_inicio_sem_alvo = None
            self.tempo_inicio_busca = None
            
            # Pega as coordenadas da primeira caixa detectada
            box = resultados[0].boxes[0].xyxy[0].cpu().numpy()
            x1, y1, x2, y2 = map(int, box)
            
            # Confiança da detecção
            conf_val = float(resultados[0].boxes[0].conf[0].item()) if hasattr(resultados[0].boxes[0], 'conf') and len(resultados[0].boxes[0].conf) > 0 else 0.95
            
            # Desenha a caixa na tela com rótulo
            cv2.rectangle(cv_image, (x1, y1), (x2, y2), (0, 255, 0), 2)
            cv2.putText(cv_image, f"armadilha: {conf_val:.2f}", (x1, max(22, y1 - 8)),
                        cv2.FONT_HERSHEY_DUPLEX, 0.5, (0, 255, 0), 1, cv2.LINE_AA)
            
            # Calcula o centro bruto da gaiola em pixels
            centro_gaiola_x = (x1 + x2) / 2.0
            centro_gaiola_y = (y1 + y2) / 2.0
            cv2.circle(cv_image, (int(centro_gaiola_x), int(centro_gaiola_y)), 5, (0, 0, 255), -1)
            cv2.putText(cv_image, "Centroide YOLO (com jitter)", (int(centro_gaiola_x) + 8, int(centro_gaiola_y) - 6),
                        cv2.FONT_HERSHEY_DUPLEX, 0.42, (0, 0, 255), 1, cv2.LINE_AA)
            
            # PBVS: Conversão de Píxeis para METROS FÍSICOS (Z-Depth)
            x_m = (centro_gaiola_x - cx) * altitude / fx
            y_m = (centro_gaiola_y - cy) * altitude / fy
            
            # --- FILTRO EKF NO ESPAÇO 3D (PBVS) ---
            # O Filtro de Kalman é acionado APENAS durante a detecção ativa pelo YOLO
            if self.usar_filtro:
                x_m_filtrado, y_m_filtrado = self.filtro.atualizar(x_m, y_m, dt)
                if x_m_filtrado is not None:
                    # Projeta o ponto 3D filtrado de volta para 2D (Pixels) para mostrar na tela
                    pixel_x_filtrado = int((x_m_filtrado * fx / altitude) + cx)
                    pixel_y_filtrado = int((y_m_filtrado * fy / altitude) + cy)
                    cv2.circle(cv_image, (pixel_x_filtrado, pixel_y_filtrado), 6, (255, 150, 0), -1)
                    cv2.circle(cv_image, (pixel_x_filtrado, pixel_y_filtrado), 6, (255, 255, 255), 1)
                    cv2.putText(cv_image, "Posicao Filtrada EKF", (pixel_x_filtrado + 10, pixel_y_filtrado + 8),
                                cv2.FONT_HERSHEY_DUPLEX, 0.45, (255, 150, 0), 1, cv2.LINE_AA)
            else:
                x_m_filtrado, y_m_filtrado = x_m, y_m
                
            # Se temos uma coordenada válida em metros
            if x_m_filtrado is not None and y_m_filtrado is not None:
                # --- MATEMÁTICA DO CONTROLE (PBVS) ---
                # O erro agora é a própria distância em metros!
                erro_x = x_m_filtrado
                erro_y = y_m_filtrado
                
                # Derivada (Taxa de variação do erro físico, ou seja, m/s)
                derivada_x = (erro_x - self.erro_x_anterior) / dt
                derivada_y = (erro_y - self.erro_y_anterior) / dt
                
                self.erro_x_anterior = erro_x
                self.erro_y_anterior = erro_y
                
                # Câmera apontando pela asa ESQUERDA (Gimbal -90):
                # Erro X da imagem (Esquerda/Direita) controla o eixo X do Drone (Frente/Trás)
                vel_x = (erro_x * self.kp + derivada_x * self.kd)
                
                # Erro Y da imagem (Cima/Baixo) controla o eixo Y do Drone (Lados)
                vel_y = (erro_y * self.kp + derivada_y * self.kd)
                
                # Limite de segurança para evitar movimentos muito agressivos
                max_vel = 1.5
                vel_x = max(-max_vel, min(max_vel, vel_x))
                vel_y = max(-max_vel, min(max_vel, vel_y))
                
                # Lógica de Histerese IBVS (Proporção da Tela)
                erro_pixel_norm_x = (erro_x * fx / altitude) / (largura_img / 2.0)
                erro_pixel_norm_y = (erro_y * fy / altitude) / (altura_img / 2.0)
                
                # Métricas do Teste 3: Monitora o afastamento contínuo em relação à borda física (100%)
                afastamento_pct = max(abs(erro_pixel_norm_x), abs(erro_pixel_norm_y)) * 100.0
                if afastamento_pct > self.max_afastamento_fov_pct:
                    self.max_afastamento_fov_pct = afastamento_pct
                if afastamento_pct >= 100.0:
                    self.saiu_fisicamente_fov = True
                
                erro_norm_fuga = max(abs(erro_pixel_norm_x) / self.limite_fuga, abs(erro_pixel_norm_y) / self.limite_fuga)
                erro_norm_segura = max(abs(erro_pixel_norm_x) / self.zona_segura, abs(erro_pixel_norm_y) / self.zona_segura)
                
                if self.descendo:
                    if erro_norm_fuga > 1.0: # Saiu do limite de fuga ótico
                        self.descendo = False
                        self.bloqueios_histerese += 1
                else:
                    if erro_norm_segura < 1.0: # Entrou totalmente na zona segura ótica
                        self.descendo = True
                        
                if self.descendo:
                    # Alinhamento mapeado da borda de fuga (1.0) até o centro (0.0)
                    alinhamento = max(0.0, 1.0 - erro_norm_fuga)
                    vel_z_base = self.velocidade_descida * max(0.2, alinhamento)
                    
                    # Fator de frenagem estendido (diminui a velocidade vertical entre 6m e 2m para dissipar inércia de altas velocidades)
                    if altitude <= 6.0:
                        # Mapeia linearmente: 6.0m -> fator 1.0 (100%), 2.0m -> fator 0.0
                        fator_frenagem = (altitude - 2.0) / (6.0 - 2.0)
                        # Limitamos o fator em 0.1 (10%) para garantir que ele rasteje bem suave no metro final
                        fator_frenagem = max(0.1, min(1.0, fator_frenagem)) 
                    else:
                        fator_frenagem = 1.0
                        
                    vel_z = vel_z_base * fator_frenagem
                    
                    texto_status = f"DESCENDO (Vz: {vel_z:.2f} m/s) Alinhado: {(alinhamento*100):.0f}%"
                    cor = (0, 255, 0)
                else:
                    vel_z = 0.0
                    texto_status = f"ALINHANDO FÍSICO ErroNorm: {erro_norm_segura:.1f}"
                    cor = (0, 165, 255)
                    
                # Envia o comando para os motores
                enviar_velocidade(self.vehicle, vel_x, vel_y, vel_z)
                erro_xy_m = (erro_x**2 + erro_y**2)**0.5
                afastamento_pct_log = afastamento_pct
                if self.logger:
                    self.logger.registrar(
                        fase='FASE 1: MACRO',
                        etapa='DESCIDA FUNIL' if self.descendo else 'BLOQUEIO HISTERESE',
                        altitude=altitude,
                        erro_x=erro_x,
                        erro_y=erro_y,
                        erro_yaw_deg=None,
                        vel_x=vel_x,
                        vel_y=vel_y,
                        vel_z=vel_z,
                        yaw_rate=0.0,
                        afastamento_fov_pct=afastamento_pct,
                        descendo=self.descendo,
                        bloqueios=self.bloqueios_histerese,
                        ekf_ativo=self.usar_filtro
                    )
                if self.teste2_logger:
                    self.teste2_logger.registrar(
                        fase='FASE 1: MACRO',
                        etapa='DESCIDA FUNIL' if self.descendo else 'BLOQUEIO HISTERESE',
                        altitude_m=altitude,
                        vehicle=self.vehicle,
                        oclusao_ativa=False,
                        visivel_yolo=True,
                        ekf_predizendo=False,
                        erro_x_bruto_m=x_m,
                        erro_y_bruto_m=y_m,
                        erro_x_ekf_m=erro_x,
                        erro_y_ekf_m=erro_y,
                        vel_x=vel_x,
                        vel_y=vel_y,
                        vel_z=vel_z,
                    )
                
                cv2.putText(cv_image, f"Alt: {altitude:.1f}m | {texto_status}", (20, 40), 
                            cv2.FONT_HERSHEY_DUPLEX, 0.65, cor, 1, cv2.LINE_AA)
            else:
                enviar_velocidade(self.vehicle, 0.0, 0.0, 0.0)
                if self.logger:
                    self.logger.registrar(
                        fase='FASE 1: MACRO',
                        etapa='FILTRANDO PONTO INICIAL',
                        altitude=altitude,
                        erro_x=None,
                        erro_y=None,
                        erro_yaw_deg=None,
                        vel_x=0.0,
                        vel_y=0.0,
                        vel_z=0.0,
                        yaw_rate=0.0,
                        afastamento_fov_pct=0.0,
                        descendo=False,
                        bloqueios=self.bloqueios_histerese,
                        ekf_ativo=self.usar_filtro
                    )
                texto_status = "FILTRANDO PONTO INICIAL..."
                cv2.putText(cv_image, f"Alt: {altitude:.1f}m | {texto_status}", (20, 40), 
                            cv2.FONT_HERSHEY_DUPLEX, 0.65, (0, 165, 255), 1, cv2.LINE_AA)
        else:
            # Nenhum alvo detectado pelo YOLO!
            # 1. Filtro de Kalman NÃO é usado sem detecção (reseta o filtro para evitar velocidade residual)
            if self.usar_filtro:
                self.filtro.reset()
                
            self.erro_x_anterior = 0.0
            self.erro_y_anterior = 0.0
            self.descendo = False
            
            # 2. Gerencia o temporizador de ausência de alvo
            if self.tempo_inicio_sem_alvo is None:
                self.tempo_inicio_sem_alvo = tempo_atual
                
            tempo_sem_alvo = tempo_atual - self.tempo_inicio_sem_alvo
            
            # 3. Se for recente, o drone NÃO DEVE SE MEXER
            if tempo_sem_alvo < self.tempo_espera_parado:
                enviar_velocidade(self.vehicle, 0.0, 0.0, 0.0)
                texto_status = f"ALVO PERDIDO - PARADO ({tempo_sem_alvo:.1f}s / {self.tempo_espera_parado:.1f}s)"
                cor = (0, 0, 255)
            else:
                # 4. Ficou bastante tempo sem detectar: Varredura de busca (Esquerda/Direita, Frente/Trás, Baixo/Cima)
                if self.tempo_inicio_busca is None:
                    self.tempo_inicio_busca = tempo_atual
                    
                t_busca = tempo_atual - self.tempo_inicio_busca
                
                # Ciclo de busca simétrica (Zero-Mean):
                # 0.0s a 6.0s: Esquerda e Direita (Eixo Y)
                # 6.0s a 12.0s: Frente e Trás (Eixo X)
                # 12.0s a 18.0s: Baixo e Cima (Eixo Z com checagem de altitude segura)
                duracao_ciclo = 18.0
                ciclo_t = t_busca % duracao_ciclo
                
                vel_x = 0.0
                vel_y = 0.0
                vel_z = 0.0
                
                # Sub-fase 1: Esquerda e Direita (Eixo Y do drone)
                if ciclo_t < 1.5:
                    vel_y = -self.vel_busca_horizontal  # Esquerda
                    sub_fase = "ESQUERDA"
                elif ciclo_t < 4.5:
                    vel_y = self.vel_busca_horizontal   # Direita (cruza ponto central)
                    sub_fase = "DIREITA"
                elif ciclo_t < 6.0:
                    vel_y = -self.vel_busca_horizontal  # Retorna ao centro Y
                    sub_fase = "CENTRO (Y)"
                # Sub-fase 2: Frente e Trás (Eixo X do drone)
                elif ciclo_t < 7.5:
                    vel_x = self.vel_busca_horizontal   # Frente
                    sub_fase = "FRENTE"
                elif ciclo_t < 10.5:
                    vel_x = -self.vel_busca_horizontal  # Trás (cruza ponto central)
                    sub_fase = "TRAS"
                elif ciclo_t < 12.0:
                    vel_x = self.vel_busca_horizontal   # Retorna ao centro X
                    sub_fase = "CENTRO (X)"
                # Sub-fase 3: Baixo e Cima (Eixo Z do drone)
                elif ciclo_t < 13.5:
                    # Desce ligeiramente somente se estiver com margem segura acima do solo (> 3.0m)
                    if altitude > 3.0:
                        vel_z = self.vel_busca_vertical # Baixo (descida positiva em NED)
                        sub_fase = "BAIXO"
                    else:
                        vel_z = 0.0
                        sub_fase = "BAIXO (Segurança Solo)"
                elif ciclo_t < 16.5:
                    # Sobe para abrir o campo de visão (FOV) da câmera nadir
                    if altitude < 22.0:
                        vel_z = -self.vel_busca_vertical # Cima (subida negativa em NED)
                        sub_fase = "CIMA (Abre FOV)"
                    else:
                        vel_z = 0.0
                        sub_fase = "CIMA (Teto Max)"
                else: # 16.5 <= ciclo_t < 18.0
                    if altitude > 3.0:
                        vel_z = self.vel_busca_vertical # Retorno à altitude de busca
                        sub_fase = "RETORNO ALTITUDE"
                    else:
                        vel_z = 0.0
                        sub_fase = "HOVER"
                        
                enviar_velocidade(self.vehicle, vel_x, vel_y, vel_z)
                texto_status = f"BUSCA ATIVA: {sub_fase} | T={t_busca:.1f}s"
                cor = (0, 165, 255) # Laranja
                
            cv2.putText(cv_image, f"Alt: {altitude:.1f}m | {texto_status}", (20, 40), 
                        cv2.FONT_HERSHEY_DUPLEX, 0.65, cor, 1, cv2.LINE_AA)
            
        if self.mostrar_janela:
            cv2.imshow(self.nome_janela, cv_image)
            cv2.waitKey(1)
        else:
            self._gerar_log_terminal(tempo_atual, altitude, texto_status, erro_xy_m, afastamento_pct_log)

    def _gerar_log_terminal(self, tempo_atual, altitude, texto_status, erro_xy_m=None, afastamento_pct=None):
        """Gera log periódico no terminal durante a Fase 1 em modo headless (--sem-gui)."""
        if (tempo_atual - self.ultimo_log_headless) >= 3.0:
            self.ultimo_log_headless = tempo_atual
            info_erro = f" | Erro={erro_xy_m:.2f}m" if erro_xy_m is not None else ""
            info_fov = f" | FOV={afastamento_pct:.1f}%" if afastamento_pct is not None else ""
            self.get_logger().info(f"[HEADLESS] [FASE 1] Alt={altitude:.2f}m{info_erro}{info_fov} | {texto_status}")