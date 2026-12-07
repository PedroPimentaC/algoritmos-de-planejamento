from pathlib import Path
_BASE_REPO = Path(__file__).resolve().parents[2]
_MAPS_DIR = _BASE_REPO / 'dados' / 'mapas'
_OUTPUTS_DIR = _BASE_REPO / 'resultados'
_OUTPUTS_DIR.mkdir(parents=True, exist_ok=True)

import numpy as np
import matplotlib.pyplot as plt
import math
import random
import cv2
import sys

#Parâmetros do Robô simulado
L = 0.331
r = 0.09751
V_ROT = 0.8
DT = 0.05

# Parâmetros do controlador
V_MAX = 0.5
K_ATT = 0.5
Kp_omega = 0.1

def norm_angle(a):
    while a > math.pi: a -= 2 * math.pi
    while a < -math.pi: a += 2 * math.pi
    return a

# Estrutura dos nós
class No:
    def __init__(self, x, y, theta):
        self.x = x
        self.y = y
        self.theta = theta
        self.pai = None
        self.caminho_x = [] 
        self.caminho_y = []

# Funções RRT
def calcular_distancia(n1, n2):
    return math.hypot(n2.x - n1.x, n2.y - n1.y)

def obter_no_mais_proximo(arvore, no_aleatorio):
    return min(arvore, key=lambda no: calcular_distancia(no, no_aleatorio))

def simular_cinematica_pioneer(no_near, alvo_x, alvo_y, mapa_img, tempo_expansao=2.0, dt=0.1):
    x, y, theta = no_near.x, no_near.y, no_near.theta
    caminho_x, caminho_y = [x], [y]

    for _ in np.arange(0, tempo_expansao, dt):
        
        # Controlador
        F_att_x = K_ATT * (alvo_x - x)
        F_att_y = K_ATT * (alvo_y - y)
        
        theta_des = math.atan2(F_att_y, F_att_x)
        err_theta = norm_angle(theta - theta_des)

        omega_des = (-Kp_omega) * err_theta
        omega_des = max(min(omega_des, V_ROT), -V_ROT)
        
        F_mag_total = math.hypot(F_att_x, F_att_y)
        v_desejada = F_mag_total * math.cos(err_theta)
        v_atual = max(min(v_desejada, V_MAX), -V_MAX)
        
        if F_mag_total < 0.5:
            break
        
        #Att
        vd_dir = v_desejada + (omega_des * L) / 2.0
        vd_esq = v_desejada - (omega_des * L) / 2.0
        
        w_motor_dir = vd_dir / r
        w_motor_esq = vd_esq / r
        
        v_real = r * (w_motor_dir + w_motor_esq) / 2.0
        omega_real = r * (w_motor_dir - w_motor_esq) / L
        
        x += v_real * math.cos(theta) * DT
        y += v_real * math.sin(theta) * DT
        theta += omega_real * DT
        theta = norm_angle(theta)
        
        # Colisão
        px, py = int(x), int(y)
        
        if px < 0 or px >= mapa_img.shape[1] or py < 0 or py >= mapa_img.shape[0]:
            break 
            
        if mapa_img[py, px] != 0:
            break
            
        caminho_x.append(x)
        caminho_y.append(y)

    if len(caminho_x) > 3:
        novo_no = No(x, y, theta)
        novo_no.caminho_x = caminho_x
        novo_no.caminho_y = caminho_y
        return novo_no
        
    return None

# Execução da RRT
def executar_rrt_cinematico(imagem_mapa, inicio, alvo, raio_alvo=15.0, max_iter=20000):
    arvore = [No(inicio[0], inicio[1], theta=0.0)]
    no_alvo = No(alvo[0], alvo[1], theta=0.0)
    altura, largura = imagem_mapa.shape
    
    print("Iniciando RRT para o Pioneer...")
    
    for iteracao in range(max_iter):
        if iteracao % 500 == 0:
            print(f"Iteração {iteracao}/{max_iter}...")
            
        x_rand = random.uniform(0, largura - 1)
        y_rand = random.uniform(0, altura - 1)
            
        no_near = obter_no_mais_proximo(arvore, No(x_rand, y_rand, 0))
        no_new = simular_cinematica_pioneer(no_near, x_rand, y_rand, imagem_mapa)
        
        if no_new:
            no_new.pai = no_near
            arvore.append(no_new)
            
            if calcular_distancia(no_new, no_alvo) <= raio_alvo:
                print(f"Objetivo alcançado na iteração {iteracao}!")
                no_alvo.pai = no_new
                no_alvo.caminho_x = [no_new.x, no_alvo.x]
                no_alvo.caminho_y = [no_new.y, no_alvo.y]
                arvore.append(no_alvo)
                return arvore, no_alvo
                
    print("Limite atingido. O robô não encontrou um caminho.")
    return arvore, None

# Cálculo do espaço de configuração e execução principal

if __name__ == '__main__':
    # Carrega o mapa extraído do CoppeliaSim
    caminho_imagem = str(_MAPS_DIR / 'mapa_capturado.png')
    
    print(f"Tentando carregar o mapa real em: {caminho_imagem}")
    img_gray = cv2.imdecode(np.fromfile(caminho_imagem, dtype=np.uint8), cv2.IMREAD_GRAYSCALE)
    
    if img_gray is None:
        print(f"ERRO: A imagem não foi encontrada no caminho '{caminho_imagem}'.")
        sys.exit()
        
    print("Imagem carregada com sucesso! Processando binarização e C-Space...")
    
    # Binarização
    MAPA_BRUTO = np.where(img_gray < 100, 1, 0).astype(np.uint8)
    
    # Cálculo do Espaço de Configuração
    TAMANHO_MAPA_METROS = 10.0
    RESOLUCAO_PX = 256.0
    RAIO_ROBO_METROS = 0.25
    
    metros_por_pixel = TAMANHO_MAPA_METROS / RESOLUCAO_PX
    RAIO_INFLACAO = math.ceil(RAIO_ROBO_METROS / metros_por_pixel) 
    
    print(f"Resolução: {metros_por_pixel:.3f} m/px. Inflação calculada: {RAIO_INFLACAO} pixels.")
    
    kernel = np.ones((RAIO_INFLACAO, RAIO_INFLACAO), np.uint8)
    mapa_teste = cv2.dilate(MAPA_BRUTO, kernel, iterations=1)
    
    # Coordenadas do mapa lido
    INICIO = (210, 40)
    ALVO = (40, 215)
    
    arvore_gerada, no_final = executar_rrt_cinematico(
        imagem_mapa=mapa_teste, 
        inicio=INICIO, 
        alvo=ALVO, 
        raio_alvo=15.0,
        max_iter=20000 
    )
    
    # Plotagem
    plt.figure(figsize=(10, 10))
    plt.imshow(mapa_teste, cmap='gray_r', origin='upper') 
    
    for no in arvore_gerada:
        if no.pai:
            plt.plot(no.caminho_x, no.caminho_y, color='cyan', linewidth=1, alpha=0.6)
            
    if no_final:
        rota_x, rota_y = [], []
        no_atual = no_final
        while no_atual is not None:
            rota_x = no_atual.caminho_x + rota_x
            rota_y = no_atual.caminho_y + rota_y
            no_atual = no_atual.pai
        plt.plot(rota_x, rota_y, color='red', linewidth=3, label='Trajetória Pioneer')
        
    plt.scatter(*INICIO, color='green', s=100, label='Início', zorder=5)
    plt.scatter(*ALVO, color='blue', s=100, label='Alvo', zorder=5)
    
    circulo_alvo = plt.Circle(ALVO, 15.0, color='blue', fill=False, linestyle='--')
    plt.gca().add_patch(circulo_alvo)
    
    plt.title("Planejamento de Rota (RRT)")
    plt.legend()
    plt.show()