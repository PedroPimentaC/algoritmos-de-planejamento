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

# Estrutura dos nós
class No:
    def __init__(self, x, y):
        self.x = x
        self.y = y
        self.pai = None

# funções da RRT
def calcular_distancia(n1, n2):
    return math.hypot(n2.x - n1.x, n2.y - n1.y)

def obter_no_mais_proximo(arvore, no_aleatorio):
    return min(arvore, key=lambda no: calcular_distancia(no, no_aleatorio))

def verifica_colisao(x1, y1, x2, y2, imagem_mapa):
    distancia = math.hypot(x2 - x1, y2 - y1)
    passos = int(distancia)
    
    if passos == 0: 
        return False
        
    for i in range(passos + 1):
        t = i / passos
        x = int(x1 + t * (x2 - x1))
        y = int(y1 + t * (y2 - y1))
        
        # Verifica se saiu das bordas da imagem
        if x < 0 or x >= imagem_mapa.shape[1] or y < 0 or y >= imagem_mapa.shape[0]:
            return True
            
        if imagem_mapa[y, x] != 0: 
            return True
            
    return False


# Algoritmo RRT
def executar_rrt(imagem_mapa, inicio, alvo, delta_d=15.0, raio_alvo=20.0, max_iter=6000):
    arvore = [No(inicio[0], inicio[1])]
    no_alvo = No(alvo[0], alvo[1])
    altura, largura = imagem_mapa.shape
    
    print("Calculando RRT... Expandindo a árvore de exploração.")
    
    for _ in range(max_iter):
        
        # Sorteia um ponto no espaço (com 5% de chance de mirar no alvo para acelerar)
        if random.random() < 0.05:
            x_rand, y_rand = no_alvo.x, no_alvo.y
        else:
            x_rand = random.uniform(0, largura - 1)
            y_rand = random.uniform(0, altura - 1)

        """x_rand = random.uniform(0, largura - 1)
        y_rand = random.uniform(0, altura - 1)"""
          
        no_rand = No(x_rand, y_rand)
        
        # Acha o vizinho mais próximo na árvore
        no_near = obter_no_mais_proximo(arvore, no_rand)
        
        # Direciona o robô em linha reta com tamanho delta_d
        theta = math.atan2(no_rand.y - no_near.y, no_rand.x - no_near.x)
        x_new = no_near.x + delta_d * math.cos(theta)
        y_new = no_near.y + delta_d * math.sin(theta)
        no_new = No(x_new, y_new)
        
        # Checa colisão da reta
        if not verifica_colisao(no_near.x, no_near.y, no_new.x, no_new.y, imagem_mapa):
            no_new.pai = no_near
            arvore.append(no_new)
            
            # Checa se o novo nó entrou no raio do objetivo
            if calcular_distancia(no_new, no_alvo) <= raio_alvo:
                print("Objetivo alcançado!")
                no_alvo.pai = no_new
                arvore.append(no_alvo)
                return arvore, no_alvo
                
    print("Limite de iterações atingido. Caminho não encontrado.")
    return arvore, None

# Execução Principal
if __name__ == '__main__':
    caminho_imagem = str(_MAPS_DIR / 'mapa_capturado.png') 
    
    # Carrega a imagem já em escala de cinza usando OpenCV
    img_gray = cv2.imdecode(np.fromfile(caminho_imagem, dtype=np.uint8), cv2.IMREAD_GRAYSCALE)
    
    if img_gray is None:
        print(f"Erro: Não foi possível carregar a imagem em {caminho_imagem}")
        exit()
        
    # Binarização das cores
    mapa_teste = np.where(img_gray < 100, 1, 0)
    
    # OBS: Lembrar de ajustar as coordenadas com o espaço real
    INICIO = (210, 40)   # (x, y)
    ALVO = (40, 215)   # (x, y)
    
    # Executa o RRT
    arvore_gerada, no_final = executar_rrt(
        imagem_mapa=mapa_teste, 
        inicio=INICIO, 
        alvo=ALVO, 
        delta_d=15.0,
        raio_alvo=20.0,
        max_iter=3000
    )
    
    # Plotagem
    plt.figure(figsize=(10, 10))
    plt.imshow(mapa_teste, cmap='gray_r', origin='upper') 
    
    # Plota todos os ramos da árvore para visualizar a exploração
    for no in arvore_gerada:
        if no.pai:
            plt.plot([no.x, no.pai.x], [no.y, no.pai.y], color='cyan', linewidth=1, alpha=0.5)
            
    # Plota a rota final
    if no_final:
        rota_x, rota_y = [], []
        no_atual = no_final
        while no_atual is not None:
            rota_x.append(no_atual.x)
            rota_y.append(no_atual.y)
            no_atual = no_atual.pai
        plt.plot(rota_x, rota_y, color='red', linewidth=2, label='Caminho RRT')
        
    plt.scatter(*INICIO, color='green', s=100, label='Início', zorder=5)
    plt.scatter(*ALVO, color='blue', s=100, label='Alvo', zorder=5)
    
    # Desenha o círculo de tolerância no alvo
    circulo_alvo = plt.Circle(ALVO, 20.0, color='blue', fill=False, linestyle='--')
    plt.gca().add_patch(circulo_alvo)
    
    plt.title("RRT com Mapa Extraído do CoppeliaSim")
    plt.legend()
    plt.show()