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

class No:
    def __init__(self, x, y):
        self.x = x
        self.y = y
        self.pai = None
        self.custo = 0.0
        self.filhos = []

def calcular_distancia(n1, n2):
    return math.hypot(n2.x - n1.x, n2.y - n1.y)

def obter_no_mais_proximo(arvore, no_aleatorio):
    return min(arvore, key=lambda no: calcular_distancia(no, no_aleatorio))

def obter_vizinhos(arvore, no_novo, raio):
    vizinhos = []
    for no in arvore:
        if calcular_distancia(no, no_novo) <= raio:
            vizinhos.append(no)
    return vizinhos

def verificar_colisao(n1, n2, mapa_img):
    dist = calcular_distancia(n1, n2)
    passos = int(math.ceil(dist))
    
    if passos == 0:
        return False

    for i in range(passos + 1):
        t = i / passos if passos > 0 else 0
        px = int(n1.x + t * (n2.x - n1.x))
        py = int(n1.y + t * (n2.y - n1.y))
        
        if px < 0 or px >= mapa_img.shape[1] or py < 0 or py >= mapa_img.shape[0]:
            return True
            
        if mapa_img[py, px] != 0:
            return True
            
    return False

def conduz(no_near, x_rand, y_rand, passo_max=10.0):
    dist = math.hypot(x_rand - no_near.x, y_rand - no_near.y)
    if dist <= passo_max:
        return No(x_rand, y_rand)
    else:
        theta = math.atan2(y_rand - no_near.y, x_rand - no_near.x)
        return No(no_near.x + passo_max * math.cos(theta),
                  no_near.y + passo_max * math.sin(theta))

def propagar_custo(no_atual):
    for filho in no_atual.filhos:
        filho.custo = no_atual.custo + calcular_distancia(no_atual, filho)
        propagar_custo(filho)

# Execução da RRT*
def executar_rrt_star(imagem_mapa, inicio, alvo, raio_alvo=15.0, max_iter=5000):
    no_inicial = No(inicio[0], inicio[1])
    arvore = [no_inicial]
    no_alvo = No(alvo[0], alvo[1])
    altura, largura = imagem_mapa.shape
    
    RAIO_VIZINHANCA = 12.0 
    PASSO_MAX = 15.0
    
    print("Iniciando RRT*...")
    
    for iteracao in range(max_iter):
        if iteracao % 500 == 0:
            print(f"Iteração {iteracao}/{max_iter}...")
            
        x_rand = random.uniform(0, largura - 1)
        y_rand = random.uniform(0, altura - 1)
            
        no_near = obter_no_mais_proximo(arvore, No(x_rand, y_rand))
        no_new = conduz(no_near, x_rand, y_rand, PASSO_MAX)
        
        if not verificar_colisao(no_near, no_new, imagem_mapa):
            vizinhos = obter_vizinhos(arvore, no_new, RAIO_VIZINHANCA)
            
            no_min = no_near
            custo_min = no_near.custo + calcular_distancia(no_near, no_new)
            
            for vizinho in vizinhos:
                custo_tentativa = vizinho.custo + calcular_distancia(vizinho, no_new)
                if custo_tentativa < custo_min and not verificar_colisao(vizinho, no_new, imagem_mapa):
                    no_min = vizinho
                    custo_min = custo_tentativa
                    
            no_new.pai = no_min
            no_new.custo = custo_min
            no_min.filhos.append(no_new)
            arvore.append(no_new)
            
            # REWIRE
            for vizinho in vizinhos:
                custo_reconexao = no_new.custo + calcular_distancia(no_new, vizinho)
                if custo_reconexao < vizinho.custo and not verificar_colisao(no_new, vizinho, imagem_mapa):
                    # Remove o vizinho do pai antigo
                    vizinho.pai.filhos.remove(vizinho)
                    # Associa o vizinho a novo pai
                    vizinho.pai = no_new
                    no_new.filhos.append(vizinho)
                    vizinho.custo = custo_reconexao
                    # Atualiza os custos desse vizinho
                    propagar_custo(vizinho)

    nos_no_alvo = [no for no in arvore if calcular_distancia(no, no_alvo) <= raio_alvo]
    if nos_no_alvo:
        melhor_no = min(nos_no_alvo, key=lambda n: n.custo)
        no_alvo.pai = melhor_no
        no_alvo.custo = melhor_no.custo + calcular_distancia(melhor_no, no_alvo)
        print(f"Trajetória ótima encontrada! Custo final: {no_alvo.custo:.2f}")
        return arvore, no_alvo
                
    print("O robô não encontrou um caminho para o alvo.")
    return arvore, None


if __name__ == '__main__':
    caminho_imagem = str(_MAPS_DIR / 'mapa_capturado.png')
    imagem_bruta = cv2.imdecode(np.fromfile(caminho_imagem, dtype=np.uint8), cv2.IMREAD_GRAYSCALE)
    
    if imagem_bruta is None:
        print(f"Erro: Não foi possível carregar a imagem '{caminho_imagem}'.")
        sys.exit()

    _, mapa_real = cv2.threshold(imagem_bruta, 127, 255, cv2.THRESH_BINARY_INV)
    
    RAIO_ROBO_PIXELS = 6 
    kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (RAIO_ROBO_PIXELS*2, RAIO_ROBO_PIXELS*2))
    mapa_inflado = cv2.dilate(mapa_real, kernel, iterations=1)
    
    altura, largura = mapa_inflado.shape

    INICIO = (210, 40) 
    ALVO = (40, 215) 
    
    print(f"Mapa carregado. Dimensões: {largura}x{altura}")
    
    arvore_gerada, no_final = executar_rrt_star(
        imagem_mapa=mapa_inflado, 
        inicio=INICIO, 
        alvo=ALVO, 
        max_iter=5000
    )

    # Plotagem
    plt.figure(figsize=(10, 10))
    plt.imshow(mapa_inflado, cmap='gray_r', origin='upper') 

    # Plota a árvore
    for no in arvore_gerada:
        if no.pai:
            plt.plot([no.x, no.pai.x], [no.y, no.pai.y], color='cyan', linewidth=0.5, alpha=0.6)

    # Plota a rota otimizada
    if no_final:
        rota_x, rota_y = [], []
        no_atual = no_final
        while no_atual is not None:
            rota_x.append(no_atual.x)
            rota_y.append(no_atual.y)
            no_atual = no_atual.pai
        plt.plot(rota_x, rota_y, color='red', linewidth=2, label='Trajetória RRT* Segura')
        
    plt.scatter(*INICIO, color='green', s=100, label='Início', zorder=5)
    plt.scatter(*ALVO, color='blue', s=100, label='Alvo', zorder=5)
    
    plt.title("Planejamento de Rota (RRT*)")
    plt.legend()
    plt.show()
