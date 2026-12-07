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

_BASE_REPO = Path(__file__).resolve().parents[2]
_MAPS_DIR = _BASE_REPO / 'dados' / 'mapas'
_OUTPUTS_DIR = _BASE_REPO / 'resultados'
_OUTPUTS_DIR.mkdir(parents=True, exist_ok=True)

# Parâmetros do mapa e do controlador do Pioneer (convertidos para pixels)
TAMANHO_MAPA_METROS = 10.0
RESOLUCAO_PX = 256.0
METROS_POR_PIXEL = TAMANHO_MAPA_METROS / RESOLUCAO_PX

V_MAX_MPS = 0.5
V_MAX = V_MAX_MPS / METROS_POR_PIXEL  # ~12.8 pixels/s
K_ATT = 1.0
Kp_omega = 2.0
OMEGA_MAX = 2.0  # rad/s


def norm_angle(a):
    return math.atan2(math.sin(a), math.cos(a))


class No:
    def __init__(self, x, y, theta):
        self.x = x
        self.y = y
        self.theta = theta
        self.pai = None
        self.filhos = []
        self.custo = 0.0
        self.caminho_x = []
        self.caminho_y = []


def calcular_distancia(n1, n2):
    return math.hypot(n2.x - n1.x, n2.y - n1.y)


def obter_no_mais_proximo(arvore, no_aleatorio):
    return min(arvore, key=lambda no: calcular_distancia(no, no_aleatorio))


def obter_vizinhos(arvore, no_novo, raio, max_vizinhos=15):
    vizinhos = [no for no in arvore if calcular_distancia(no, no_novo) <= raio]
    if len(vizinhos) > max_vizinhos:
        vizinhos.sort(key=lambda no: calcular_distancia(no, no_novo))
        vizinhos = vizinhos[:max_vizinhos]
    return vizinhos


def tentar_conectar(no_origem, alvo_x, alvo_y, mapa_img, tempo_expansao=1.2, dt=0.1):
    x, y, theta = no_origem.x, no_origem.y, no_origem.theta
    caminho_x, caminho_y = [x], [y]
    distancia_percorrida = 0.0
    altura, largura = mapa_img.shape

    passos = int(tempo_expansao / dt)
    for _ in range(passos):
        dx = alvo_x - x
        dy = alvo_y - y
        dist_alvo = math.hypot(dx, dy)

        if dist_alvo < 2.0:
            break

        theta_des = math.atan2(dy, dx)
        err_theta = norm_angle(theta_des - theta)
        omega = max(min(Kp_omega * err_theta, OMEGA_MAX), -OMEGA_MAX)

        v_desejada = K_ATT * dist_alvo * math.cos(err_theta)
        v_atual = max(0.0, min(v_desejada, V_MAX))

        x_novo = x + v_atual * math.cos(theta) * dt
        y_novo = y + v_atual * math.sin(theta) * dt
        theta = norm_angle(theta + omega * dt)

        px, py = int(x_novo), int(y_novo)
        if px < 0 or px >= largura or py < 0 or py >= altura:
            return None
        if mapa_img[py, px] != 0:
            return None

        distancia_percorrida += math.hypot(x_novo - x, y_novo - y)
        x, y = x_novo, y_novo
        caminho_x.append(x)
        caminho_y.append(y)

    if distancia_percorrida > 2.0:
        novo_no = No(x, y, theta)
        novo_no.caminho_x = caminho_x
        novo_no.caminho_y = caminho_y
        novo_no.custo = no_origem.custo + distancia_percorrida
        return novo_no

    return None


def propagar_custo(no_atual):
    for filho in no_atual.filhos:
        filho.custo = no_atual.custo + calcular_distancia(no_atual, filho)
        propagar_custo(filho)


def executar_rrt_star_cinematico(
    imagem_mapa, inicio, alvo, raio_alvo=15.0, max_iter=2000, goal_bias=0.10
):
    no_inicial = No(inicio[0], inicio[1], theta=math.atan2(alvo[1] - inicio[1], alvo[0] - inicio[0]))
    arvore = [no_inicial]
    no_alvo = No(alvo[0], alvo[1], theta=0.0)
    altura, largura = imagem_mapa.shape

    RAIO_VIZINHANCA = 25.0
    print("Iniciando RRT* com Cinemática Diferencial...")

    for iteracao in range(max_iter):
        if iteracao % 200 == 0:
            print(f"Iteração {iteracao}/{max_iter} | Nós na árvore: {len(arvore)}")

        if random.random() < goal_bias:
            x_rand, y_rand = alvo[0], alvo[1]
        else:
            x_rand = random.uniform(0, largura - 1)
            y_rand = random.uniform(0, altura - 1)

        no_near = obter_no_mais_proximo(arvore, No(x_rand, y_rand, 0))
        no_new = tentar_conectar(no_near, x_rand, y_rand, imagem_mapa)

        if no_new:
            vizinhos = obter_vizinhos(arvore, no_new, RAIO_VIZINHANCA)

            no_min = no_near
            melhor_tentativa = no_new
            custo_min = no_new.custo
            alvo_fixo_x, alvo_fixo_y = no_new.x, no_new.y

            # Etapa 1: Encontrar o melhor pai
            for vizinho in vizinhos:
                tentativa = tentar_conectar(vizinho, alvo_fixo_x, alvo_fixo_y, imagem_mapa)
                if (
                    tentativa
                    and tentativa.custo < custo_min
                    and math.hypot(tentativa.x - alvo_fixo_x, tentativa.y - alvo_fixo_y) < 4.0
                ):
                    no_min = vizinho
                    custo_min = tentativa.custo
                    melhor_tentativa = tentativa

            no_new = melhor_tentativa
            no_new.pai = no_min
            no_new.custo = custo_min
            no_min.filhos.append(no_new)
            arvore.append(no_new)

            # Etapa 2: Reconexão (Rewiring)
            for vizinho in vizinhos:
                if vizinho == no_inicial or vizinho == no_min:
                    continue

                tentativa_reconexao = tentar_conectar(no_new, vizinho.x, vizinho.y, imagem_mapa)
                if (
                    tentativa_reconexao
                    and tentativa_reconexao.custo < vizinho.custo
                    and calcular_distancia(tentativa_reconexao, vizinho) < 1.5
                ):
                    vizinho.pai.filhos.remove(vizinho)
                    vizinho.pai = no_new
                    no_new.filhos.append(vizinho)

                    vizinho.custo = tentativa_reconexao.custo
                    vizinho.caminho_x = tentativa_reconexao.caminho_x + [vizinho.x]
                    vizinho.caminho_y = tentativa_reconexao.caminho_y + [vizinho.y]
                    propagar_custo(vizinho)

    nos_no_alvo = [no for no in arvore if calcular_distancia(no, no_alvo) <= raio_alvo]
    if nos_no_alvo:
        melhor_no = min(nos_no_alvo, key=lambda n: n.custo)
        no_alvo.pai = melhor_no
        no_alvo.caminho_x = [melhor_no.x, alvo[0]]
        no_alvo.caminho_y = [melhor_no.y, alvo[1]]
        no_alvo.custo = melhor_no.custo + calcular_distancia(melhor_no, no_alvo)
        print(f"Trajetória otimizada encontrada! Custo final: {no_alvo.custo:.2f} px")
        return arvore, no_alvo

    print("O robô não encontrou um caminho para o alvo.")
    return arvore, None


if __name__ == '__main__':
    caminho_imagem = str(_MAPS_DIR / 'mapa_capturado.png')
    img_gray = cv2.imdecode(np.fromfile(caminho_imagem, dtype=np.uint8), cv2.IMREAD_GRAYSCALE)

    if img_gray is None:
        print(f"ERRO: A imagem não foi encontrada em '{caminho_imagem}'.")
        sys.exit(1)

    MAPA_BRUTO = np.where(img_gray < 100, 1, 0).astype(np.uint8)
    RAIO_ROBO_METROS = 0.25
    RAIO_INFLACAO = math.ceil(RAIO_ROBO_METROS / METROS_POR_PIXEL)

    kernel = np.ones((RAIO_INFLACAO, RAIO_INFLACAO), np.uint8)
    mapa_teste = cv2.dilate(MAPA_BRUTO, kernel, iterations=1)

    INICIO = (210, 40)
    ALVO = (40, 215)

    arvore_gerada, no_final = executar_rrt_star_cinematico(
        imagem_mapa=mapa_teste,
        inicio=INICIO,
        alvo=ALVO,
        max_iter=2000,
    )

    plt.figure(figsize=(10, 10))
    plt.imshow(mapa_teste, cmap='gray_r', origin='upper')

    for no in arvore_gerada:
        if no.pai:
            plt.plot(no.caminho_x, no.caminho_y, color='cyan', linewidth=0.5, alpha=0.6)

    if no_final:
        rota_x, rota_y = [], []
        no_atual = no_final
        while no_atual is not None:
            rota_x = no_atual.caminho_x + rota_x
            rota_y = no_atual.caminho_y + rota_y
            no_atual = no_atual.pai
        plt.plot(rota_x, rota_y, color='red', linewidth=3, label='Trajetória RRT* Pioneer')

        rota_salvar = np.column_stack((rota_x, rota_y))
        np.savetxt(str(_OUTPUTS_DIR / 'rota_rrt.txt'), rota_salvar, fmt='%.2f')
        print(f"Rota salva em: {_OUTPUTS_DIR / 'rota_rrt.txt'}")

    plt.scatter(*INICIO, color='green', s=100, label='Início', zorder=5)
    plt.scatter(*ALVO, color='blue', s=100, label='Alvo', zorder=5)

    circulo_alvo = plt.Circle(ALVO, 15.0, color='blue', fill=False, linestyle='--')
    plt.gca().add_patch(circulo_alvo)

    plt.title("RRT* Otimizado com Cinemática Diferencial")
    plt.legend()
    plt.show()