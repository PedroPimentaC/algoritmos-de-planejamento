import sys
import time
import math
from pathlib import Path
import numpy as np

# ==========================================
# 0. CONFIGURAÇÃO DE CAMINHOS E API
# ==========================================
_BASE_REPO = Path(__file__).resolve().parents[2]
_OUTPUTS_DIR = _BASE_REPO / 'resultados'
_OUTPUTS_DIR.mkdir(parents=True, exist_ok=True)

_COPPELIA_API = _BASE_REPO / 'libs' / 'coppelia_api_legada'
if str(_COPPELIA_API) not in sys.path:
    sys.path.insert(0, str(_COPPELIA_API))

try:
    import sim
except ImportError:
    print(f"Erro: API legada do CoppeliaSim não encontrada em {_COPPELIA_API}")
    sys.exit(1)

# ==========================================
# 1. PARÂMETROS DO ROBÔ E CONTROLE
# ==========================================
L_ROBO = 0.331
R_RODA = 0.09751
V_MAX = 0.30        # m/s
OMEGA_MAX = 1.0     # rad/s
KP_OMEGA = 1.2
DT_SIM = 0.05       # s

LOOKAHEAD = 0.35    # m
TOLERANCIA_FINAL = 0.15  # m

# Parâmetros de conversão pixels -> metros (mapa 256x256 = 10x10 m)
TAMANHO_MAPA = 10.0
RESOLUCAO_PX = 256.0
RESOLUCAO_MAPA = TAMANHO_MAPA / RESOLUCAO_PX
ORIGEM_X = -5.0
ORIGEM_Y = -5.0


def norm_angle(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


def pixels_para_metros(px: float, py: float):
    mundo_x = (px * RESOLUCAO_MAPA) + ORIGEM_X
    mundo_y = ((RESOLUCAO_PX - py) * RESOLUCAO_MAPA) + ORIGEM_Y
    return mundo_x, mundo_y


def set_v_omega(client_id: int, l_wheel: int, r_wheel: int, v: float, omega: float):
    wr = ((2.0 * v) + (omega * L_ROBO)) / (2.0 * R_RODA)
    wl = ((2.0 * v) - (omega * L_ROBO)) / (2.0 * R_RODA)
    sim.simxSetJointTargetVelocity(client_id, l_wheel, wl, sim.simx_opmode_oneshot)
    sim.simxSetJointTargetVelocity(client_id, r_wheel, wr, sim.simx_opmode_oneshot)


def carregar_rota(caminho: Path):
    if not caminho.exists():
        print(f"Erro: arquivo de rota não encontrado em {caminho}")
        print("Gere o arquivo 'resultados/rota_rrt.txt' com um dos planejadores RRT antes de executar.")
        sys.exit(1)

    dados = np.atleast_2d(np.loadtxt(str(caminho)))
    if dados.shape[1] < 2:
        print("Erro: 'rota_rrt.txt' precisa ter duas colunas (x y em pixels).")
        sys.exit(1)

    return [pixels_para_metros(float(px), float(py)) for px, py in dados[:, :2]]


def main():
    caminho_rota = _OUTPUTS_DIR / 'rota_rrt.txt'
    rota_metros = carregar_rota(caminho_rota)
    total_pontos = len(rota_metros)
    print(f"Rota carregada: {total_pontos} waypoints.")

    # ==========================================
    # 2. CONEXÃO COM O COPPELIASIM
    # ==========================================
    print("Conectando ao CoppeliaSim...")
    sim.simxFinish(-1)
    client_id = sim.simxStart('127.0.0.1', 19999, True, True, 5000, 5)
    if client_id == -1:
        print("Falha ao conectar. Verifique se o CoppeliaSim está aberto na porta 19999.")
        sys.exit(1)

    print("Conectado! Iniciando simulação...")
    sim.simxStartSimulation(client_id, sim.simx_opmode_oneshot)
    time.sleep(0.5)

    robotname = 'Pioneer_p3dx'
    res_r, robot_handle = sim.simxGetObjectHandle(client_id, robotname, sim.simx_opmode_oneshot_wait)
    res_l, l_wheel = sim.simxGetObjectHandle(client_id, f'{robotname}_leftMotor', sim.simx_opmode_oneshot_wait)
    res_d, r_wheel = sim.simxGetObjectHandle(client_id, f'{robotname}_rightMotor', sim.simx_opmode_oneshot_wait)

    if any(r != sim.simx_return_ok for r in (res_r, res_l, res_d)):
        print("Erro: não foi possível encontrar 'Pioneer_p3dx' ou seus motores na cena.")
        sim.simxFinish(client_id)
        sys.exit(1)

    # Inicializa streaming de pose e aguarda primeira leitura válida
    sim.simxGetObjectPosition(client_id, robot_handle, -1, sim.simx_opmode_streaming)
    sim.simxGetObjectOrientation(client_id, robot_handle, -1, sim.simx_opmode_streaming)

    timeout = time.time() + 5.0
    while time.time() < timeout:
        r_pos, _ = sim.simxGetObjectPosition(client_id, robot_handle, -1, sim.simx_opmode_buffer)
        r_ori, _ = sim.simxGetObjectOrientation(client_id, robot_handle, -1, sim.simx_opmode_buffer)
        if r_pos == sim.simx_return_ok and r_ori == sim.simx_return_ok:
            break
        time.sleep(0.05)

    # ==========================================
    # 3. LOOP DE NAVEGAÇÃO (LOOKAHEAD)
    # ==========================================
    alvo_idx = 0
    start_time = time.time()
    last_time = start_time

    try:
        while alvo_idx < total_pontos:
            now = time.time()
            if now - last_time < DT_SIM:
                continue
            last_time = now

            r_pos, pos = sim.simxGetObjectPosition(client_id, robot_handle, -1, sim.simx_opmode_buffer)
            r_ori, ori = sim.simxGetObjectOrientation(client_id, robot_handle, -1, sim.simx_opmode_buffer)
            if r_pos != sim.simx_return_ok or r_ori != sim.simx_return_ok:
                continue

            rx, ry, rtheta = pos[0], pos[1], ori[2]

            # Avança o waypoint até encontrar um além da distância de lookahead
            while alvo_idx < total_pontos - 1:
                ax, ay = rota_metros[alvo_idx]
                if math.hypot(ax - rx, ay - ry) < LOOKAHEAD:
                    alvo_idx += 1
                else:
                    break

            alvo_x, alvo_y = rota_metros[alvo_idx]
            dist_alvo = math.hypot(alvo_x - rx, alvo_y - ry)

            if alvo_idx == total_pontos - 1 and dist_alvo < TOLERANCIA_FINAL:
                break

            # Controle proporcional de orientação e velocidade linear projetada
            theta_des = math.atan2(alvo_y - ry, alvo_x - rx)
            err_theta = norm_angle(theta_des - rtheta)

            omega = max(min(KP_OMEGA * err_theta, OMEGA_MAX), -OMEGA_MAX)
            v_des = dist_alvo * math.cos(err_theta)
            v_atual = max(0.0, min(v_des, V_MAX))

            set_v_omega(client_id, l_wheel, r_wheel, v_atual, omega)
            print(
                f"Progresso: {(alvo_idx / total_pontos) * 100:5.1f}% | "
                f"v={v_atual:.2f} m/s | w={omega:+.2f} rad/s",
                end='\r'
            )

        print(f"\n\nSUCESSO! Trajetória concluída em {time.time() - start_time:.2f} s.")

    except KeyboardInterrupt:
        print("\nSimulação interrompida pelo usuário.")
    finally:
        set_v_omega(client_id, l_wheel, r_wheel, 0.0, 0.0)
        time.sleep(0.1)
        sim.simxStopSimulation(client_id, sim.simx_opmode_oneshot_wait)
        sim.simxFinish(client_id)
        print("Conexão encerrada.")


if __name__ == '__main__':
    main()