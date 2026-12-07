import math
from dataclasses import dataclass, field
from typing import List, Optional, Tuple
import numpy as np
import matplotlib.pyplot as plt
from matplotlib.patches import Circle
from scipy.optimize import Bounds, LinearConstraint, minimize


# =============================================================================
# 1. SISTEMA DINÂMICO E CAMPO VETORIAL ESTÁTICO
# =============================================================================

class SistemaCampoVetorial: # Dinâmica

    def __init__(self, dt: float = 0.08, N: int = 6, u_max: float = 1.2):
        self.n = 2
        self.m = 2
        self.dt = dt
        self.N = N
        self.u_min = np.full(self.m, -u_max)
        self.u_max = np.full(self.m, u_max)

    def f(self, x: np.ndarray) -> np.ndarray:
        # Campo vetorial de deriva (vórtice anti-horário + perturbação não-linear)
        px, py = x[0], x[1]
        vx = -0.45 * py + 0.35 * math.sin(0.6 * px)
        vy =  0.45 * px + 0.25 * math.cos(0.6 * py)
        return np.array([vx, vy], dtype=float)

    def g(self, x: np.ndarray) -> np.ndarray:
        # Matriz de entrada de controle g(x) = Identidade de segunda ordem
        return np.eye(self.n, dtype=float)

    def jacobiano_f(self, x: np.ndarray, eps: float = 1e-6) -> np.ndarray:
        # Calcula A_k = df/dx em x por equação de diferenças finitas centradas.
        A = np.zeros((self.n, self.n), dtype=float)
        for j in range(self.n):
            perturb = np.zeros(self.n, dtype=float)
            perturb[j] = eps
            A[:, j] = (self.f(x + perturb) - self.f(x - perturb)) / (2.0 * eps)
        return A

    def simular_passo_real(self, x: np.ndarray, u: np.ndarray) -> np.ndarray:
        # Integrador numérico de Runge-Kutta de quarta ordem (para frente)
        dt = self.dt
        k1 = self.f(x) + self.g(x) @ u
        k2 = self.f(x + 0.5 * dt * k1) + self.g(x + 0.5 * dt * k1) @ u
        k3 = self.f(x + 0.5 * dt * k2) + self.g(x + 0.5 * dt * k2) @ u
        k4 = self.f(x + dt * k3) + self.g(x + dt * k3) @ u
        return x + (dt / 6.0) * (k1 + 2.0 * k2 + 2.0 * k3 + k4)

    def simular_passo_reverso(self, x: np.ndarray, u: np.ndarray) -> np.ndarray:
        # Integrador numérico de Runge-Kutta de quarta ordem (para trás)
        dt = self.dt
        k1 = -(self.f(x) + self.g(x) @ u)
        k2 = -(self.f(x + 0.5 * dt * k1) + self.g(x + 0.5 * dt * k1) @ u)
        k3 = -(self.f(x + 0.5 * dt * k2) + self.g(x + 0.5 * dt * k2) @ u)
        k4 = -(self.f(x + dt * k3) + self.g(x + dt * k3) @ u)
        return x + (dt / 6.0) * (k1 + 2.0 * k2 + 2.0 * k3 + k4)


# =============================================================================
# 2. LINEARIZAÇÃO LOCAL: PROPAGAÇÃO FORWARD (R+) E BACKWARD (R-)
# =============================================================================

def construir_matrizes_forward(
    sys: SistemaCampoVetorial, x_k: np.ndarray
) -> Tuple[np.ndarray, np.ndarray]:
    """Constrói x_barra_{k+N} e G_f(x_k) para o conjunto alcançável forward R+(x_k)."""
    n, N, dt = sys.n, sys.N, sys.dt
    I = np.eye(n)
    f_k = sys.f(x_k)
    g_k = sys.g(x_k)
    A_k = sys.jacobiano_f(x_k)

    M_f = I + dt * A_k
    drift_acumulado = np.zeros(n, dtype=float)
    blocos_G = []

    for l in range(N):
        M_pow = np.linalg.matrix_power(M_f, N - 1 - l)
        drift_acumulado += dt * (M_pow @ f_k)
        blocos_G.append(dt * (M_pow @ g_k))

    return x_k + drift_acumulado, np.hstack(blocos_G)


def construir_matrizes_backward(
    sys: SistemaCampoVetorial, x_k: np.ndarray
) -> Tuple[np.ndarray, np.ndarray]:
    """
    Constrói x_barra_{k-N} e G_b(x_k) para o conjunto alcançável reverso R-(x_k).
    Os blocos de U_b correspondem aos controles em ordem temporal reversa: [u_{k-1}, ..., u_{k-N}].
    """
    n, N, dt = sys.n, sys.N, sys.dt
    I = np.eye(n)
    f_k = sys.f(x_k)
    g_k = sys.g(x_k)
    A_k = sys.jacobiano_f(x_k)

    M_b = I - dt * A_k
    drift_reverso = np.zeros(n, dtype=float)
    blocos_G = []

    for l in range(N):
        M_pow = np.linalg.matrix_power(M_b, N - 1 - l)
        drift_reverso += dt * (M_pow @ f_k)
        blocos_G.append(-dt * (M_pow @ g_k))

    return x_k - drift_reverso, np.hstack(blocos_G)


# =============================================================================
# 3. SOLUCIONADOR QP E FUNÇÕES DE STEERING
# =============================================================================

def resolver_qp_steering(
    x_barra: np.ndarray,
    G: np.ndarray,
    x_alvo: np.ndarray,
    u_min_vec: np.ndarray,
    u_max_vec: np.ndarray,
    reg_esforco: float = 1e-4,
    x_min_estado: Optional[np.ndarray] = None,
    x_max_estado: Optional[np.ndarray] = None,
) -> Tuple[np.ndarray, float, np.ndarray]:
    """
    Resolve: min_U (1/2) U^T H U + c^T U  sujeito a u_min <= U <= u_max.
    """
    dim_U = G.shape[1]
    H = G.T @ G + reg_esforco * np.eye(dim_U)
    c = G.T @ (x_barra - x_alvo)

    def custo_qp(U: np.ndarray) -> float:
        return 0.5 * float(U.T @ H @ U) + float(c.T @ U)

    def grad_qp(U: np.ndarray) -> np.ndarray:
        return H @ U + c

    U_init = np.clip(-np.linalg.lstsq(H, c, rcond=None)[0], u_min_vec, u_max_vec)
    bounds = Bounds(u_min_vec, u_max_vec)

    if x_min_estado is None and x_max_estado is None:
        res = minimize(
            custo_qp,
            U_init,
            method="L-BFGS-B",
            jac=grad_qp,
            bounds=bounds,
            options={"ftol": 1e-10, "gtol": 1e-8, "maxiter": 100},
        )
    else:
        lb = (x_min_estado - x_barra) if x_min_estado is not None else np.full_like(x_barra, -np.inf)
        ub = (x_max_estado - x_barra) if x_max_estado is not None else np.full_like(x_barra, np.inf)
        res = minimize(
            custo_qp,
            U_init,
            method="SLSQP",
            jac=grad_qp,
            bounds=bounds,
            constraints=[LinearConstraint(G, lb, ub)],
            options={"ftol": 1e-9, "maxiter": 100},
        )

    U_otimo = res.x
    x_final_aprox = x_barra + G @ U_otimo
    erro_quad = float(np.sum((x_alvo - x_final_aprox) ** 2))
    return U_otimo, erro_quad, x_final_aprox


def simular_trajetoria_forward(
    sys: SistemaCampoVetorial, x_origem: np.ndarray, controles_f: np.ndarray
) -> Tuple[List[np.ndarray], float]:
    """Integra uma sequência de controles no sentido temporal normal e calcula seu custo."""
    trajetoria = [x_origem.copy()]
    x_atual = x_origem.copy()
    custo = 0.0

    for u_step in controles_f:
        x_prox = sys.simular_passo_real(x_atual, u_step)
        dist_passo = float(np.linalg.norm(x_prox - x_atual))
        energia_passo = float(np.dot(u_step, u_step)) * sys.dt
        custo += dist_passo + 0.15 * energia_passo
        trajetoria.append(x_prox)
        x_atual = x_prox

    return trajetoria, custo


def steer_backward(
    sys: SistemaCampoVetorial, x_sucessor: np.ndarray, x_rand: np.ndarray
) -> Tuple[np.ndarray, List[np.ndarray], float]:
    """
    Expande a árvore para TRÁS a partir de x_sucessor em direção a x_rand usando QP reverso.
    Retorna:
        - controles_f: sequência de controles já ordenada no tempo normal (x_novo -> x_sucessor)
        - traj_forward: pontos da trajetória em ordem cronológica (x_novo -> x_sucessor)
        - custo_segmento: custo físico do segmento
    """
    x_barra_b, G_b = construir_matrizes_backward(sys, x_sucessor)
    u_min_stack = np.tile(sys.u_min, sys.N)
    u_max_stack = np.tile(sys.u_max, sys.N)

    U_b, _, _ = resolver_qp_steering(x_barra_b, G_b, x_rand, u_min_stack, u_max_stack)
    controles_b = U_b.reshape((sys.N, sys.m))  # Ordem reversa: [u_{k-1}, ..., u_{k-N}]

    # Integra no tempo reverso a partir de x_sucessor para obter o novo estado x_novo
    traj_reversa = [x_sucessor.copy()]
    x_atual = x_sucessor.copy()
    custo_segmento = 0.0

    for u_step in controles_b:
        x_ant = sys.simular_passo_reverso(x_atual, u_step)
        dist_passo = float(np.linalg.norm(x_atual - x_ant))
        energia_passo = float(np.dot(u_step, u_step)) * sys.dt
        custo_segmento += dist_passo + 0.15 * energia_passo
        traj_reversa.append(x_ant)
        x_atual = x_ant

    # Inverte para armazenar a trajetória e os controles na direção física (x_novo -> x_sucessor)
    traj_forward = traj_reversa[::-1]
    controles_f = controles_b[::-1]
    return controles_f, traj_forward, custo_segmento


def tentar_conectar_forward_precomp(
    sys: SistemaCampoVetorial,
    x_origem: np.ndarray,
    x_barra_f: np.ndarray,
    G_f: np.ndarray,
    x_destino: np.ndarray,
    tol_conexao: float,
) -> Tuple[bool, List[np.ndarray], float]:
    """
    Usa a linearização forward (R+) pré-calculada em x_origem para tentar ligar
    x_origem -> x_destino dentro da tolerância tol_conexao.
    """
    u_min_stack = np.tile(sys.u_min, sys.N)
    u_max_stack = np.tile(sys.u_max, sys.N)

    U_f, _, _ = resolver_qp_steering(x_barra_f, G_f, x_destino, u_min_stack, u_max_stack)
    controles_f = U_f.reshape((sys.N, sys.m))

    traj, custo = simular_trajetoria_forward(sys, x_origem, controles_f)
    erro_final = float(np.linalg.norm(traj[-1] - x_destino))
    return (erro_final <= tol_conexao), traj, custo


def tentar_conectar_via_backward_precomp(
    sys: SistemaCampoVetorial,
    x_origem: np.ndarray,
    x_destino: np.ndarray,
    x_barra_b: np.ndarray,
    G_b: np.ndarray,
    tol_conexao: float,
) -> Tuple[bool, List[np.ndarray], float]:
    """
    Usa a linearização backward (R-) pré-calculada em x_destino (evitando recalcular
    o Jacobiano para cada vizinho) para encontrar controles que levam x_origem -> x_destino,
    validando o trajeto com integração forward RK4.
    """
    u_min_stack = np.tile(sys.u_min, sys.N)
    u_max_stack = np.tile(sys.u_max, sys.N)

    U_b, _, _ = resolver_qp_steering(x_barra_b, G_b, x_origem, u_min_stack, u_max_stack)
    controles_f = U_b.reshape((sys.N, sys.m))[::-1]  # Reordena para o sentido forward

    traj, custo = simular_trajetoria_forward(sys, x_origem, controles_f)
    erro_final = float(np.linalg.norm(traj[-1] - x_destino))
    return (erro_final <= tol_conexao), traj, custo


# =============================================================================
# 4. ALGORITMO RRT* BACKWARD COM QP STEERING (SEM PODA / SEM SST / SEM FMM)
# =============================================================================

@dataclass
class NoRRTStar:
    """
    Nó da árvore Backward RRT*.
    - id_pai: nó sucessor no tempo (mais próximo do objetivo x_goal).
    - custo_acumulado: cost-to-go desde este nó até a raiz (x_goal).
    - trajetoria_para_pai: trajetória cronológica deste nó até o nó id_pai.
    """
    id_no: int
    estado: np.ndarray
    id_pai: Optional[int]
    custo_acumulado: float
    filhos: List[int] = field(default_factory=list)
    trajetoria_para_pai: List[np.ndarray] = field(default_factory=list)


class PlanejadorRRTStarBackward:
    """
    RRT* crescendo de trás para frente (da raiz x_goal até x_init) com
    Steering via Programação Quadrática (R+ para escolher melhor sucessor e
    R- para expansão reversa e rewiring).
    """

    def __init__(
        self,
        sys: SistemaCampoVetorial,
        x_init: np.ndarray,
        x_goal: np.ndarray,
        obstaculos: List[Tuple[np.ndarray, float]],
        limites_espaco: Tuple[float, float, float, float] = (-2.5, 2.5, -2.5, 2.5),
        raio_max_rewire: float = 0.95,
        gamma_rrt_star: float = 3.5,
        tol_conexao: float = 0.05,
        raio_inicio: float = 0.30,
    ):
        self.sys = sys
        self.x_init = x_init.copy()
        self.x_goal = x_goal.copy()
        self.obstaculos = obstaculos
        self.limites = limites_espaco
        self.raio_max_rewire = raio_max_rewire
        self.gamma_rrt_star = gamma_rrt_star
        self.tol_conexao = tol_conexao
        self.raio_inicio = raio_inicio

        # Raiz da árvore fica no OBJETIVO (x_goal) com cost-to-go = 0
        no_raiz = NoRRTStar(id_no=0, estado=self.x_goal, id_pai=None, custo_acumulado=0.0)
        self.nos = {0: no_raiz}
        self.contador_id = 1

        # Estatísticas de otimização do RRT*
        self.total_melhorias_sucessor = 0
        self.total_rewires = 0

    def livre_de_colisao(self, traj: List[np.ndarray]) -> bool:
        """Verifica se toda a trajetória respeita limites do mapa e obstáculos."""
        xmin, xmax, ymin, ymax = self.limites
        for pt in traj:
            if not (xmin <= pt[0] <= xmax and ymin <= pt[1] <= ymax):
                return False
            for centro, raio in self.obstaculos:
                if np.linalg.norm(pt - centro) <= raio:
                    return False
        return True

    def raio_vizinhanca_atual(self) -> float:
        """Raio de vizinhança clássico do RRT* limitado ao alcance local do horizonte N."""
        qtd = len(self.nos)
        if qtd <= 1:
            return self.raio_max_rewire
        r = self.gamma_rrt_star * math.sqrt(math.log(qtd + 1.0) / qtd)
        return min(self.raio_max_rewire, r)

    def buscar_vizinho_mais_proximo(self, x_rand: np.ndarray) -> int:
        """Retorna o ID do nó da árvore mais próximo de x_rand."""
        mais_prox = min(
            self.nos.values(),
            key=lambda no: float(np.linalg.norm(no.estado - x_rand)),
        )
        return mais_prox.id_no

    def buscar_vizinhos_no_raio(self, x_centro: np.ndarray, raio: float) -> List[int]:
        """Retorna os IDs de todos os nós dentro do raio especificado."""
        return [
            no.id_no
            for no in self.nos.values()
            if float(np.linalg.norm(no.estado - x_centro)) <= raio
        ]

    def propagar_reducao_custo(self, id_raiz_subarvore: int, delta_custo: float) -> None:
        """Atualiza o cost-to-go de todos os descendentes após um rewiring."""
        pilha = list(self.nos[id_raiz_subarvore].filhos)
        while pilha:
            id_filho = pilha.pop()
            self.nos[id_filho].custo_acumulado += delta_custo
            pilha.extend(self.nos[id_filho].filhos)

    def executar(self, max_iter: int = 350, seed: int = 42) -> Optional[List[np.ndarray]]:
        """Executa o loop principal do Backward RRT* com QP Steering."""
        rng = np.random.default_rng(seed)
        xmin, xmax, ymin, ymax = self.limites

        for _ in range(max_iter):
            # 1. Amostragem (com 15% de viés em direção ao estado INICIAL x_init)
            if rng.random() < 0.15:
                x_rand = self.x_init.copy()
            else:
                x_rand = np.array([rng.uniform(xmin, xmax), rng.uniform(ymin, ymax)])

            # 2. Nó mais próximo na árvore e expansão BACKWARD via QP (R-)
            id_nearest = self.buscar_vizinho_mais_proximo(x_rand)
            no_nearest = self.nos[id_nearest]

            _, traj_inicial, custo_seg_inicial = steer_backward(
                self.sys, no_nearest.estado, x_rand
            )
            if not self.livre_de_colisao(traj_inicial):
                continue

            x_novo = traj_inicial[0]  # Início da trajetória cronológica (estado recém-criado)

            # 3. Busca de vizinhos para otimização local (RRT*)
            raio = self.raio_vizinhanca_atual()
            ids_vizinhos = self.buscar_vizinhos_no_raio(x_novo, raio)

            # 4. ESCOLHA DO MELHOR SUCESSOR (x_novo -> x_cand) usando R+(x_novo)
            melhor_id_pai = id_nearest
            melhor_custo_total = no_nearest.custo_acumulado + custo_seg_inicial
            melhor_traj = traj_inicial

            # Calcula a linearização forward UMA vez em x_novo
            x_barra_f, G_f = construir_matrizes_forward(self.sys, x_novo)

            for id_cand in ids_vizinhos:
                if id_cand == id_nearest:
                    continue
                no_cand = self.nos[id_cand]

                # Limite inferior exato (desigualdade triangular) para evitar QPs desnecessários
                dist_min = float(np.linalg.norm(no_cand.estado - x_novo))
                if no_cand.custo_acumulado + dist_min >= melhor_custo_total:
                    continue

                conectou, traj_cand, custo_seg = tentar_conectar_forward_precomp(
                    self.sys, x_novo, x_barra_f, G_f, no_cand.estado, self.tol_conexao
                )
                if conectou and self.livre_de_colisao(traj_cand):
                    custo_total_cand = no_cand.custo_acumulado + custo_seg
                    if custo_total_cand < melhor_custo_total:
                        melhor_id_pai = id_cand
                        melhor_custo_total = custo_total_cand
                        melhor_traj = traj_cand

            if melhor_id_pai != id_nearest:
                self.total_melhorias_sucessor += 1

            # Insere o novo nó na árvore
            novo_id = self.contador_id
            self.contador_id += 1
            novo_no = NoRRTStar(
                id_no=novo_id,
                estado=x_novo,
                id_pai=melhor_id_pai,
                custo_acumulado=melhor_custo_total,
                trajetoria_para_pai=melhor_traj,
            )
            self.nos[novo_id] = novo_no
            self.nos[melhor_id_pai].filhos.append(novo_id)

            # 5. REWIRING (x_viz -> x_novo) usando R-(x_novo)
            # Calcula a linearização backward UMA vez em x_novo
            x_barra_b, G_b = construir_matrizes_backward(self.sys, x_novo)

            for id_viz in ids_vizinhos:
                if id_viz == melhor_id_pai or id_viz == 0:
                    continue
                no_viz = self.nos[id_viz]

                # Limite inferior exato: só testa QP se for matematicamente possível melhorar
                dist_min = float(np.linalg.norm(x_novo - no_viz.estado))
                if novo_no.custo_acumulado + dist_min >= no_viz.custo_acumulado:
                    continue

                conectou, traj_rewire, custo_seg = tentar_conectar_via_backward_precomp(
                    self.sys, no_viz.estado, x_novo, x_barra_b, G_b, self.tol_conexao
                )
                if conectou and self.livre_de_colisao(traj_rewire):
                    novo_custo_viz = novo_no.custo_acumulado + custo_seg
                    if novo_custo_viz < no_viz.custo_acumulado:
                        # Remove ligação com o sucessor antigo
                        id_pai_antigo = no_viz.id_pai
                        if id_pai_antigo is not None and id_viz in self.nos[id_pai_antigo].filhos:
                            self.nos[id_pai_antigo].filhos.remove(id_viz)

                        # Reconecta x_viz -> x_novo e propaga a economia de custo
                        delta = novo_custo_viz - no_viz.custo_acumulado
                        no_viz.id_pai = novo_id
                        no_viz.custo_acumulado = novo_custo_viz
                        no_viz.trajetoria_para_pai = traj_rewire
                        novo_no.filhos.append(id_viz)

                        self.propagar_reducao_custo(id_viz, delta)
                        self.total_rewires += 1

        return self.extrair_melhor_caminho()

    def obter_melhor_no_inicio(self) -> Optional[int]:
        """Retorna o nó dentro da região inicial com menor cost-to-go até o objetivo."""
        candidatos = [
            no for no in self.nos.values()
            if float(np.linalg.norm(no.estado - self.x_init)) <= self.raio_inicio
        ]
        if not candidatos:
            return None
        return min(candidatos, key=lambda no: no.custo_acumulado).id_no

    def extrair_melhor_caminho(self) -> Optional[List[np.ndarray]]:
        """
        Reconstrói a trajetória no tempo normal (x_init -> x_goal) apenas subindo
        os ponteiros id_pai até a raiz.
        """
        melhor_id = self.obter_melhor_no_inicio()
        if melhor_id is None:
            return None

        caminho = []
        id_atual = melhor_id
        while id_atual is not None:
            no = self.nos[id_atual]
            if no.trajetoria_para_pai:
                caminho.extend(no.trajetoria_para_pai[:-1])
            id_atual = no.id_pai

        caminho.append(self.nos[0].estado.copy())  # Termina exatamente em x_goal
        return caminho


# =============================================================================
# 5. VISUALIZAÇÃO COM MATPLOTLIB
# =============================================================================

def plotar_resultado_rrt_star_backward(
    planejador: PlanejadorRRTStarBackward,
    caminho: Optional[List[np.ndarray]],
) -> None:
    """Plota o campo vetorial, obstáculos, árvore Backward RRT* e trajetória final."""
    xmin, xmax, ymin, ymax = planejador.limites
    fig, ax = plt.subplots(figsize=(8, 8))

    # Campo vetorial estático f(x)
    grid_x = np.linspace(xmin, xmax, 22)
    grid_y = np.linspace(ymin, ymax, 22)
    X, Y = np.meshgrid(grid_x, grid_y)
    U = np.zeros_like(X)
    V = np.zeros_like(Y)
    for i in range(X.shape[0]):
        for j in range(X.shape[1]):
            vel = planejador.sys.f(np.array([X[i, j], Y[i, j]]))
            U[i, j], V[i, j] = vel[0], vel[1]
    ax.quiver(X, Y, U, V, color="steelblue", alpha=0.35, label="Campo Vetorial f(x)")

    # Obstáculos
    for idx, (centro, raio) in enumerate(planejador.obstaculos):
        ax.add_patch(
            Circle(
                (centro[0], centro[1]),
                raio,
                facecolor="dimgray",
                edgecolor="black",
                alpha=0.75,
                label="Obstáculos" if idx == 0 else None,
            )
        )

    # Arestas e nós da árvore Backward RRT*
    rotulo_arvore = True
    for no in planejador.nos.values():
        if no.trajetoria_para_pai:
            pts = np.array(no.trajetoria_para_pai)
            ax.plot(
                pts[:, 0],
                pts[:, 1],
                color="gray",
                linewidth=0.7,
                alpha=0.55,
                label="Árvore Backward RRT*" if rotulo_arvore else None,
            )
            rotulo_arvore = False

    estados = np.array([no.estado for no in planejador.nos.values()])
    ax.scatter(
        estados[:, 0], estados[:, 1], color="darkorange", s=10, alpha=0.65, zorder=3, label="Nós da Árvore"
    )

    # Trajetória final (Início -> Objetivo)
    if caminho is not None:
        pts_caminho = np.array(caminho)
        ax.plot(
            pts_caminho[:, 0],
            pts_caminho[:, 1],
            color="crimson",
            linewidth=2.6,
            zorder=4,
            label="Trajetória Ótima (Início → Objetivo)",
        )

    # Região inicial (alvo da busca reversa)
    ax.add_patch(
        Circle(
            (planejador.x_init[0], planejador.x_init[1]),
            planejador.raio_inicio,
            facecolor="deepskyblue",
            edgecolor="navy",
            alpha=0.25,
            linestyle="--",
            zorder=4,
            label="Região Inicial (x_init)",
        )
    )
    ax.scatter(planejador.x_init[0], planejador.x_init[1], color="navy", s=80, zorder=5)

    # Objetivo (raiz da árvore)
    ax.scatter(
        planejador.x_goal[0],
        planejador.x_goal[1],
        color="darkgreen",
        marker="*",
        s=180,
        zorder=5,
        label="Objetivo / Raiz da Árvore (x_goal)",
    )

    ax.set_xlim(xmin, xmax)
    ax.set_ylim(ymin, ymax)
    ax.set_aspect("equal", adjustable="box")
    ax.set_xlabel("x")
    ax.set_ylabel("y")
    ax.set_title("Backward RRT* com Steering QP (Crescimento a partir do Objetivo)")
    ax.grid(True, linestyle=":", alpha=0.4)
    ax.legend(loc="upper left", fontsize=8)
    plt.tight_layout()
    plt.show()


# =============================================================================
# 6. EXECUÇÃO PRINCIPAL
# =============================================================================

def main() -> None:
    print("=" * 72)
    print("BACKWARD RRT* COM STEERING QP EM CAMPO VETORIAL ESTÁTICO")
    print("=" * 72)

    sys = SistemaCampoVetorial(dt=0.08, N=6, u_max=1.2)
    x_inicio = np.array([-1.8, -1.5])
    x_objetivo = np.array([1.6, 1.5])
    obstaculos = [
        (np.array([-0.4, -0.2]), 0.55),
        (np.array([0.6, 0.5]), 0.50),
    ]

    planejador = PlanejadorRRTStarBackward(
        sys=sys,
        x_init=x_inicio,
        x_goal=x_objetivo,
        obstaculos=obstaculos,
        raio_max_rewire=0.95,
        gamma_rrt_star=3.5,
        tol_conexao=0.05,
        raio_inicio=0.30,
    )

    caminho = planejador.executar(max_iter=350, seed=42)
    melhor_id = planejador.obter_melhor_no_inicio()

    print(f"\nTotal de nós na árvore (sem poda)   : {len(planejador.nos)}")
    print(f"Trocas de melhor sucessor (R+)      : {planejador.total_melhorias_sucessor}")
    print(f"Reconexões / Rewirings (R-)         : {planejador.total_rewires}")

    if caminho is not None and melhor_id is not None:
        custo_final = planejador.nos[melhor_id].custo_acumulado
        print(f"Caminho encontrado com sucesso!     : {len(caminho)} pontos discretos")
        print(f"Custo total acumulado (cost-to-go)  : {custo_final:.4f}")
        print(f"Ponto inicial conectado             : {np.round(caminho[0], 4)}")
        print(f"Ponto final (raiz exata)            : {np.round(caminho[-1], 4)}")
    else:
        print("Nenhum caminho encontrado no limite de iterações.")

    plotar_resultado_rrt_star_backward(planejador, caminho)


if __name__ == "__main__":
    main()