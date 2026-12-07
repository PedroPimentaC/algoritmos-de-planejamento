"""

import math
from dataclasses import dataclass, field
from typing import List, Optional, Tuple
import numpy as np
import matplotlib.pyplot as plt
from matplotlib.patches import Circle
from scipy.optimize import Bounds, minimize

# Normalização
def norm_angle(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))

# Cálculo de distância
def distancia_estado(q1: np.ndarray, q2: np.ndarray, peso_theta: float = 0.3) -> float:
    d_pos = float(np.linalg.norm(q1[:2] - q2[:2]))
    d_ang = abs(norm_angle(float(q1[2] - q2[2])))
    return math.hypot(d_pos, peso_theta * d_ang)


# 1- Modelagem do campo vetorial por um sistema linear:

# Sistema linear afim no controle no espaço de estados q = [x, y, theta]^T
# dq/dt = f(q) + g(q) * u = (A * q + b) + I_3 * u
class SistemaLinearCampoVetorial:

    def __init__(self, dt: float = 0.08, N: int = 6, u_max: Tuple[float, float, float] = (1.2, 1.2, 1.5)):
        self.n = 3  # [x, y, theta]
        self.m = 3  # [u_x, u_y, u_theta]
        self.dt = dt
        self.N = N

        # Campo vetorial linear: termo constante b e rotação linear A
        self.A = np.array([
            [0.0,  -0.35, 0.0],
            [0.35,  0.0,  0.0],
            [0.0,   0.0,  0.0],
        ], dtype=float)
        self.b = np.array([0.25, 0.10, 0.0], dtype=float)
        self.G_in = np.eye(self.n, dtype=float)

        self.u_max = np.array(u_max, dtype=float)
        self.u_min = -self.u_max

    # Campo vetorial linear f(q) = A*q + b
    def f(self, q: np.ndarray) -> np.ndarray:
        return self.A @ q + self.b

    # Matriz de controle g(q) = Identidade 3x3
    def g(self, q: np.ndarray) -> np.ndarray:
        return self.G_in

    def simular_passo_reverso(self, q: np.ndarray, u: np.ndarray) -> np.ndarray:
        # Integra a dinâmica para trás (-dt) via RK4
        dt = self.dt
        k1 = -(self.f(q) + self.g(q) @ u)
        k2 = -(self.f(q + 0.5 * dt * k1) + self.g(q + 0.5 * dt * k1) @ u)
        k3 = -(self.f(q + 0.5 * dt * k2) + self.g(q + 0.5 * dt * k2) @ u)
        k4 = -(self.f(q + dt * k3) + self.g(q + dt * k3) @ u)

        q_ant = q + (dt / 6.0) * (k1 + 2.0 * k2 + 2.0 * k3 + k4)
        q_ant[2] = norm_angle(float(q_ant[2]))
        return q_ant


# 2- Propagação Backward E QP Steering

def construir_matrizes_backward(
    sys: SistemaLinearCampoVetorial, q_k: np.ndarray
) -> Tuple[np.ndarray, np.ndarray]:

    # Constrói q_barra_{k-N} e G_b para o conjunto alcançável reverso R-(q_k)
    # Como o sistema é linear, o Jacobiano é exatamente a matriz A

    n, N, dt = sys.n, sys.N, sys.dt
    I = np.eye(n)
    f_k = sys.f(q_k)
    g_k = sys.g(q_k)

    M_b = I - dt * sys.A
    natural_reverso = np.zeros(n, dtype=float)
    blocos_G = []

    for l in range(N):
        M_pow = np.linalg.matrix_power(M_b, N - 1 - l)
        natural_reverso += dt * (M_pow @ f_k)
        blocos_G.append(-dt * (M_pow @ g_k))

    return q_k - natural_reverso, np.hstack(blocos_G)


def resolver_qp_steering(
    q_barra: np.ndarray,
    G: np.ndarray,
    q_alvo: np.ndarray,
    u_min_vec: np.ndarray,
    u_max_vec: np.ndarray,
    reg_esforco: float = 1e-4,
) -> np.ndarray:
    # Resolve min_U (1/2) U^T H U + c^T U sujeito a u_min <= U <= u_max
    # Ajusta theta do alvo para minimizar o menor arco angular
    q_alvo_adj = q_alvo.copy()
    q_alvo_adj[2] = q_barra[2] + norm_angle(float(q_alvo[2] - q_barra[2]))

    dim_U = G.shape[1]
    H = G.T @ G + reg_esforco * np.eye(dim_U)
    c = G.T @ (q_barra - q_alvo_adj)

    def custo_qp(U: np.ndarray) -> float:
        return 0.5 * float(U.T @ H @ U) + float(c.T @ U)

    def grad_qp(U: np.ndarray) -> np.ndarray:
        return H @ U + c

    U_init = np.clip(-np.linalg.lstsq(H, c, rcond=None)[0], u_min_vec, u_max_vec)
    res = minimize(
        custo_qp,
        U_init,
        method="L-BFGS-B",
        jac=grad_qp,
        bounds=Bounds(u_min_vec, u_max_vec),
        options={"ftol": 1e-10, "gtol": 1e-8, "maxiter": 80},
    )
    return res.x


def steer_backward(
    sys: SistemaLinearCampoVetorial, q_sucessor: np.ndarray, q_rand: np.ndarray
) -> Tuple[np.ndarray, List[np.ndarray]]:
    
    # Expande para trás a partir de q_sucessor em direção a q_rand usando QP reverso
    # Retorna os controles e a trajetória já ordenados no sentido físico (q_novo -> q_sucessor)

    q_barra_b, G_b = construir_matrizes_backward(sys, q_sucessor)
    u_min_stack = np.tile(sys.u_min, sys.N)
    u_max_stack = np.tile(sys.u_max, sys.N)

    U_b = resolver_qp_steering(q_barra_b, G_b, q_rand, u_min_stack, u_max_stack)
    controles_b = U_b.reshape((sys.N, sys.m))

    traj_reversa = [q_sucessor.copy()]
    q_atual = q_sucessor.copy()
    for u_step in controles_b:
        q_atual = sys.simular_passo_reverso(q_atual, u_step)
        traj_reversa.append(q_atual)

    return controles_b[::-1], traj_reversa[::-1]


# 3- Planejador Backward (Caminho reverso)

@dataclass
class NoArvore:
    id_no: int
    estado: np.ndarray                  # [x, y, theta]
    id_pai: Optional[int]               # Nó mais próximo do objetivo
    trajetoria_para_pai: List[np.ndarray] = field(default_factory=list)


class PlanejadorBackwardSimples:
    def __init__(
        self,
        sys: SistemaLinearCampoVetorial,
        q_init: np.ndarray,
        q_goal: np.ndarray,
        obstaculos: List[Tuple[np.ndarray, float]],
        limites: Tuple[float, float, float, float] = (-2.5, 2.5, -2.5, 2.5),
        raio_inicio: float = 0.30,
        tol_theta_inicio: float = 0.35,
    ):
        self.sys = sys
        self.q_init = q_init.copy()
        self.q_goal = q_goal.copy()
        self.obstaculos = obstaculos
        self.limites = limites
        self.raio_inicio = raio_inicio
        self.tol_theta_inicio = tol_theta_inicio

        # Raiz da árvore no OBJETIVO
        self.nos = {0: NoArvore(id_no=0, estado=self.q_goal, id_pai=None)}
        self.contador_id = 1

    def livre_de_colisao(self, traj: List[np.ndarray]) -> bool:
        xmin, xmax, ymin, ymax = self.limites
        for pt in traj:
            if not (xmin <= pt[0] <= xmax and ymin <= pt[1] <= ymax):
                return False
            for centro, raio in self.obstaculos:
                if np.linalg.norm(pt[:2] - centro) <= raio:
                    return False
        return True

    def alcancou_inicio(self, q: np.ndarray) -> bool:
        d_pos = float(np.linalg.norm(q[:2] - self.q_init[:2]))
        d_ang = abs(norm_angle(float(q[2] - self.q_init[2])))
        return d_pos <= self.raio_inicio and d_ang <= self.tol_theta_inicio

    def executar(self, max_iter: int = 400, seed: int = None) -> Optional[List[np.ndarray]]:
        rng = np.random.default_rng(seed)
        xmin, xmax, ymin, ymax = self.limites

        for it in range(1, max_iter + 1):
            # 15% de viés de amostragem para o ponto de partida (x_init, y_init, theta_init)
            # Introduzindo uma certa lógica para guiar um pouco a amostragem dos pontos na direção do objetivo
            if rng.random() < 0.15:
                q_rand = self.q_init.copy()
            else:
                q_rand = np.array([
                    rng.uniform(xmin, xmax),
                    rng.uniform(ymin, ymax),
                    rng.uniform(-math.pi, math.pi),
                ])

            # Nó mais próximo na árvore
            no_near = min(
                self.nos.values(),
                key=lambda no: distancia_estado(no.estado, q_rand),
            )

            # Expansão reversa com QP Steering
            _, traj_forward = steer_backward(self.sys, no_near.estado, q_rand)
            if not self.livre_de_colisao(traj_forward):
                continue

            q_novo = traj_forward[0]
            novo_id = self.contador_id
            self.contador_id += 1
            self.nos[novo_id] = NoArvore(
                id_no=novo_id,
                estado=q_novo,
                id_pai=no_near.id_no,
                trajetoria_para_pai=traj_forward,
            )

            if self.alcancou_inicio(q_novo):
                print(f"Ponto de partida alcançado na iteração {it}!")
                return self.extrair_caminho(novo_id)

        print("Limite de iterações atingido sem alcançar o ponto de partida.")
        return None

    def extrair_caminho(self, id_no_inicial: int) -> List[np.ndarray]:
        # Reconstrói a trajetória no tempo normal (Início -> Objetivo)
        caminho = []
        id_atual = id_no_inicial
        while id_atual is not None:
            no = self.nos[id_atual]
            if no.trajetoria_para_pai:
                caminho.extend(no.trajetoria_para_pai[:-1])
            id_atual = no.id_pai
        caminho.append(self.nos[0].estado.copy())
        return caminho


# 4- Visualizção por meio do matplotlib

def plotar_resultado(
    planejador: PlanejadorBackwardSimples, caminho: Optional[List[np.ndarray]]
) -> None:
    xmin, xmax, ymin, ymax = planejador.limites
    fig, ax = plt.subplots(figsize=(8, 8))

    # Campo vetorial linear f(x, y)
    gx = np.linspace(xmin, xmax, 20)
    gy = np.linspace(ymin, ymax, 20)
    X, Y = np.meshgrid(gx, gy)
    U = np.zeros_like(X)
    V = np.zeros_like(Y)
    for i in range(X.shape[0]):
        for j in range(X.shape[1]):
            vel = planejador.sys.f(np.array([X[i, j], Y[i, j], 0.0]))
            U[i, j], V[i, j] = vel[0], vel[1]
    ax.quiver(X, Y, U, V, color="steelblue", alpha=0.35, label="Campo Vetorial Linear f(q)")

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

    # Árvore reversa
    primeiro = True
    for no in planejador.nos.values():
        if no.trajetoria_para_pai:
            pts = np.array(no.trajetoria_para_pai)
            ax.plot(
                pts[:, 0], pts[:, 1],
                color="gray", linewidth=0.7, alpha=0.55,
                label="Árvore Backward RRT" if primeiro else None,
            )
            primeiro = False

    # Trajetória final + setas de orientação theta
    if caminho is not None:
        pts = np.array(caminho)
        ax.plot(pts[:, 0], pts[:, 1], color="crimson", linewidth=2.5, zorder=4, label="Trajetória (Início → Objetivo)")
        passo_seta = max(1, len(pts) // 15)
        pts_seta = pts[::passo_seta]
        ax.quiver(
            pts_seta[:, 0], pts_seta[:, 1],
            np.cos(pts_seta[:, 2]), np.sin(pts_seta[:, 2]),
            color="darkred", scale=18, width=0.004, zorder=5, label="Orientação θ do robô",
        )

    # Ponto de partida (alvo da busca reversa)
    ax.add_patch(
        Circle(
            (planejador.q_init[0], planejador.q_init[1]),
            planejador.raio_inicio,
            facecolor="deepskyblue", edgecolor="navy", alpha=0.25, linestyle="--", zorder=4,
        )
    )
    ax.scatter(planejador.q_init[0], planejador.q_init[1], color="navy", s=80, zorder=5, label="Início (q_init)")

    # Objetivo (raiz da árvore)
    ax.scatter(
        planejador.q_goal[0], planejador.q_goal[1],
        color="darkgreen", marker="*", s=180, zorder=5, label="Objetivo / Raiz (q_goal)",
    )

    ax.set_xlim(xmin, xmax)
    ax.set_ylim(ymin, ymax)
    ax.set_aspect("equal", adjustable="box")
    ax.set_xlabel("x")
    ax.set_ylabel("y")
    ax.set_title("Backward RRT com QP Steering em Campo Vetorial Linear (x, y, θ)")
    ax.grid(True, linestyle=":", alpha=0.4)
    ax.legend(loc="upper left", fontsize=8)
    plt.tight_layout()
    plt.show()


def main() -> None:
    sys = SistemaLinearCampoVetorial(dt=0.08, N=6, u_max=(1.2, 1.2, 1.5))

    # Estados [x, y, theta]
    q_inicio = np.array([-1.8, -1.5, math.radians(45)])
    q_objetivo = np.array([1.6, 1.5, math.radians(0)])

    obstaculos = [
        (np.array([-0.4, -0.2]), 0.55),
        (np.array([0.6, 0.5]), 0.50),
    ]

    planejador = PlanejadorBackwardSimples(
        sys=sys,
        q_init=q_inicio,
        q_goal=q_objetivo,
        obstaculos=obstaculos,
    )

    caminho = planejador.executar(max_iter=400, seed=None)
    print(f"Total de nós na árvore: {len(planejador.nos)}")
    if caminho is not None:
        print(f"Pontos na trajetória  : {len(caminho)}")
        print(f"Estado inicial (arvore): {np.round(caminho[0], 3)}")
        print(f"Estado final (raiz)    : {np.round(caminho[-1], 3)}")

    plotar_resultado(planejador, caminho)


if __name__ == "__main__":
    main()

    """

import math
from dataclasses import dataclass, field
from typing import List, Optional, Tuple
import numpy as np
import matplotlib.pyplot as plt
from matplotlib.patches import Circle
from scipy.optimize import Bounds, minimize


def norm_angle(a: float) -> float:
    """Normaliza o ângulo para o intervalo [-pi, pi]."""
    return math.atan2(math.sin(a), math.cos(a))


def distancia_estado(x1: np.ndarray, x2: np.ndarray, peso_theta: float = 0.3) -> float:
    """Distância ponderada no espaço de estados (x, y, theta)."""
    d_pos = float(np.linalg.norm(x1[:2] - x2[:2]))
    d_ang = abs(norm_angle(float(x1[2] - x2[2])))
    return math.hypot(d_pos, peso_theta * d_ang)


# =============================================================================
# 1. SISTEMA AFIM NO CONTROLE: dx/dt = f(x) + g(x) u
# =============================================================================

class SistemaCampoVetorialLinear:
    """
    Sistema dinâmico em x = [p_x, p_y, theta]^T:
        dx/dt = f(x) + g(x) * u
    com campo vetorial linear f(x) = A x + b e matriz de entrada g(x) != I_3.
    """

    def __init__(
        self,
        dt: float = 0.08,
        N: int = 5,
        u_max: Tuple[float, float, float] = (1.2, 1.2, 1.5),
    ):
        self.n = 3  # [x, y, theta]
        self.m = 3  # [v_frontal, v_lateral, omega]
        self.dt = dt
        self.N = N

        # Campo vetorial linear f(x) = A x + b
        self.A = np.array([
            [0.0,  -0.35, 0.0],
            [0.35,  0.0,  0.0],
            [0.0,   0.0,  0.0],
        ], dtype=float)
        self.b = np.array([0.25, 0.10, 0.0], dtype=float)

        self.u_max = np.array(u_max, dtype=float)
        self.u_min = -self.u_max

    def f(self, x: np.ndarray) -> np.ndarray:
        """Campo vetorial de deriva f(x) = A x + b."""
        return self.A @ x + self.b

    def jacobiano_f(self, x: np.ndarray) -> np.ndarray:
        """Jacobiano A_k = df/dx avaliado em x_k (constante para f linear)."""
        return self.A

    def g(self, x: np.ndarray) -> np.ndarray:
        """
        Matriz de entrada g(x) != I_3 dependente do estado theta:
        transforma velocidades no referencial do robô (com ganho lateral 0.6)
        para o referencial global [dx/dt, dy/dt, dtheta/dt].
        """
        c = math.cos(float(x[2]))
        s = math.sin(float(x[2]))
        return np.array([
            [c, -0.6 * s, 0.0],
            [s,  0.6 * c, 0.0],
            [0.0, 0.0,    1.0],
        ], dtype=float)

    def propagar_backward_euler_linearizado(
        self, x_k: np.ndarray, controles_b: np.ndarray
    ) -> List[np.ndarray]:
        """
        Reconstrói x_{k-1}, ..., x_{k-N} usando exatamente a recorrência de
        Euler linearizado em torno de x_k (mantendo A_k e g(x_k) locais):
            x_{k-(l+1)} = x_{k-l} - dt * (f(x_k) + A_k (x_{k-l} - x_k)) - dt * g(x_k) u_{k-1-l}
        """
        f_k = self.f(x_k)
        g_k = self.g(x_k)
        A_k = self.jacobiano_f(x_k)

        traj_reversa = [x_k.copy()]
        x_atual = x_k.copy()
        for u_step in controles_b:
            x_atual = (
                x_atual
                - self.dt * (f_k + A_k @ (x_atual - x_k))
                - self.dt * (g_k @ u_step)
            )
            ponto = x_atual.copy()
            ponto[2] = norm_angle(float(ponto[2]))
            traj_reversa.append(ponto)

        return traj_reversa


# =============================================================================
# 2. PROPAGAÇÃO BACKWARD (R-) E QP STEERING
# =============================================================================

def construir_matrizes_backward(
    sys: SistemaCampoVetorialLinear, x_k: np.ndarray
) -> Tuple[np.ndarray, np.ndarray]:
    """
    Monta x_barra_{k-N} e G_b(x_k) conforme a Eq. (7):
        x_{k-N} ~= x_barra_{k-N} + G_b(x_k) U_b
    com U_b = [u_{k-1}^T, u_{k-2}^T, ..., u_{k-N}^T]^T.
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

    x_barra = x_k - drift_reverso
    G_b = np.hstack(blocos_G)
    return x_barra, G_b


def resolver_qp_steering(
    x_barra: np.ndarray,
    G_b: np.ndarray,
    x_d: np.ndarray,
    u_min_vec: np.ndarray,
    u_max_vec: np.ndarray,
) -> np.ndarray:
    """
    Resolve a QP na forma padrão:
        min_U (1/2) U^T H U + c^T U   sujeito a   u_min <= U <= u_max
    com H = G_b^T G_b e c = G_b^T (x_barra - x_d).
    """
    x_d_adj = x_d.copy()
    x_d_adj[2] = x_barra[2] + norm_angle(float(x_d[2] - x_barra[2]))

    H = G_b.T @ G_b
    c = G_b.T @ (x_barra - x_d_adj)

    def custo_qp(U: np.ndarray) -> float:
        return 0.5 * float(U.T @ H @ U) + float(c.T @ U)

    def grad_qp(U: np.ndarray) -> np.ndarray:
        return H @ U + c

    U_init = np.clip(np.linalg.pinv(G_b) @ (x_d_adj - x_barra), u_min_vec, u_max_vec)
    res = minimize(
        custo_qp,
        U_init,
        method="L-BFGS-B",
        jac=grad_qp,
        bounds=Bounds(u_min_vec, u_max_vec),
        options={"ftol": 1e-10, "gtol": 1e-8, "maxiter": 80},
    )
    return res.x


def steer_backward(
    sys: SistemaCampoVetorialLinear, x_k: np.ndarray, x_d: np.ndarray
) -> Tuple[np.ndarray, List[np.ndarray]]:
    """
    Executa o steering reverso a partir de x_k em direção a x_d.
    Retorna controles e trajetória já na ordem cronológica física (x_{k-N} -> x_k).
    """
    x_barra, G_b = construir_matrizes_backward(sys, x_k)
    u_min_stack = np.tile(sys.u_min, sys.N)
    u_max_stack = np.tile(sys.u_max, sys.N)

    U_b = resolver_qp_steering(x_barra, G_b, x_d, u_min_stack, u_max_stack)
    controles_b = U_b.reshape((sys.N, sys.m))

    traj_reversa = sys.propagar_backward_euler_linearizado(x_k, controles_b)
    return controles_b[::-1], traj_reversa[::-1]


# =============================================================================
# 3. PLANEJADOR BACKWARD RRT (OBJETIVO -> INÍCIO)
# =============================================================================

@dataclass
class NoArvore:
    id_no: int
    estado: np.ndarray
    id_pai: Optional[int]
    controles_para_pai: Optional[np.ndarray] = None
    trajetoria_para_pai: List[np.ndarray] = field(default_factory=list)


class PlanejadorBackwardRRT:
    def __init__(
        self,
        sys: SistemaCampoVetorialLinear,
        x_init: np.ndarray,
        x_goal: np.ndarray,
        obstaculos: List[Tuple[np.ndarray, float]],
        limites: Tuple[float, float, float, float] = (-2.5, 2.5, -2.5, 2.5),
        raio_inicio: float = 0.30,
        tol_theta_inicio: float = 0.35,
    ):
        self.sys = sys
        self.x_init = x_init.copy()
        self.x_goal = x_goal.copy()
        self.obstaculos = obstaculos
        self.limites = limites
        self.raio_inicio = raio_inicio
        self.tol_theta_inicio = tol_theta_inicio

        # Raiz da árvore no objetivo
        self.nos = {0: NoArvore(id_no=0, estado=self.x_goal, id_pai=None)}
        self.contador_id = 1

    def livre_de_colisao(self, traj: List[np.ndarray]) -> bool:
        xmin, xmax, ymin, ymax = self.limites
        for pt in traj:
            if not (xmin <= pt[0] <= xmax and ymin <= pt[1] <= ymax):
                return False
            for centro, raio in self.obstaculos:
                if np.linalg.norm(pt[:2] - centro) <= raio:
                    return False
        return True

    def alcancou_inicio(self, x: np.ndarray) -> bool:
        d_pos = float(np.linalg.norm(x[:2] - self.x_init[:2]))
        d_ang = abs(norm_angle(float(x[2] - self.x_init[2])))
        return d_pos <= self.raio_inicio and d_ang <= self.tol_theta_inicio

    def executar(
        self, max_iter: int = 500, seed: Optional[int] = None
    ) -> Optional[List[np.ndarray]]:
        rng = np.random.default_rng(seed)
        xmin, xmax, ymin, ymax = self.limites

        for it in range(1, max_iter + 1):
            if rng.random() < 0.15:
                x_rand = self.x_init.copy()
            else:
                x_rand = np.array([
                    rng.uniform(xmin, xmax),
                    rng.uniform(ymin, ymax),
                    rng.uniform(-math.pi, math.pi),
                ])

            no_near = min(
                self.nos.values(),
                key=lambda no: distancia_estado(no.estado, x_rand),
            )

            controles_f, traj_f = steer_backward(self.sys, no_near.estado, x_rand)
            if not self.livre_de_colisao(traj_f):
                continue

            x_novo = traj_f[0]
            novo_id = self.contador_id
            self.contador_id += 1
            self.nos[novo_id] = NoArvore(
                id_no=novo_id,
                estado=x_novo,
                id_pai=no_near.id_no,
                controles_para_pai=controles_f,
                trajetoria_para_pai=traj_f,
            )

            if self.alcancou_inicio(x_novo):
                print(f"Ponto de partida alcançado na iteração {it}!")
                return self.extrair_caminho(novo_id)

        print("Limite de iterações atingido sem alcançar o ponto de partida.")
        return None

    def extrair_caminho(self, id_no_inicial: int) -> List[np.ndarray]:
        caminho = []
        id_atual = id_no_inicial
        while id_atual is not None:
            no = self.nos[id_atual]
            if no.trajetoria_para_pai:
                caminho.extend(no.trajetoria_para_pai[:-1])
            id_atual = no.id_pai
        caminho.append(self.nos[0].estado.copy())
        return caminho


# =============================================================================
# 4. VISUALIZAÇÃO E EXECUÇÃO
# =============================================================================

def plotar_resultado(
    planejador: PlanejadorBackwardRRT, caminho: Optional[List[np.ndarray]]
) -> None:
    xmin, xmax, ymin, ymax = planejador.limites
    fig, ax = plt.subplots(figsize=(8, 8))

    # Campo vetorial linear f(x)
    gx = np.linspace(xmin, xmax, 20)
    gy = np.linspace(ymin, ymax, 20)
    X, Y = np.meshgrid(gx, gy)
    U = np.zeros_like(X)
    V = np.zeros_like(Y)
    for i in range(X.shape[0]):
        for j in range(X.shape[1]):
            vel = planejador.sys.f(np.array([X[i, j], Y[i, j], 0.0]))
            U[i, j], V[i, j] = vel[0], vel[1]
    ax.quiver(X, Y, U, V, color="steelblue", alpha=0.35, label="Campo Vetorial Linear f(x)")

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

    # Árvore reversa
    primeiro = True
    for no in planejador.nos.values():
        if no.trajetoria_para_pai:
            pts = np.array(no.trajetoria_para_pai)
            ax.plot(
                pts[:, 0], pts[:, 1],
                color="gray", linewidth=0.7, alpha=0.55,
                label="Árvore Backward RRT" if primeiro else None,
            )
            primeiro = False

    # Trajetória encontrada + setas de orientação theta
    if caminho is not None:
        pts = np.array(caminho)
        ax.plot(
            pts[:, 0], pts[:, 1],
            color="crimson", linewidth=2.5, zorder=4, label="Trajetória (Início → Objetivo)",
        )
        passo_seta = max(1, len(pts) // 15)
        pts_seta = pts[::passo_seta]
        ax.quiver(
            pts_seta[:, 0], pts_seta[:, 1],
            np.cos(pts_seta[:, 2]), np.sin(pts_seta[:, 2]),
            color="darkred", scale=18, width=0.004, zorder=5, label="Orientação θ",
        )

    # Ponto de partida e objetivo (raiz)
    ax.add_patch(
        Circle(
            (planejador.x_init[0], planejador.x_init[1]),
            planejador.raio_inicio,
            facecolor="deepskyblue", edgecolor="navy", alpha=0.25, linestyle="--", zorder=4,
        )
    )
    ax.scatter(planejador.x_init[0], planejador.x_init[1], color="navy", s=80, zorder=5, label="Início (x_init)")
    ax.scatter(
        planejador.x_goal[0], planejador.x_goal[1],
        color="darkgreen", marker="*", s=180, zorder=5, label="Objetivo / Raiz (x_goal)",
    )

    ax.set_xlim(xmin, xmax)
    ax.set_ylim(ymin, ymax)
    ax.set_aspect("equal", adjustable="box")
    ax.set_xlabel("x")
    ax.set_ylabel("y")
    ax.set_title("Steering RRT")
    ax.grid(True, linestyle=":", alpha=0.4)
    ax.legend(loc="upper left", fontsize=8)
    plt.tight_layout()
    plt.show()


def main() -> None:
    sys = SistemaCampoVetorialLinear(dt=0.08, N=5, u_max=(1.2, 1.2, 1.5))

    x_inicio = np.array([-1.8, -1.5, math.radians(45)])
    x_objetivo = np.array([1.6, 1.5, math.radians(0)])
    obstaculos = [
        (np.array([-0.4, -0.2]), 0.55),
        (np.array([0.6, 0.5]), 0.50),
    ]

    planejador = PlanejadorBackwardRRT(
        sys=sys,
        x_init=x_inicio,
        x_goal=x_objetivo,
        obstaculos=obstaculos,
    )

    caminho = planejador.executar(max_iter=500, seed=None)
    print(f"Total de nós na árvore: {len(planejador.nos)}")
    if caminho is not None:
        print(f"Pontos na trajetória  : {len(caminho)}")
        print(f"Estado inicial (árvore): {np.round(caminho[0], 3)}")
        print(f"Estado final (raiz)    : {np.round(caminho[-1], 3)}")

    plotar_resultado(planejador, caminho)


if __name__ == "__main__":
    main()