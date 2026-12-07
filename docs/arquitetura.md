# Arquitetura e fluxo de dados

## Visão geral

Os scripts de `src/` são programas independentes, executados a partir da raiz do repositório. Eles se organizam em torno de um fluxo: capturar o mapa do ambiente, planejar uma rota sobre ele e executá-la no simulador.

```mermaid
flowchart LR
    A["Cena no CoppeliaSim<br/>sensor /MapaCamera"] -->|captura_cena.py| B["dados/mapas/mapa_capturado.png"]
    B --> C["Planejadores offline<br/>src/planejadores/"]
    C -->|rrt_estrela_diferencial.py| D["resultados/rota_rrt.txt"]
    D -->|executa_rota_rrt.py| E["Robô Pioneer P3-DX<br/>no CoppeliaSim"]
    F["Navegação reativa e híbrida<br/>src/navegacao/"] --> E
```

Os planejadores também funcionam sem o simulador, a partir de qualquer mapa em `dados/mapas/`.

## Módulos

### `src/planejadores/`: planejamento offline

Trabalham sobre imagens em escala de cinza, nas quais pixels escuros são obstáculos.

| Script | Algoritmo |
|---|---|
| `roadmaps.py` | Discretização em grade, grafo de navegação (NetworkX) e caminho; gera figuras em `resultados/` |
| `rrt_simples.py` | RRT |
| `rrt_estrela.py` | RRT\* |
| `rrt_diferencial.py` | RRT com expansão pela cinemática do robô diferencial |
| `rrt_estrela_diferencial.py` | RRT\* com cinemática do robô diferencial; grava a rota em `resultados/rota_rrt.txt` |

### `src/navegacao/`: navegação executada no simulador

| Script ou pasta | Abordagem |
|---|---|
| `campos_potenciais.py` | Campos potenciais atrativo e repulsivo |
| `tangent_bug_pid.py` | Tangent Bug com controle PID para ir ao alvo e seguir a parede |
| `hibrido_wavefront/` | Wavefront gera subobjetivos; campos potenciais cuidam do desvio local |
| `hibrido_roadmaps/` | Roadmaps geram o caminho em grade; campos potenciais cuidam do desvio local |

### `src/coppelia/`: integração com o simulador

| Script | Função |
|---|---|
| `captura_cena.py` | Lê o sensor `/MapaCamera` e salva `dados/mapas/mapa_capturado.png` |
| `executa_rota_rrt.py` | Lê `resultados/rota_rrt.txt` (pixels), converte para metros e conduz o robô pela rota |

### `src/steering/`: steering por QP

| Script | Conteúdo |
|---|---|
| `steering_simples.py` | RRT\* backward (com reconexão de vizinhos) e steering por Programação Quadrática, estado (x, y), em um campo vetorial estático |
| `steering_inicial.py` | Planejador backward RRT com steering por Programação Quadrática, estado (x, y, θ) |

Não dependem do simulador nem de arquivos de dados.

## Convenções

- **Caminhos**: cada script que lê ou grava arquivos calcula a raiz do repositório a partir de `__file__`, então pode ser executado de qualquer diretório.
- **Mapa capturado**: 256 × 256 px correspondem a 10 × 10 m, com origem do mundo em (−5, −5) m.
- **Saídas**: tudo que os scripts geram vai para `resultados/`, que não é versionada.
- **API do simulador**: veja [configuracao_coppeliasim.md](configuracao_coppeliasim.md).
