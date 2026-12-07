# Algoritmos de Planejamento de Trajetória

[![CI](https://github.com/PedroPimentaC/algoritmos-de-planejamento/actions/workflows/ci.yml/badge.svg)](https://github.com/PedroPimentaC/algoritmos-de-planejamento/actions/workflows/ci.yml)

Projeto de Iniciação Científica (UFMG) sobre **planejamento de trajetórias otimizadas** para robôs móveis, com validação em simulação no [CoppeliaSim](https://www.coppeliarobotics.com/).

O repositório reúne três frentes de trabalho:

- **Planejamento offline** sobre mapas 2D em imagem: Roadmaps em grade, RRT, RRT\*, RRT diferencial e RRT\* diferencial.
- **Navegação no simulador** com um robô diferencial Pioneer P3-DX: campos potenciais, Tangent Bug com PID, controladores híbridos (Wavefront e Roadmaps) e seguimento de rotas geradas pelo RRT.
- **Steering por Programação Quadrática (QP)** em campos vetoriais, usado em um RRT\* backward.

## Módulos

| Módulo | Pasta | Conteúdo | Estado |
|---|---|---|---|
| Planejadores | [`src/planejadores/`](src/planejadores) | Roadmaps, RRT, RRT\*, RRT diferencial, RRT\* diferencial | Em revisão |
| Navegação | [`src/navegacao/`](src/navegacao) | Campos potenciais, Tangent Bug PID, híbrido Wavefront, híbrido Roadmaps | Em revisão |
| Integração com o simulador | [`src/coppelia/`](src/coppelia) | Captura do mapa da cena e execução de rotas RRT | Em revisão |
| Steering | [`src/steering/`](src/steering) | Steering QP em campo vetorial com RRT\* backward | Em desenvolvimento |

## Estrutura do repositório

```
algoritmos-de-planejamento/
├── src/
│   ├── planejadores/        planejamento offline sobre mapas PNG
│   ├── navegacao/           navegação reativa e híbrida executada no CoppeliaSim
│   ├── coppelia/            captura de cena e execução de rotas
│   └── steering/            steering QP em campos vetoriais
├── cenas/                   cenas do CoppeliaSim (.ttt)
├── dados/mapas/             mapas 2D de entrada (.png)
├── libs/coppelia_api_legada/  API legada do CoppeliaSim (não versionada, ver README da pasta)
├── docs/                    arquitetura, configuração do simulador, referências e imagens
├── resultados/              saídas geradas pelos scripts (não versionada)
├── .github/                 CI e modelos de issue e pull request
├── pyproject.toml           configuração de lint
└── requirements.txt         dependências
```

## Pré-requisitos

- Python 3.10 ou superior.
- CoppeliaSim com a Remote API legada habilitada na porta 19999 (scripts de navegação e `executa_rota_rrt.py`) e a Remote API ZeroMQ (`captura_cena.py`).
- Os arquivos da API legada (`sim.py`, `simConst.py` e a biblioteca `remoteApi`) copiados para `libs/coppelia_api_legada/`. Veja [libs/coppelia_api_legada/README.md](libs/coppelia_api_legada/README.md).

O projeto foi desenvolvido no Windows.

## Instalação

```bash
python -m venv .venv
.venv\Scripts\activate          # Windows (no Linux/macOS: source .venv/bin/activate)
pip install -r requirements.txt
```

## Como executar

Execute sempre a partir da raiz do repositório.

**Planejamento offline** (não precisa do simulador, usa os mapas de `dados/mapas/`):

```bash
python src/planejadores/roadmaps.py
python src/planejadores/rrt_simples.py
python src/planejadores/rrt_estrela.py
python src/planejadores/rrt_diferencial.py
python src/planejadores/rrt_estrela_diferencial.py    # grava resultados/rota_rrt.txt
```

**Simulador** (abra antes a cena correspondente de [`cenas/`](cenas); requisitos em [docs/configuracao_coppeliasim.md](docs/configuracao_coppeliasim.md)):

```bash
python src/coppelia/captura_cena.py                   # grava dados/mapas/mapa_capturado.png
python src/coppelia/executa_rota_rrt.py               # segue resultados/rota_rrt.txt
python src/navegacao/campos_potenciais.py
python src/navegacao/tangent_bug_pid.py
python src/navegacao/hibrido_wavefront/main.py
python src/navegacao/hibrido_roadmaps/main.py
```

**Steering QP**:

```bash
python src/steering/steering_simples.py
python src/steering/steering_inicial.py
```

## Resultados

Roadmaps em grade: discretização do mapa (com inflação dos obstáculos) e caminho planejado.

| `cave.png` | `maze.png` | `mapa_capturado.png` |
|---|---|---|
| <img src="docs/imagens/roadmaps_cave.png" width="260"> | <img src="docs/imagens/roadmaps_maze.png" width="260"> | <img src="docs/imagens/roadmaps_mapa_capturado.png" width="260"> |

## Estado do projeto

O projeto está em desenvolvimento ativo. Os módulos estão em revisão e podem conter erros que serão corrigidos nas próximas versões.

## Documentação

- [Arquitetura e fluxo de dados](docs/arquitetura.md)
- [Configuração do CoppeliaSim](docs/configuracao_coppeliasim.md)
- [Referências bibliográficas](docs/referencias.md)
- [Guia de contribuição](CONTRIBUTING.md)

## Licença

A definir. Enquanto nenhuma licença for adicionada ao repositório, todos os direitos permanecem reservados aos autores.
