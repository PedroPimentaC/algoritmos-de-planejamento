# Configuração do CoppeliaSim

Este documento lista o que o simulador precisa ter para que os scripts de `src/navegacao/` e `src/coppelia/` funcionem.

## Duas APIs de comunicação

| API | Usada por | Porta |
|---|---|---|
| Remote API **legada** | `src/navegacao/*` e `src/coppelia/executa_rota_rrt.py` | 19999 |
| Remote API **ZeroMQ** | `src/coppelia/captura_cena.py` | padrão do add-on ZeroMQ do CoppeliaSim |

### Remote API legada

1. Copie `sim.py`, `simConst.py` e a biblioteca `remoteApi` para `libs/coppelia_api_legada/`. Instruções em [libs/coppelia_api_legada/README.md](../libs/coppelia_api_legada/README.md).
2. Habilite o serviço do servidor da Remote API legada na porta **19999** no CoppeliaSim (o plugin precisa estar carregado na inicialização). Veja o [manual do lado servidor](https://manual.coppeliarobotics.com/en/remoteApiServerSide.htm).
3. Abra a cena e execute o script. `executa_rota_rrt.py` e os dois híbridos iniciam a simulação ao conectar; `campos_potenciais.py` e `tangent_bug_pid.py` não, então inicie a simulação pelo CoppeliaSim antes de executá-los.

### Remote API ZeroMQ

O cliente `coppeliasim-zmqremoteapi-client` já está em `requirements.txt`. O add-on ZeroMQ do CoppeliaSim precisa estar em execução durante a captura da cena.

## Objetos esperados na cena

Os scripts localizam objetos pelo nome. A cena deve conter:

| Objeto | Usado por | Observação |
|---|---|---|
| `Pioneer_p3dx` | todos os scripts de navegação e `executa_rota_rrt.py` | Robô diferencial |
| `Pioneer_p3dx_leftMotor` e `Pioneer_p3dx_rightMotor` | idem | Juntas das rodas |
| `Pioneer_p3dx_ultrasonicSensor1` a `Pioneer_p3dx_ultrasonicSensor16` | `campos_potenciais.py`, `tangent_bug_pid.py` e os dois híbridos | 16 sensores ultrassônicos |
| `Goal` | `campos_potenciais.py`, `tangent_bug_pid.py` e os dois híbridos | Posição do alvo |
| `/MapaCamera` | `captura_cena.py` | Sensor de visão que fotografa o ambiente |

## Parâmetros do robô e do mapa

| Parâmetro | Valor | Onde aparece |
|---|---|---|
| Distância entre rodas (`L`) | 0,331 m | scripts de navegação e `executa_rota_rrt.py` |
| Raio da roda (`r`) | 0,09751 m | idem |
| Mapa capturado | 256 × 256 px = 10 × 10 m | `executa_rota_rrt.py` |
| Origem do mapa no mundo | (−5, −5) m | `executa_rota_rrt.py` e híbridos |

## Cenas do repositório

Veja [cenas/README.md](../cenas/README.md).
