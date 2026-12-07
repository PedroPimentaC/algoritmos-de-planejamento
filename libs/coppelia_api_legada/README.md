# API legada do CoppeliaSim

Esta pasta recebe os arquivos do cliente Python da Remote API legada do CoppeliaSim. Eles pertencem à distribuição do simulador e **não são versionados** neste repositório (veja o `.gitignore`).

## Arquivos necessários

| Arquivo | Uso |
|---|---|
| `sim.py` | Funções do cliente (`simxStart`, `simxGetObjectHandle`, ...) |
| `simConst.py` | Constantes importadas por `sim.py` |
| `remoteApi.dll` | Biblioteca nativa do Windows (`.so` no Linux, `.dylib` no macOS) |

O `sim.py` carrega a biblioteca `remoteApi.*` da própria pasta onde ele está.

## Como obter

Copie os três arquivos da instalação do CoppeliaSim, em `programming/legacyRemoteApi/remoteApiBindings/`, para esta pasta. O caminho exato dos arquivos varia entre versões; consulte o [manual do lado cliente](https://manual.coppeliarobotics.com/en/remoteApiClientSide.htm).

Use a biblioteca do mesmo sistema operacional em que o script será executado.

## Observação

A Remote API legada está obsoleta desde o CoppeliaSim 4.4, em favor da Remote API ZeroMQ. Ela continua sendo usada aqui pelos scripts de `src/navegacao/` e por `src/coppelia/executa_rota_rrt.py`. Apenas `src/coppelia/captura_cena.py` usa a API ZeroMQ.
