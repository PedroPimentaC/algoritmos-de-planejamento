# Guia de contribuição

## Fluxo de trabalho

1. A branch `main` guarda o estado estável. Não faça commits diretamente nela.
2. Crie uma branch por tarefa, com prefixo que indique o tipo de mudança:
   - `feat/` nova funcionalidade (ex.: `feat/rrt-star-diferencial`)
   - `fix/` correção de erro (ex.: `fix/caminho-mapa-capturado`)
   - `docs/` documentação
   - `refactor/` reorganização sem mudar comportamento
3. Abra um pull request para a `main` preenchendo o modelo e aguarde o CI passar.

## Mensagens de commit

Use o padrão [Conventional Commits](https://www.conventionalcommits.org/pt-br/), em português e no imperativo:

```
<tipo>(<escopo>): <resumo curto>

feat(planejadores): adiciona RRT* com cinemática diferencial
fix(coppelia): corrige conversão de pixels para metros na rota
docs(readme): atualiza instruções de execução
```

Tipos: `feat`, `fix`, `docs`, `refactor`, `test`, `chore`. O escopo é a pasta de `src/` afetada (`planejadores`, `navegacao`, `coppelia`, `steering`) ou a área do repositório (`docs`, `ci`).

## Padrões do repositório

- Nomes de pastas, arquivos e módulos em português, sem acentos, em `snake_case`.
- Cada script em `src/` deve poder ser executado a partir da raiz (`python src/<area>/<script>.py`).
- Caminhos de dados e de saída são calculados a partir da raiz do repositório, nunca absolutos.
- Mapas de entrada ficam em `dados/mapas/` e cenas em `cenas/`.
- Saídas geradas vão para `resultados/`, que não é versionada.

## Antes de abrir um pull request

```bash
pip install -r requirements-dev.txt
ruff check src
python -m compileall -q src
```

Execute também o script que você alterou e informe, no pull request, qual cena ou mapa foi usado.

## O que não deve ser versionado

- Arquivos da API legada do CoppeliaSim (`libs/coppelia_api_legada/`, exceto o README).
- PDFs de livros e artigos de terceiros. Cite-os em [docs/referencias.md](docs/referencias.md).
- Conteúdo de `resultados/`, ambientes virtuais, `__pycache__/` e arquivos de editor.
