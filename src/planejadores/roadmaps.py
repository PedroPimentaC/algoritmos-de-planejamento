from pathlib import Path
_BASE_REPO = Path(__file__).resolve().parents[2]
_MAPS_DIR = _BASE_REPO / 'dados' / 'mapas'
_OUTPUTS_DIR = _BASE_REPO / 'resultados'
_OUTPUTS_DIR.mkdir(parents=True, exist_ok=True)

import numpy as np
import matplotlib.pyplot as plt
import matplotlib.image as mpimg
import networkx as nx

# Função para gerar a visualização do mapa, grid, grafo e caminho planejado
def gerar_visualizacao_mapa(caminho_imagem, map_dims, cell_size, start_node, end_node, nome_arquivo_saida):
    print(f"Processando mapa: {caminho_imagem}...")
    
    fig, axs = plt.subplots(2, 2, figsize=(16, 16), dpi=100)

    img_raw = mpimg.imread(caminho_imagem)
    
    if len(img_raw.shape) > 2:
        img_raw = img_raw[:, :, 0]
        
    img = 1 - img_raw

    threshold = 0.5
    img[img > threshold] = 1
    img[img <= threshold] = 0

    axs[0, 0].imshow(img, cmap='Greys', origin='upper')
    axs[0, 0].set_title(f"1. Mapa 2D ({caminho_imagem.split('/')[-1]})")
    axs[0, 0].set_aspect('equal')

    # GRID
    sy, sx = img.shape / map_dims
    rows, cols = (map_dims / cell_size).astype(int)
    grid = np.zeros((rows, cols))

    for r in range(rows):
        for c in range(cols):
            xi = int(c * cell_size * sx)
            xf = int(xi + cell_size * sx)
            yi = int(r * cell_size * sy)
            yf = int(yi + cell_size * sy)
            grid[r, c] = np.sum(img[yi:yf, xi:xf])
            
    grid[grid > threshold] = 1
    grid[grid <= threshold] = 0        

    extent_dims = (0, map_dims[1], map_dims[0], 0)

    axs[0, 1].imshow(img, cmap='Greys', extent=extent_dims, origin='upper')
    axs[0, 1].imshow(grid, cmap='Reds', extent=extent_dims, alpha=.6, origin='upper')
    axs[0, 1].grid(which='major', axis='both', linestyle='-', color='r', linewidth=1)
    axs[0, 1].set_xticks(np.arange(0, map_dims[1]+1, cell_size))
    axs[0, 1].set_yticks(np.arange(0, map_dims[0]+1, cell_size))
    axs[0, 1].set_title(f"2. Discretização (Célula = {cell_size}m)")
    axs[0, 1].set_aspect('equal')

    # GRAFO
    G = nx.grid_2d_graph(rows, cols) 
    for r in range(rows):
        for c in range(cols):
            if grid[r][c] == 1:  
                G.remove_node((r,c))

    pos = {node: (node[1] * cell_size + cell_size / 2, node[0] * cell_size + cell_size / 2) for node in G.nodes()}

    axs[1, 0].imshow(grid, cmap='Greys', extent=extent_dims, origin='upper')
    axs[1, 0].grid(which='major', axis='both', linestyle='-', color='r', linewidth=1)
    axs[1, 0].set_xticks(np.arange(0, map_dims[1]+1, cell_size))
    axs[1, 0].set_yticks(np.arange(0, map_dims[0]+1, cell_size))
    
    tamanho_no = 50 / cell_size 
    nx.draw(G, pos, font_size=3, with_labels=False, node_size=tamanho_no, node_color="purple", ax=axs[1, 0])
    axs[1, 0].set_title("3. Grafo de Navegação")
    axs[1, 0].set_aspect('equal')

    # MENOR CAMINHO
    axs[1, 1].imshow(grid, cmap='Greys', extent=extent_dims, origin='upper')
    
    try:
        path = nx.shortest_path(G, source=start_node, target=end_node)
        nx.draw_networkx_nodes(G, pos, nodelist=path, node_size=tamanho_no * 2, node_color='purple', ax=axs[1, 1])
        axs[1, 1].set_title("4. Caminho Planejado")
    except nx.NodeNotFound as e:
         axs[1, 1].set_title("4. ERRO: Nó inicial ou final numa parede")
         print(f"  -> Aviso: {e}")
    except nx.NetworkXNoPath:
        axs[1, 1].set_title("4. ERRO: Nenhum caminho possível")
        print(f"  -> Aviso: Destino inalcançável para {nome_arquivo_saida}")
        
    axs[1, 1].set_aspect('equal')

    plt.tight_layout()
    plt.savefig(nome_arquivo_saida)
    plt.close(fig) 
    print(f"  -> Salvo com sucesso em: {nome_arquivo_saida}\n")



# Lista de configurações dos mapas a serem gerados
mapas_para_gerar = [
    {
        "imagem": str(_MAPS_DIR / 'cave.png'),
        "dims": np.array([70, 70]),
        "cell_size": 2,
        "start": (1, 1),
        "end": (30, 30),
        "saida": str(_OUTPUTS_DIR / 'resultado_cave.png')
    },
    {
        "imagem": str(_MAPS_DIR / 'maze.png'),
        "dims": np.array([22, 43]),
        "cell_size": 1,
        "start": (1, 1),
        "end": (20, 41),
        "saida": str(_OUTPUTS_DIR / 'resultado_maze.png')
    },
    {
        "imagem": str(_MAPS_DIR / 'mapa_capturado.png'),
        "dims": np.array([10, 10]),
        "cell_size": 0.5,
        "start": (17, 2),
        "end": (4, 16),
        "saida": str(_OUTPUTS_DIR / 'resultado_capturado.png')
    }
    
]


# Loop para gerar os mapas
print("Iniciando geração de mapas...\n")

for mapa in mapas_para_gerar:
    gerar_visualizacao_mapa(
        caminho_imagem = mapa["imagem"],
        map_dims = mapa["dims"],
        cell_size = mapa["cell_size"],
        start_node = mapa["start"],
        end_node = mapa["end"],
        nome_arquivo_saida = mapa["saida"]
    )

print("Todos os mapas foram gerados com sucesso!")