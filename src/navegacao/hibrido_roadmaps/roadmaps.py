import numpy as np
import networkx as nx

def world_to_grid(x, y, origem_x, origem_y, resolucao):
    col = int((x - origem_x) / resolucao)
    row = int((y - origem_y) / resolucao)
    return row, col

def grid_to_world(row, col, origem_x, origem_y, resolucao):
    x = origem_x + (col * resolucao) + (resolucao / 2.0)
    y = origem_y + (row * resolucao) + (resolucao / 2.0)
    return x, y

def criar_grafo_e_caminho(grid, start_rc, goal_rc):
    rows, cols = grid.shape
    G = nx.grid_2d_graph(rows, cols)
    
    # Remove as células com obstáculos (onde o valor é 999)
    for r in range(rows):
        for c in range(cols):
            if grid[r, c] == 999:
                if G.has_node((r, c)):
                    G.remove_node((r, c))
                    
    # Retorna o menor caminho gerado pelo grafo
    try:
        caminho = nx.shortest_path(G, source=start_rc, target=goal_rc)
        return caminho
    except nx.NetworkXNoPath:
        print("Erro: Não há caminho possível no grafo.")
        return []