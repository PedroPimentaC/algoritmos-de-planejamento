from pathlib import Path
_BASE_REPO = Path(__file__).resolve().parents[2]
_MAPS_DIR = _BASE_REPO / 'dados' / 'mapas'
_OUTPUTS_DIR = _BASE_REPO / 'resultados'
_OUTPUTS_DIR.mkdir(parents=True, exist_ok=True)

import numpy as np
import matplotlib.pyplot as plt
from coppeliasim_zmqremoteapi_client import RemoteAPIClient

client = RemoteAPIClient()
sim = client.require('sim')

nome_do_sensor = '/MapaCamera' 
sensor = sim.getObject(nome_do_sensor)

img_buffer, res = sim.getVisionSensorImg(sensor)

img_array = np.frombuffer(img_buffer, dtype=np.uint8).reshape((res[1], res[0], 3))

img_array = np.flipud(img_array)

nome_saida = str(_MAPS_DIR / 'mapa_capturado.png')
plt.imsave(nome_saida, img_array)

print(f"Sucesso! Imagem salva como: {nome_saida}")