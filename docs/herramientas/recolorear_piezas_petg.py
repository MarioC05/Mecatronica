"""Recolorea a PETG los renders de pieza que estaban marcados como ABS por error.

El engranaje y el piñón de la rodilla son de PETG (confirmado por el equipo el 20/12/2026).
Toma los renders originales (doc_12-12/renders/abs_derecha_*.png), cambia el naranja ABS
por el azul PETG conservando las mezclas del antialiasing y los guarda como petg_derecha_*.png.
Uso: python3 docs/herramientas/recolorear_piezas_petg.py
"""
from pathlib import Path
import numpy as np
from PIL import Image

ENTREGA = Path(__file__).resolve().parents[2]
ORIGEN = ENTREGA.parent / 'doc_12-12' / 'renders'
DESTINO = ENTREGA / 'docs' / 'figuras'
ABS = np.array([199, 119, 72], float)
PETG = np.array([69, 151, 160], float)

for pieza in ('engranaje', 'pinon_motor'):
    img = np.asarray(Image.open(ORIGEN / f'abs_derecha_{pieza}.png').convert('RGB'), float)
    # Peso del naranja en cada píxel: (R - B) vale 127 en el naranja puro y ~0 en blanco y en el contorno.
    w = np.clip((img[..., 0] - img[..., 2]) / (ABS[0] - ABS[2]), 0, 1)[..., None]
    nueva = np.clip(img + w * (PETG - ABS), 0, 255).astype(np.uint8)
    Image.fromarray(nueva).save(DESTINO / f'petg_derecha_{pieza}.png')
    print('escrito', DESTINO / f'petg_derecha_{pieza}.png')
