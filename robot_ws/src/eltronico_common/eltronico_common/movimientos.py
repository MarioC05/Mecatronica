"""Movimientos grabados por checkpoints desde la TUI (pestañas GRABAR y REPETIR).

Un checkpoint es la postura de las cuatro articulaciones (grados respecto al cero guardado, sin
envolver: -244 no es lo mismo que 116 al reproducir el camino). La lista se guarda como JSON en
~/.config/eltronico/movimientos/ (junto a servos.ini) y WalkCycle la recorre en el modo 'replay'.
"""
from datetime import datetime
import json
from pathlib import Path
import re

MAX_CHECKPOINTS = 200
NAME = re.compile(r'^[\w\-]{1,64}$')


class Movimientos:
    def __init__(self, folder):
        self.folder = Path(folder)
        self.checkpoints = []
        self.last_saved = None
        self.saved = self.names()

    def add(self, angles):
        if len(self.checkpoints) >= MAX_CHECKPOINTS:
            raise ValueError(f'Máximo {MAX_CHECKPOINTS} checkpoints por movimiento.')
        if len(angles) != 4 or any(angle is None for angle in angles.values()):
            raise ValueError('Checkpoint: faltan ángulos de las cuatro articulaciones.')
        self.checkpoints.append({int(c): round(float(a), 2) for c, a in angles.items()})
        return len(self.checkpoints)

    def undo(self):
        if not self.checkpoints:
            raise ValueError('No hay checkpoints que borrar.')
        self.checkpoints.pop()

    def clear(self):
        self.checkpoints = []
        self.last_saved = None

    def names(self):
        if not self.folder.is_dir():
            return []
        return sorted((p.stem for p in self.folder.glob('*.json')), reverse=True)

    def save(self, name=None):
        if not self.checkpoints:
            raise ValueError('Lista vacía: confirma algún checkpoint antes de guardar.')
        name = name or datetime.now().strftime('mov_%Y%m%d_%H%M%S')
        if not NAME.match(name):
            raise ValueError('Nombre de movimiento no válido.')
        self.folder.mkdir(parents=True, exist_ok=True)
        path = self.folder / f'{name}.json'
        data = {'nombre': name, 'fecha': datetime.now().isoformat(timespec='seconds'),
                'nota': 'Grados de articulación respecto al cero guardado; clave = canal PCA.',
                'checkpoints': [{str(c): a for c, a in cp.items()} for cp in self.checkpoints]}
        path.write_text(json.dumps(data, indent=1, ensure_ascii=False) + '\n')
        self.last_saved = name
        self.saved = self.names()
        return path

    def load(self, name=None):
        """Checkpoints de un movimiento guardado, o de la lista actual si name es None."""
        if name is None:
            if not self.checkpoints:
                raise ValueError('La lista actual está vacía.')
            return [dict(cp) for cp in self.checkpoints]
        if not NAME.match(str(name)):
            raise ValueError('Nombre de movimiento no válido.')
        path = self.folder / f'{name}.json'
        if not path.is_file():
            raise ValueError(f'No existe el movimiento {name}.')
        points = [{int(c): float(a) for c, a in cp.items()} for cp in json.loads(path.read_text())['checkpoints']]
        if not points or any(sorted(cp) != [0, 1, 2, 3] for cp in points):
            raise ValueError(f'{path}: checkpoints inválidos.')
        return points

    def state(self):
        return {'checkpoints': [[cp[c] for c in range(4)] for cp in self.checkpoints],
                'guardados': self.saved[:30], 'ultimo_guardado': self.last_saved}
