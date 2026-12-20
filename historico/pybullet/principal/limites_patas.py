"""Recorrido del conjunto patas_finales; ángulos de salida en radianes."""
import math

LIMITES_GRADOS = {
    'hip_left': (-3.0, 3.0), 'hip_right': (-3.0, 3.0),
    'knee_left': (-38.0, 0.0), 'knee_right': (-38.0, 0.0),
    'front_pitch': (0.0, 90.0),
}
ERROR_SEGUIMIENTO_GRADOS = 0.5
VELOCIDAD_MAXIMA = math.radians(10)


def limitar_angulo(nombre, angulo):
    if not math.isfinite(angulo):
        raise ValueError('Ángulo no finito')
    if nombre not in LIMITES_GRADOS:
        return angulo
    bajo, alto = map(math.radians, LIMITES_GRADOS[nombre])
    return min(alto, max(bajo, angulo))


def comprobar_estado(angulos):
    """Devuelve el primer eje fuera del margen verificado, o None."""
    margen = ERROR_SEGUIMIENTO_GRADOS
    for nombre, (bajo, alto) in LIMITES_GRADOS.items():
        if nombre not in angulos:
            return nombre + ': falta medida'
        valor = math.degrees(angulos[nombre])
        if not math.isfinite(valor) or not bajo-margen <= valor <= alto+margen:
            return nombre + ': medida fuera del recorrido verificado'
    return None
