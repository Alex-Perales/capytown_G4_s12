#!/usr/bin/env python3
"""
resumen_metricas.py
-------------------
Agrega las 10 corridas de 'metricas_lidar.csv' y reporta la TASA DE DETECCION
agregada (metrica central del censo, seccion 6 del reto), ademas de FP totales,
error medio de posicion y colisiones.

Uso:
    python3 resumen_metricas.py metricas_lidar.csv
    python3 resumen_metricas.py            # asume ./metricas_lidar.csv

No requiere ROS ni dependencias externas (solo la libreria estandar).
"""

import csv
import sys


def _num(x, cast=float, default=0.0):
    try:
        return cast(x)
    except (ValueError, TypeError):
        return default


def main():
    archivo = sys.argv[1] if len(sys.argv) > 1 else 'metricas_lidar.csv'
    try:
        with open(archivo, newline='') as f:
            filas = list(csv.DictReader(f))
    except FileNotFoundError:
        print(f'No se encontro {archivo}. Corre las corridas primero.')
        sys.exit(1)

    if not filas:
        print('El CSV no tiene corridas registradas.')
        sys.exit(1)

    vp = sum(_num(r.get('VP'), int, 0) for r in filas)
    fp = sum(_num(r.get('FP'), int, 0) for r in filas)
    fn = sum(_num(r.get('FN'), int, 0) for r in filas)
    colisiones = sum(_num(r.get('colisiones'), int, 0) for r in filas)

    # Error medio ponderado por VP de cada corrida.
    err_pond = 0.0
    for r in filas:
        err_pond += _num(r.get('error_pos_prom_cm')) * _num(r.get('VP'), int, 0)
    err_medio = err_pond / vp if vp else 0.0

    tasa = vp / (vp + fn) if (vp + fn) else 0.0
    fp_cero = sum(1 for r in filas if _num(r.get('FP'), int, 0) == 0)

    print('=' * 52)
    print(f'  RESUMEN DEL CENSO  ({len(filas)} corridas)  ->  {archivo}')
    print('=' * 52)
    print(f'  VP totales ................ {vp}')
    print(f'  FP totales ................ {fp}')
    print(f'  FN totales ................ {fn}')
    print(f'  TASA DE DETECCION ......... {tasa * 100:.1f} %   (meta >= 80%)')
    print(f'  Error de posicion medio ... {err_medio:.1f} cm  (meta <= 30 cm)')
    print(f'  Corridas con FP = 0 ....... {fp_cero}/{len(filas)}  (meta >= 8/10)')
    print(f'  Colisiones totales ........ {colisiones}   (meta = 0)')
    print('=' * 52)

    # Mini-veredicto contra la rubrica de Implementacion.
    ok_tasa = tasa >= 0.80
    ok_err = err_medio <= 30.0 if vp else False
    ok_fp = fp_cero >= 8
    ok_col = colisiones == 0
    print('  Rubrica (Parte A/B):')
    print(f'    Censo funcional  (tasa>=80%) ........ {"OK" if ok_tasa else "FALTA"}')
    print(f'    Precision censo  (err<=30cm, FP0>=8). {"OK" if (ok_err and ok_fp) else "FALTA"}')
    print(f'    Guardian seguro  (0 colisiones) ..... {"OK" if ok_col else "FALTA"}')
    print('=' * 52)


if __name__ == '__main__':
    main()
