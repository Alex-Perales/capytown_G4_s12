#!/usr/bin/env python3
"""
plot_corrida.py
---------------
Grafica una corrida grabada con 'ros2 bag record': dibuja la trayectoria del
robot (/odom) y la posicion final de las cajas censadas (/cajas_avistadas).
Util para la evidencia de la defensa (analisis de resultados, seccion 9).

Uso (dentro del contenedor ROS, con la corrida ya grabada):
    cd ~/yahboomcar_ws/src/scripts
    python3 plot_corrida.py ~/corrida_01

Genera 'corrida_XX.png' junto al bag.
"""

import sys
import os

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message


def leer_bag(ruta):
    storage = rosbag2_py.StorageOptions(uri=ruta, storage_id='sqlite3')
    conv = rosbag2_py.ConverterOptions('', '')
    reader = rosbag2_py.SequentialReader()
    reader.open(storage, conv)

    tipos = {t.name: t.type for t in reader.get_all_topics_and_types()}
    traj = []     # (x, y) del robot
    cajas = []    # ultima lista de (x, y) de cajas

    while reader.has_next():
        topic, data, _ = reader.read_next()
        tipo = tipos.get(topic)
        if tipo is None:
            continue
        msg = deserialize_message(data, get_message(tipo))
        if topic == '/odom':
            p = msg.pose.pose.position
            traj.append((p.x, p.y))
        elif topic == '/cajas_avistadas':
            cajas = [(pp.position.x, pp.position.y) for pp in msg.poses]
    return traj, cajas


def main():
    if len(sys.argv) < 2:
        print('Uso: python3 plot_corrida.py <ruta_del_bag>')
        sys.exit(1)
    ruta = sys.argv[1]
    traj, cajas = leer_bag(ruta)

    fig, ax = plt.subplots(figsize=(8, 6))
    if traj:
        xs, ys = zip(*traj)
        ax.plot(xs, ys, '-', color='#2b6cb0', lw=2, label='Trayectoria robot')
        ax.plot(xs[0], ys[0], 'go', label='Inicio')
        ax.plot(xs[-1], ys[-1], 'ks', label='Fin')
    if cajas:
        cx, cy = zip(*cajas)
        ax.scatter(cx, cy, s=180, marker='s', color='#f59e0b',
                   edgecolor='k', label=f'Cajas censadas ({len(cajas)})')
        for i, (x, y) in enumerate(cajas):
            ax.annotate(f'#{i + 1}', (x, y), textcoords='offset points',
                        xytext=(8, 8), fontsize=9)

    ax.set_title('CapyTown - Reto LiDAR  |  trayectoria y censo de cajas')
    ax.set_xlabel('x (m)  [marco odom]')
    ax.set_ylabel('y (m)  [marco odom]')
    ax.axis('equal')
    ax.grid(True, ls=':', alpha=0.6)
    ax.legend(loc='best')

    salida = os.path.join(os.path.dirname(os.path.abspath(ruta)),
                          os.path.basename(ruta.rstrip('/')) + '.png')
    fig.savefig(salida, dpi=130, bbox_inches='tight')
    print(f'Figura guardada: {salida}')
    print(f'Trayectoria: {len(traj)} puntos  |  cajas censadas: {len(cajas)}')


if __name__ == '__main__':
    main()
