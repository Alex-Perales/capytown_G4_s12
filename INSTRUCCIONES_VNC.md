# CapyTown · Reto LiDAR — Instrucciones de ejecución (REAL VNC VIEWER)

Grupo **G4** · ESAN Robótica de Móviles 2026-I · Plataforma Yahboom + Raspberry Pi 5 · LiDAR MS200 · ROS2 Humble

> **Solo LiDAR + IMU. Nada de cámara.** El reto usa `/scan` (LiDAR) y `/odom` (odometría con IMU del bringup). No se levanta `usb_cam`.

Conéctate por **Real VNC Viewer** a la Raspberry (`10.42.0.1`) y abre una terminal por cada bloque. En el escritorio de la Pi puedes abrir varias pestañas/ventanas de terminal.

---

## SETUP INICIAL (PowerShell, desde tu PC Windows)

Copia los paquetes y scripts a la Raspberry desde el repo `capytown_G4_s12`.

```powershell
ssh pi@10.42.0.1
# (en otra ventana de PowerShell, sin entrar por ssh:)
scp -r "C:\Users\alexp\Documents\GitHub\capytown_G4_s12\box_detector"  pi@10.42.0.1:~/yahboomcar_ws/src/
scp -r "C:\Users\alexp\Documents\GitHub\capytown_G4_s12\behavior_fsm"  pi@10.42.0.1:~/yahboomcar_ws/src/
scp -r "C:\Users\alexp\Documents\GitHub\capytown_G4_s12\scripts"       pi@10.42.0.1:~/yahboomcar_ws/src/
scp -r "C:\Users\alexp\Documents\GitHub\capytown_G4_s12\rviz"          pi@10.42.0.1:~/yahboomcar_ws/src/
```

### Compilar el workspace (una sola vez, o cada vez que cambies el código)

```bash
sh ros2_humble.sh
source /opt/ros/humble/setup.bash
cd ~/yahboomcar_ws
colcon build --packages-select box_detector behavior_fsm --symlink-install
source ~/yahboomcar_ws/install/setup.bash
```

> `--symlink-install` te deja editar los `.py` sin recompilar. Solo recompila si tocas `setup.py`, `package.xml` o agregas archivos nuevos.

---

## terminal1 — Acelerómetro / IMU + odometría (bringup base)

Levanta el robot base: IMU, odometría (`/odom`) y `/cmd_vel`. **Déjala corriendo toda la sesión.**

```bash
sh ros2_humble.sh
source ~/yahboomcar_ws/install/setup.bash && source /opt/ros/humble/setup.bash
ros2 launch yahboomcar_bringup yahboomcar_bringup_launch.py
```

---

## terminal2 — Driver del LiDAR MS200 (`/scan`)

Levanta el LiDAR. **Déjala corriendo toda la sesión.** El nombre del launch puede variar según tu imagen Yahboom; prueba estos en orden:

```bash
sh ros2_humble.sh
source ~/yahboomcar_ws/install/setup.bash && source /opt/ros/humble/setup.bash

# Opción A (la más común en las imágenes Yahboom con MS200):
ros2 launch yahboomcar_bringup yahboomcar_laser_launch.py
# Opción B (si tu imagen trae el paquete del MS200 por separado):
# ros2 launch oradar_lidar ms200_scan.launch.py
# ros2 launch ms200_lidar ms200.launch.py
```

Verifica que `/scan` publica (en cualquier terminal con ROS sourced):

```bash
ros2 topic hz /scan        # debe rondar ~10 Hz
ros2 topic echo /scan --once | head -n 20
```

---

## terminal3 — Parte A: El Censo (detección de cajas) + Parte B: El Guardián (FSM)

Lanza todo el reto: `box_detector` (censo), `metrics_logger` (métricas) y `behavior_fsm` (reacción).

```bash
sh ros2_humble.sh
source ~/yahboomcar_ws/install/setup.bash && source /opt/ros/humble/setup.bash
ros2 launch behavior_fsm capytown.launch.py
```

> **Antes de cada corrida**, edita el ground-truth y el número de corrida en
> `~/yahboomcar_ws/src/box_detector/config/params.yaml` (campos `ground_truth`, `corrida`).
> El `metrics_logger` **apende** una fila a `metricas_lidar.csv` al hacer `Ctrl+C`.

Para correr **solo el censo** (Parte A, sin que el robot se mueva) usa:

```bash
ros2 launch box_detector lidar.launch.py
```

Para activar el **centrado lateral** en CRUCERO (wall_follower):

```bash
ros2 launch behavior_fsm capytown.launch.py usar_wall_follower:=true
```

---

## terminal4 — Visualizar en RViz (clusters / markers de cajas)

Para la captura de RViz del entregable. Ejecuta desde el escritorio VNC (necesita pantalla).

```bash
sh ros2_humble.sh
source ~/yahboomcar_ws/install/setup.bash && source /opt/ros/humble/setup.bash
rviz2 -d ~/yahboomcar_ws/src/rviz/capytown_lidar.rviz
```

Verás: el `/scan` (puntos celestes), las cajas censadas como **cubos naranjas** (`/cajas_markers`) con su número, la odometría y la grilla. **Fixed Frame = `odom`.**

---

## terminal5 — Ver el censo en vivo (PoseArray de cajas)

```bash
sh ros2_humble.sh
source ~/yahboomcar_ws/install/setup.bash && source /opt/ros/humble/setup.bash
ros2 topic echo /cajas_avistadas
```

Cada `pose` es el centroide de una caja en marco `odom`. La cantidad de poses = cajas censadas hasta el momento.

---

## terminal6 — Ver el estado de la FSM y la distancia de parada

```bash
sh ros2_humble.sh
source ~/yahboomcar_ws/install/setup.bash && source /opt/ros/humble/setup.bash

# Distancia a la que el guardián se detuvo frente a la caja (m):
ros2 topic echo /dist_min_parada
# Comando de velocidad que la FSM envía al robot:
ros2 topic echo /cmd_vel
```

Las transiciones de estado (`CRUCERO -> CAJA_EN_PISTA -> PARAR -> ESPERAR_3S -> RODEAR`) se imprimen en el log de **terminal3**.

---

## terminal7 — Grabar la corrida (bag) y graficar

```bash
sh ros2_humble.sh
source ~/yahboomcar_ws/install/setup.bash && source /opt/ros/humble/setup.bash
cd ~
ros2 bag record /scan /odom /cajas_avistadas /cmd_vel /dist_min_parada -o corrida_01
# ... deja correr el carrito por el jirón hasta el final ...
# Ctrl+C para detener la grabación

cd ~/yahboomcar_ws/src/scripts
python3 plot_corrida.py ~/corrida_01      # genera corrida_01.png (trayectoria + cajas)
```

---

## Cierre de cada corrida — métricas

1. En **terminal3**, `Ctrl+C` → `metrics_logger` apende la fila de la corrida a `metricas_lidar.csv` (queda en el directorio desde donde lanzaste).
2. Repite cambiando `ground_truth` y `corrida` (1…10) en el `params.yaml`.
3. Al terminar las 10 corridas, saca la **tasa de detección agregada**:

```bash
cd ~/yahboomcar_ws/src/scripts
python3 resumen_metricas.py ~/yahboomcar_ws/src/box_detector/metricas_lidar.csv
```

Te imprime VP/FP/FN totales, tasa de detección (meta ≥ 80%), error medio (meta ≤ 30 cm) y colisiones (meta = 0), con el veredicto contra la rúbrica.

---

## BONUS — "El Tambo" (estacionamiento perpendicular a 10 cm)

Para la corrida del bonus, cambia en `behavior_fsm/config/params.yaml`:

```yaml
behavior_fsm:
  ros__parameters:
    modo_bonus: 'tambo'      # en vez de 'rodear'
    dist_estacion: 0.10      # 10 cm
    tol_estacion: 0.02       # ±2 cm
```

Recompila si usaste `--symlink-install` no hace falta (es solo YAML, pero el cambio se toma al relanzar). Relanza **terminal3**. El robot, tras esperar 3 s, se alinea perpendicular a la cara de la caja y se detiene a **10 cm ±2**. Verifica con cinta.

---

## Checklist de entregables (sección 7 del reto)

- [ ] Repo Git `capytown_G4_lidar` con `box_detector` y `behavior_fsm` documentados.
- [ ] `metricas_lidar.csv` con las 10 corridas.
- [ ] Captura de RViz con los markers de cajas (terminal4).
- [ ] Video: 5 cajas en posiciones distintas, robot que las censa y no tumba ninguna.
- [ ] Bonus "El Tambo" operativo.

---

## Troubleshooting rápido

| Síntoma | Causa probable | Solución |
|---|---|---|
| `box_detector` no publica nada | No llega `/odom` o `/scan` | Verifica terminal1 y terminal2 con `ros2 topic hz` |
| Detecta paredes como cajas (FP) | `umbral_salto` muy alto o `tolerancia_ancho` muy grande | Baja `umbral_salto` a 0.10, reduce `tolerancia_ancho` |
| Parte una caja en dos | `umbral_salto` muy bajo | Súbelo a 0.15 |
| No detecta cajas (FN) | `min_puntos` muy alto o caja lejana | Baja `min_puntos` a 3, sube `rango_max_deteccion` |
| El robot toca la caja | `dist_parada` muy chica | Súbela a 0.18–0.20 m |
| RViz no muestra markers | Fixed Frame ≠ odom | Cámbialo a `odom` arriba a la izquierda |
| `/scan` no aparece | Launch del LiDAR equivocado | Prueba opciones A/B de terminal2 |
