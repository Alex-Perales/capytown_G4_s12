# capytown_G4_lidar — El Censo y el Guardián de las Cajas

Reto clasificatorio LiDAR · ESAN Robótica de Móviles 2026-I · Grupo **G4**
Plataforma: Yahboom + Raspberry Pi 5 · LiDAR 2D MS200 · ROS2 Humble · **solo `/scan` + IMU/`/odom` (sin cámara)**.

El robot recorre *El Jirón Principal*, **censa** las cajas de cartón con el LiDAR (las cuenta y las ubica) y actúa como **guardián**: se detiene a tiempo y las rodea sin tumbarlas.

---

## Estructura del repo

```
capytown_G4_lidar/
├── box_detector/                 # PARTE A — El Censo
│   ├── box_detector/
│   │   ├── lidar_utils.py        # funciones puras: filtro, polar→cart→odom, clustering 1D
│   │   ├── box_detector.py       # nodo: /scan + /odom → /cajas_avistadas + /cajas_markers
│   │   └── metrics_logger.py     # VP/FP/FN, tasa de detección → metricas_lidar.csv
│   ├── config/params.yaml
│   ├── launch/lidar.launch.py
│   └── test/test_lidar_utils.py  # pytest de las funciones puras
├── behavior_fsm/                 # PARTE B — El Guardián
│   ├── behavior_fsm/
│   │   ├── behavior_fsm.py       # FSM reactiva + bonus "El Tambo"
│   │   └── wall_follower.py      # centrado lateral (CRUCERO / bonus Sigue-corredor)
│   ├── config/params.yaml
│   └── launch/capytown.launch.py # lanza A + B + métricas
├── scripts/
│   ├── resumen_metricas.py       # agrega las 10 corridas (tasa agregada)
│   └── plot_corrida.py           # trayectoria + cajas desde un bag
├── rviz/capytown_lidar.rviz      # vista lista para la captura
└── INSTRUCCIONES_VNC.md          # cómo correrlo terminal por terminal
```

---

## Parte A — El Censo (`box_detector`)

Pipeline sobre cada `/scan` (sección 3 del reto):

1. **Filtrado**: descarta `inf`/`nan` y lecturas fuera de `[range_min, range_max]`.
2. **Clustering 1D**: recorre los puntos por ángulo y abre un cluster nuevo cuando el salto de rango entre puntos consecutivos supera `umbral_salto` (0.12 m). Cada caja = grupo compacto de rango similar.
3. **Validación**: acepta el cluster como caja si tiene `≥ min_puntos` (4) y su ancho aparente está en `ancho_caja ± tolerancia_ancho` (0.20 ± 0.10 m). Paredes (muy anchas) y ruido (muy angosto) se rechazan.
4. **Centroide → odom**: `x=r·cosθ, y=r·sinθ` en `base_link`, luego se compone con la pose `(x,y,yaw)` de `/odom` para fijar la caja en el mundo.
5. **Deduplicación**: una detección a `< dist_duplicado` (0.30 m) de una caja ya censada se considera la misma.
6. **Publicación**: `/cajas_avistadas` (`PoseArray`) + `/cajas_markers` (`MarkerArray`, cubos naranjas numerados en RViz).

## Parte B — El Guardián (`behavior_fsm`)

FSM a 10 Hz que vigila el sector frontal `±45°`:

```
CRUCERO ──(d<0.30)──> CAJA_EN_PISTA ──(d<0.15)──> PARAR ──> ESPERAR_3S ──> RODEAR ──> CRUCERO
```

- **PARAR** a `≥ 0.15 m` de la caja — *"no se tumba la mercadería del vecino"*. Publica la distancia de parada en `/dist_min_parada`.
- **RODEAR**: giro ~+30° → avance → giro ~−30° para reincorporarse al carril.
- **Bonus "El Tambo"** (`modo_bonus: tambo`): en vez de rodear, se alinea perpendicular a la cara de la caja y se estaciona a **10 cm ±2**.

---

## Tópicos

| Tópico | Tipo | Dir | Nodo |
|---|---|---|---|
| `/scan` | `sensor_msgs/LaserScan` | sub | box_detector, behavior_fsm |
| `/odom` | `nav_msgs/Odometry` | sub | box_detector |
| `/cajas_avistadas` | `geometry_msgs/PoseArray` | pub | box_detector |
| `/cajas_markers` | `visualization_msgs/MarkerArray` | pub | box_detector |
| `/cmd_vel` | `geometry_msgs/Twist` | pub | behavior_fsm |
| `/dist_min_parada` | `std_msgs/Float32` | pub | behavior_fsm → metrics_logger |

---

## Cómo correrlo

Ver **[INSTRUCCIONES_VNC.md](INSTRUCCIONES_VNC.md)**. Resumen:

```bash
# terminal1: bringup (IMU + /odom)
ros2 launch yahboomcar_bringup yahboomcar_bringup_launch.py
# terminal2: LiDAR (/scan)
ros2 launch yahboomcar_bringup yahboomcar_laser_launch.py
# terminal3: reto completo (A + B + métricas)
ros2 launch behavior_fsm capytown.launch.py
# terminal4: RViz
rviz2 -d ~/yahboomcar_ws/src/rviz/capytown_lidar.rviz
```

Tras las 10 corridas:

```bash
python3 scripts/resumen_metricas.py metricas_lidar.csv
```

---

## Preguntas de defensa (sección 10) — guía de respuestas

**Umbral de salto del clustering.** Usamos `umbral_salto = 0.12 m`: más chico que el salto típico caja↔fondo pero mayor que el ruido entre puntos de una misma cara. Dos cajas a < 40 cm pueden fundirse en un cluster (un FP de “caja ancha”); por eso el filtro de ancho las descarta y reportamos solo lo que mide como caja.

**¿FP o FN, qué es peor?** En el censo un **FP** ensucia el conteo y puede frenar al robot ante un fantasma; un **FN** deja una caja sin contar. La rúbrica penaliza FP (exige `FP=0` en ≥8/10), así que afinamos los umbrales hacia ser **conservadores**: preferimos perder un borde dudoso (riesgo de FN) antes que inventar cajas.

**base_link → odom.** `x=r·cosθ, y=r·sinθ` da el centroide en el marco del robot; lo rotamos por el `yaw` de `/odom` y le sumamos la posición del robot. Es necesario porque sin fijar la caja en `odom` cada barrido la “movería” con el robot y la deduplicación fallaría.

**¿Por qué el LiDAR solo no distingue caja de pared/persona?** El MS200 solo da rango/ángulo en un plano: una pared es un cluster muy ancho, una persona un cluster que se mueve y deforma; ninguna geometría 1D garantiza “es una caja”. Agregaríamos **cámara** (clasificación visual) o un sensor de altura.

**¿El doble de cajas o cajas más pequeñas?** Bajaríamos `umbral_salto` y `min_puntos`, estrecharíamos `ancho_caja`/`tolerancia_ancho`, y subiríamos la separación mínima de montaje. Para cajas chicas conviene acercar `rango_max_deteccion` (más resolución angular cerca).
