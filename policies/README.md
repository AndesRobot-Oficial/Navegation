# Política PPO de navegación local

`martha_tower_holo_thin_rev.npz` es la política de la tesis de Nicolás (PPO, aprendizaje por
refuerzo) para Martha con la torre de aluminio y el elevador de la garra. Es un **planificador
local**: sigue una ruta global y decide la velocidad `(vx, vy, w)` en cada paso a partir del LiDAR.
Corre solo con NumPy (sin PyTorch).

- Origen: `martha_thin_rev_s0` a 1,6M pasos, copiado de `policies/` del repo de la tesis
  ([Mocolax/martha_nav](https://github.com/Mocolax/martha_nav), commit `d9a2d19`). Se entrenó con
  patas delgadas (`--thin-obstacles 0.3`, como las de mesas y sillas), 360 rayos y castigo por ir
  en reversa. De las políticas de la tesis es la que mejor funcionó en el robot real.
- Perfil del robot: `martha_tower` del 2026-11-24 (va dentro del `.npz`, en `settings`): LiDAR a
  0.195 m delante de `base_link` y girado 180°, los 4 postes de la torre y los 2 motores del
  elevador. El cargador lo compara con `martha_nav/robots.py` y falla si no coincide.
- `martha_holo.npz`, la que estaba antes, se quitó: es del perfil viejo (LiDAR a 0.19 m, sin el
  elevador) y el `robots.py` actual ya no la carga. Sigue en el historial de git y en la tesis.

## Contrato de la política

| | Qué es |
|---|---|
| Entrada (98 valores en [-1, 1]) | 90 sectores de 4° del LiDAR (mínimo por sector, codificado `d/(d+1)`, los sectores tapados por la torre y el elevador con valor fijo) · *carrot* `(dist/3 m, ángulo/π)` en el marco del robot · velocidad medida `(vx/0.35, vy/0.25, w/0.8)` · acción anterior |
| Salida (3 valores en [-1, 1]) | `vx` × 0.35 m/s (× 0.15 hacia atrás) · `vy` × 0.25 m/s · `w` × 0.8 rad/s, todo por `speed_scale` (1 por defecto) |
| *Carrot* | punto de la ruta global a 1.5 m por delante del robot, saltando los que caen a < 0.4 m de un obstáculo |
| Ángulos del LiDAR | desde el eje x del robot: `ppo_controller` lee una vez por TF el giro del frame `laser` en `base_footprint` (π en Martha) y lo suma |

## Cómo está integrada

La corre `andesrobot_navigation/ppo_controller.py`, el controlador local de `./sim.sh nav`. Reutiliza
el código de abajo, copiado sin cambios en el paquete `ros2_ws/src/martha_nav`. La carpeta se monta
en el contenedor como `/policies`. Otra política del mismo perfil se prueba con
`politica:=/policies/<archivo>.npz` al lanzar `navigation.launch.py`.

En `martha_nav` ya está el código, sin ROS y probado:

| Archivo de `martha_nav` | Qué hace |
|---|---|
| `martha_nav/ros/numpy_policy.py` | carga el `.npz` y calcula la acción |
| `martha_nav/ros/policy_core.py` | un paso de control: ruta + pose + scan → velocidad, con freno por lado |
| `martha_nav/sim2d/observation.py` | arma la observación y convierte la acción en velocidad |

El nodo original de la tesis (`ppo_local_planner.py`) usa nombres sin prefijo (`/scan`, `/odom`,
`/plan` → `/cmd_vel`). `ppo_controller` usa los del contrato de la arquitectura: lee `/nav/scan`,
`/base/odom` y la ruta global de Nav2, y publica en `/nav/cmd_vel_planner` (no en `/cmd_vel`, que es
solo del filtro de seguridad).
