# martha_nav: copia de la lógica del PPO

**No se edita aquí.** Es una copia sin cambios de lo que necesita la política para correr en el
robot, del repo de la tesis [`Mocolax/martha_nav`](https://github.com/Mocolax/martha_nav), rama
`feat/sim2d-training`, commit `d9a2d19` (2026-11-30, la versión presentada al jurado), el de la
política `martha_tower_holo_thin_rev`. Si cambia allá, se vuelve a copiar junto con
`policies/martha_tower_holo_thin_rev.npz`: el cargador rechaza una política entrenada con otro
perfil de `robots.py`. La excepción es `sim2d/dynamics.py`, que sigue en la versión del 30 oct
(commit `ea34bc4`): de ahí solo se usa `DT`, el periodo de control; lo nuevo de la tesis es para
entrenar.

Se copia, en vez de agregarlo a `docker/martha.repos`, porque `docker/` tiene que ser igual al del
repo de Estructura (ver `docker/compose.yaml`). El entrenamiento no viene aquí: corre solo con
numpy, scipy y pyyaml, que ya están en la imagen.

| Módulo | Qué hace |
|---|---|
| `martha_nav/ros/numpy_policy.py` | carga el `.npz` y calcula la acción |
| `martha_nav/ros/policy_core.py` | un paso de control, con el freno por lado |
| `martha_nav/ros/scan_adapter.py`, `ros/common.py` | del `LaserScan` a arreglos (con el giro del LiDAR), y utilidades |
| `martha_nav/sim2d/observation.py` | arma la observación y convierte la acción en velocidad |
| `martha_nav/sim2d/planner.py`, `sim2d/dynamics.py` | la ruta, el *carrot* y el periodo de control |
| `martha_nav/robots.py`, `learning/__init__.py` | el perfil de Martha (`martha_tower`: LiDAR a 0.195 m, torre y elevador) y una utilidad del modelo |

El nodo ROS que la usa es `andesrobot_navigation/ppo_controller.py`.
