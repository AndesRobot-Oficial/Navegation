<div align="center">

# martha_ws

**Workspace de MARTHA, la base holonómica de AndesRobot para RoboCup@Home 2027**

![ROS 2 Humble](https://img.shields.io/badge/ROS_2-Humble-22314E?logo=ros&logoColor=white)
![Gazebo Classic 11](https://img.shields.io/badge/Gazebo-Classic_11-F58113)
![Ubuntu 22.04](https://img.shields.io/badge/Ubuntu-22.04_(Docker)-E95420?logo=ubuntu&logoColor=white)

Equipos de **Navegación** y **Estructura** · Colombia

</div>

---

## Qué es esto

El workspace donde Navegación y Estructura construyen a Martha mientras se define el repositorio
general del equipo. Sigue las mismas reglas que [`milo_ws`](https://github.com/alejapinzonf/milo_ws)
(el workspace de Milo) y que la
[arquitectura ROS 2 de AndesRobot](https://alejapinzonf.github.io/Robot_arquitecture_ROS2/):

- **Mismos nombres de paquete** (`andesrobot_*`) y mismo Docker que `milo_ws`, para que unir los
  dos robots en un solo código (`robot:=milo | martha`) sea copiar archivos, no reescribirlos.
- **Mismos tópicos y frames del contrato** desde el primer día: `/cmd_vel`, `/base/odom`,
  `/base/imu`, `/nav/scan`, `base_footprint`, `laser`.
- **Simulación y robot real con el mismo código**: en Gazebo los plugins publican exactamente lo
  que después publican los drivers reales.

Martha: base con **4 ruedas mecanum** (holonómica: avanza, gira y se mueve de lado),
**RPLIDAR A2M8**, IMU, **ESP32** con 4 drivers de motor, torre de perfiles de aluminio y un
portátil arriba.

---

## Contenido

1. [Instalar (una vez por computador)](#1-instalar-una-vez-por-computador)
2. [Simulación](#2-simulación)
3. [Martha física](#3-martha-física)
4. [Todos los comandos](#4-todos-los-comandos)
5. [Qué hay en el repo](#5-qué-hay-en-el-repo)
6. [El contrato: qué publica Martha](#6-el-contrato-qué-publica-martha)
7. [Estado y lo que falta](#7-estado-y-lo-que-falta)
8. [Problemas comunes](#8-problemas-comunes)

> Todo corre dentro de **Docker** (Ubuntu 22.04 + ROS 2 Humble), así que funciona igual en
> cualquier Ubuntu (también 24.04 o 26.04). Tu código vive en tu PC (`~/AndesRobot/Navegation/ros2_ws`) y el
> contenedor lo ve como `/ros2_ws`: editas en tu PC y compilas/corres dentro de Docker con
> `./sim.sh`.

---

## 1. Instalar (una vez por computador)

### Docker

```bash
sudo apt update
sudo apt install -y docker.io docker-compose-v2 docker-buildx git x11-xserver-utils
sudo usermod -aG docker $USER
```

Después **reinicia** el computador (o cierra sesión y vuelve a entrar). Para ver si quedó bien:

```bash
docker run --rm hello-world
```

Tiene que decir `Hello from Docker!`. Si dice *permission denied*, falta reiniciar.

<details>
<summary><b>Solo si tu computador tiene tarjeta NVIDIA</b> (clic para ver)</summary>

```bash
curl -fsSL https://nvidia.github.io/libnvidia-container/gpgkey | sudo gpg --dearmor -o /usr/share/keyrings/nvidia-container-toolkit-keyring.gpg
curl -s -L https://nvidia.github.io/libnvidia-container/stable/deb/nvidia-container-toolkit.list | sed 's#deb https://#deb [signed-by=/usr/share/keyrings/nvidia-container-toolkit-keyring.gpg] https://#g' | sudo tee /etc/apt/sources.list.d/nvidia-container-toolkit.list
sudo apt update
sudo apt install -y nvidia-container-toolkit
sudo nvidia-ctk runtime configure --runtime=docker
sudo systemctl restart docker
```

Sin esto igual funciona, pero Gazebo dibuja con la CPU (más lento).
</details>

### El workspace

Los dos repos de Martha van uno al lado del otro, en la misma carpeta (igual que en el README de
Estructura). Para simular basta este; en el laptop de Martha van los dos:

```bash
mkdir -p ~/AndesRobot && cd ~/AndesRobot
git clone https://github.com/AndesRobot-Oficial/Navegation.git
git clone https://github.com/AndesRobot-Oficial/Structure-Embedded-Systems_MATHA.git
cd Navegation
```

> La **primera vez** que corras `./sim.sh` se demora harto (15-30 min): descarga la imagen de
> Docker y compila todo. Después parte en segundos.

> **¿Ya tienes Ubuntu 22.04 con ROS 2 Humble?** Docker igual es el camino recomendado (todos con
> lo mismo). Si prefieres nativo, instala los paquetes de `docker/Dockerfile` con `apt` y compila
> **fuera** de `ros2_ws/` para no romper el `install/` del contenedor:
> `colcon build --symlink-install --build-base /tmp/martha_build --install-base /tmp/martha_install`

### Solo en el laptop de Martha: nombres fijos para el ESP32 y el lidar

El ESP32 y el RPLIDAR se conectan por USB y los dos usan el mismo chip (CP2102), así que Linux los
llama `ttyUSB0`/`ttyUSB1` en cualquier orden. Las reglas udev de `docker/udev/99-martha.rules`
les dan nombres fijos: **`/dev/martha_esp32`** y **`/dev/martha_lidar`**. Se instalan una vez en
el laptop (no en el contenedor):

1. Conecta **solo el ESP32** y anota su número de serie:
   ```bash
   udevadm info -a -n /dev/ttyUSB0 | grep -m1 'ATTRS{serial}'
   ```
   Repite con **solo el RPLIDAR** conectado.
2. Abre `docker/udev/99-martha.rules` y pon esos números en lugar de `PONER_SERIAL_ESP32` y
   `PONER_SERIAL_LIDAR`. Si salen **iguales**, usa el "plan B" que explica el mismo archivo.
3. Instala y recarga:
   ```bash
   sudo cp docker/udev/99-martha.rules /etc/udev/rules.d/
   ```
   ```bash
   sudo udevadm control --reload-rules && sudo udevadm trigger
   ```
4. Comprueba que aparezcan `ls -l /dev/martha_*`.

En modo robot, `docker/compose.robot.yaml` comparte `/dev` con el contenedor. La **base**
(ESP32) la maneja el driver de Estructura, `andesrobot_base_driver`, que la imagen descarga con
versión fija (`docker/martha.repos`). Escucha `/cmd_vel` y publica `/base/odom` y la TF
`odom → base_footprint` (también arranca `robot_state_publisher`; si ya lo corre otro launch,
`modelo:=false`):

```bash
ros2 launch andesrobot_base_driver base_driver.launch.py
```

Sin las reglas udev: `port:=/dev/ttyUSB0`. Detalle (protocolo, timeout de 500 ms) en el
[README del paquete](https://github.com/AndesRobot-Oficial/Structure-Embedded-Systems_MATHA/tree/main/ros2_ws/src/andesrobot_base_driver).
En el laptop de Martha se lanza desde el repo de Estructura con `./robot.sh base`.

El **LiDAR real** (RPLIDAR A2M8) lo lanza `./robot.sh lidar` y publica `/nav/scan` (frame
`laser`, ~10 Hz): ver [Martha física](#3-martha-física).

---

## 2. Simulación

| Terminal | Comando | Qué hace |
|:-:|---|---|
| 1 | `./sim.sh` | Gazebo con la casa RoboCup@Home + Martha + RViz |
| 2 | `./sim.sh teleop` | manejar a Martha con el teclado |

Martha parte **afuera de la puerta del living**, mirando hacia adentro (la misma partida de Milo).

**Teclas del teleop** (la terminal del teleop tiene que estar seleccionada: haz clic en ella):

```
   u    i    o          i = adelante        , = atrás
   j    k    l          j / l = girar       k = frenar
   m    ,    .          q / z = más rápido / más lento

   Con Shift (U I O J K L M < >) Martha se mueve DE LADO: J = izquierda, L = derecha.
```

En RViz se ven el modelo, el **lidar** (puntos rojos, `/nav/scan`) y la **odometría** (flechas
amarillas, `/base/odom`).

**Revisar solo el modelo** (sin Gazebo): `./sim.sh modelo` abre RViz con Martha y sus frames.

**Apagar:** `Ctrl+C` en la terminal 1 y después `./sim.sh stop`.

### Hacer un mapa nuevo (modo mapeo)

`slam_toolbox` arma el mapa mientras manejas a Martha: es el `slam_node` de la arquitectura
(paquete `andesrobot_slam`). Publica el mapa en `/nav/map` y la TF `map → odom`.

| Terminal | Comando | Qué hace |
|:-:|---|---|
| 1 | `./sim.sh mapear` | Gazebo + Martha + filtro de la torre + slam_toolbox + RViz |
| 2 | `./sim.sh teleop` | manejar a Martha por toda la casa |
| 3 | `./sim.sh mapa mi_casa` | guardar el mapa en `maps/mi_casa.pgm` + `maps/mi_casa.yaml` |

Después: `./sim.sh nav mi_casa`.

**Para que el mapa salga bien:** anda despacio, gira de a poco y vuelve por lugares que ya
pasaste (así slam_toolbox "cierra el lazo" y el mapa cuadra). En RViz se ve crecer el mapa: gris =
no visto, blanco = libre, negro = pared.

> En el mapeo Martha parte **adentro del living**, pasada la puerta, y no afuera como en
> `./sim.sh`: afuera de la casa el lidar no ve nada a menos de 8 m, así que esa zona no queda en el
> mapa y Nav2 no podría planificar desde ahí. `./sim.sh nav <mapa>` parte en ese mismo punto con
> los mapas que no son `casa`. Es la misma regla del robot real: **se navega partiendo donde
> empezó el mapeo**, porque ahí está el origen del mapa.

`./sim.sh mapa` no pisa un mapa que ya existe. Un mapa nuevo todavía no tiene lugares: la
navegación igual arranca (se usa **2D Goal Pose** en RViz) y los lugares se anotan en
`maps/<mapa>_lugares.yaml` como se explica abajo.

### Navegación autónoma: lugares con nombre

El mapa de la casa ya está en `maps/casa.yaml` (lo hizo Milo; en la simulación coincide con el
mundo de Gazebo). Martha parte **afuera de la puerta del living**, mirando hacia adentro.
Informe completo, con la figura de todos los lugares:
[docs/navegacion/README.md](docs/navegacion/README.md). **Guía paso a paso del PPO, el filtro de
seguridad y la búsqueda de objetos:** [docs/navegacion/GUIA.md](docs/navegacion/GUIA.md).

#### Paso 1 · Anotar dónde queda cada cosa

El mapa solo sabe qué está libre y qué está ocupado; no sabe qué es "el sofá". Un **lugar** es
una pose en el mapa: `x`, `y` y hacia dónde mira Martha (`yaw`). Se anotan así, **con
`./sim.sh nav` abierto**:

```bash
./sim.sh shell
ros2 run tf2_ros tf2_echo map base_footprint
```

Lleva a Martha con el teleop (`./sim.sh teleop`) frente a cada lugar, mirándolo, y lee:

```
- Translation: [-3.147, -4.026, -0.000]          ← x, y   (los 2 primeros)
- Rotation: in RPY (radian) [0.000, -0.000, -1.551]   ← yaw (el último)
```

Anótalo en `maps/casa_lugares.yaml`, una línea por lugar:

```yaml
sofa: {x: -3.15, y: -4.03, yaw: -1.55}
dining_table: {x: 1.572, y: -2.738, yaw: 0.398}
```

> En la simulación el mapa coincide con el mundo de Gazebo, así que estas poses sirven siempre
> que vuelvas a abrir la casa.

Hoy hay **28 lugares**: los 6 que se anotaron con Milo, las 18 ubicaciones del rulebook y el
centro de cada sala (de dónde sale cada uno, en el
[informe](docs/navegacion/README.md#origen)). `./sim.sh pruebas` revisa que Martha quepa en cada
uno sin tocar el mapa.

#### Paso 2 · Mandar a Martha a un lugar

**a) A mano** (para entender qué pasa por dentro), en `./sim.sh shell`:

```bash
ros2 action send_goal /nav/navigate_to_pose nav2_msgs/action/NavigateToPose \
  "{pose: {header: {frame_id: map}, pose: {position: {x: 1.572, y: -2.738}, orientation: {z: 0.1977, w: 0.9803}}}}" --feedback
```

Nav2 no recibe el `yaw` directo sino como cuaternión: **`z = sin(yaw/2)`, `w = cos(yaw/2)`**.
La acción lleva el nombre del contrato de la
[arquitectura](https://alejapinzonf.github.io/Robot_arquitecture_ROS2/), `/nav/navigate_to_pose`,
la misma que pedirá `task_orchestrator_node`.

**b) Por nombre:**

| Terminal | Comando | Qué hace |
|:-:|---|---|
| 1 | `./sim.sh nav` | Gazebo + AMCL + Nav2 + el PPO de la tesis + RViz con el mapa `casa` |
| 2 | `./sim.sh ir --lista` | ver tus lugares |
| 2 | `./sim.sh ir sofa` | ir al sofá |
| 2 | `./sim.sh ir sofa base dining_table` | varios seguidos |

También sirve **2D Goal Pose** en RViz (clic en el mapa y arrastrar para la dirección).
Si tocas el teleop le quitas el control a Nav2 mientras aprietes teclas.

**Quién decide las velocidades:** por defecto el **PPO** de la tesis de Nicolás
([`policies/`](policies/README.md)). Nav2 calcula la ruta y la política la sigue. Al llegar a 0.3 m
de la meta, un ajuste simple deja a Martha en la pose y orientación del lugar. Para comparar con el
controlador clásico de Nav2: `./sim.sh nav casa dwb`.

<details>
<summary><b>Cómo fluyen las velocidades</b> (clic para ver)</summary>

```
Nav2 ──────── /nav/cmd_vel_planner ──┐
look_controller ─ /nav/cmd_vel_look ─┼─► twist_mux ─► /cmd_vel ─► Martha
teclado ─────────── /cmd_vel_teleop ─┘   (el teclado tiene prioridad)
```

Es la cadena de la arquitectura. El filtro de seguridad (`andesrobot_safety`) ya existe, pero
todavía no está conectado aquí: cuando se conecte (tarea NAV-10), el mux publicará en
`/nav/cmd_vel_mux` y el filtro en `/cmd_vel`. El lidar pasa antes por un filtro
que borra los postes de la torre (`/nav/scan` → `/nav/scan_filtered`); Nav2 usa el modelo de
movimiento **Omni**, así que Martha puede ir de lado.
</details>

#### Prueba · Buscar un objeto con Visión

El flujo acordado con Visión (de prueba, mientras no estén el orquestador ni el detector real):
el orquestador le dice a Navegación a qué sala ir y a Visión qué objeto buscar. Navegación va a la
sala más probable (`maps/casa_objetos.yaml`) y **gira 360° despacio** (`/nav/search_rotate`,
0.3 rad/s) mientras Visión responde si lo vio (`/vision/object_detected`, `true`/`false`). Si lo
vio, sigue girando hasta que deja de verlo, toma el ángulo del medio como dirección del objeto y
va al mueble de esa sala que queda en esa dirección; si no, a la sala siguiente. Al terminar,
lo encuentre o no, **vuelve a casa**: el waypoint `base` (cámbialo con `--casa <lugar>`).

| Terminal | Comando | Qué hace |
|:-:|---|---|
| 1 | `./sim.sh nav` | la navegación de siempre (incluye el nodo que gira) |
| 2 | `./sim.sh buscar sprite` | una visión simulada "pone" la Sprite en `counter` y Martha la busca |
| 2 | `./sim.sh buscar sprite coffee_table` | la Sprite en el living: primero la busca en la cocina |

La visión simulada solo existe para probar: ve el objeto si queda dentro de un cono de 60°, a menos
de 4 m y sin un muro del mapa en medio. Con el `object_detector_node` real de Visión se corre solo
`ros2 run andesrobot_navigation buscar_objeto sprite`. Los nombres de los tópicos de Visión
(`/vision/object_detected` y `/vision/target_object`) son los de la prueba: falta confirmarlos con
Visión y agregarlos al contrato. Como Visión solo dice `true`/`false` y no dónde está el objeto,
Navegación elige el mueble por esa dirección: con muebles juntos puede equivocarse.


---

## 3. Martha física

En el **laptop de Martha**, con `./robot.sh` (el mismo esquema que el `robot.sh` de `milo_ws`).
Corre en modo robot: el contenedor ve los USB (`docker/compose.robot.yaml`). Antes, una vez:
las [reglas udev](#solo-en-el-laptop-de-martha-nombres-fijos-para-el-esp32-y-el-lidar).

Martha física son **dos repos en el mismo laptop**, cada uno con su contenedor y su `robot.sh`.
Se ven entre sí porque usan la red del host y el mismo `ROS_DOMAIN_ID` (12):

| Repo | Comando | Qué levanta |
|---|---|---|
| [Estructura](https://github.com/AndesRobot-Oficial/Structure-Embedded-Systems_MATHA) | `./robot.sh base` | `base_driver_node` (ESP32, escucha `/cmd_vel`), `odom_ekf_node` (`/base/odom` y la TF `odom → base_footprint`) y el URDF (`robot_state_publisher`) |
| Navegación (este) | `./robot.sh mapear` / `nav <mapa>` | LiDAR, filtro de la torre, slam_toolbox o AMCL + PPO/Nav2, twist_mux y RViz |

Si no llega `/base/odom`, `./robot.sh mapear` y `./robot.sh nav` avisan. Como el URDF lo publica
la base, aquí no se lanza otra vez (`MODELO=true` lo fuerza si la base corre con `modelo:=false`).

### Antes de la prueba: alistar el laptop de Martha

Hazlo el día antes, con internet. Lo de la base (firmware del ESP32 y `./robot.sh base`) está en el
README de Estructura.

1. **Docker** y tu usuario en el grupo `docker` ([Instalar](#1-instalar-una-vez-por-computador)).
2. **Los dos repos**, uno al lado del otro en `~/AndesRobot` ([El workspace](#el-workspace)). Si ya
   estaban, al día:
   ```bash
   cd ~/AndesRobot/Navegation && git checkout main && git pull
   ```
   ```bash
   cd ~/AndesRobot/Structure-Embedded-Systems_MATHA && git checkout main && git pull
   ```
3. **Construir la imagen ya**, no frente al equipo: la primera vez descarga y compila todo (15-30
   min). Es la misma imagen `martha:humble` para los dos repos, así que basta una vez:
   ```bash
   cd ~/AndesRobot/Navegation && ./robot.sh
   ```
4. **Los puertos USB.** Con las [reglas udev](#solo-en-el-laptop-de-martha-nombres-fijos-para-el-esp32-y-el-lidar)
   instaladas son `/dev/martha_esp32` y `/dev/martha_lidar`. Sin ellas, conecta el ESP32 y el
   LiDAR, mira cuál es cuál con `./robot.sh puertos` (o desconectando uno) y pásalos a mano:
   `LIDAR=/dev/ttyUSB1 ./robot.sh nav sitio` aquí y `ESP32=/dev/ttyUSB0 ./robot.sh base` en Estructura.
5. **Probar el LiDAR** sin mover a Martha: `./robot.sh lidar` (paso 1 de abajo).
6. **Avisarle a HRI** qué archivo de lugares usar (ver el aviso al final de esta sección).

### Paso a paso en un sitio nuevo

**0 · La base** (en el repo de Estructura; se deja corriendo):

```bash
./robot.sh base
```

**1 · Revisar el LiDAR** (opcional, no necesita la base):

```bash
./robot.sh lidar
```

En RViz, con Martha quieta: los puntos **grises** son el scan crudo (`/nav/scan`) y los **rojos**
el filtrado (`/nav/scan_filtered`). Sobre los postes de la torre tiene que haber gris sin rojo
encima: el filtro los borró. ~10 scans por segundo: `./robot.sh shell` y `ros2 topic hz /nav/scan`.

**2 · Mapear:**

| Terminal | Comando | Qué hace |
|:-:|---|---|
| 1 | `./robot.sh mapear` | LiDAR + filtro de la torre + slam_toolbox + RViz |
| 2 | `./robot.sh teleop` | manejar a Martha (despacio, volviendo por lugares ya vistos) |
| 3 | `./robot.sh mapa sitio` | guardar el mapa en `maps/sitio.pgm` + `.yaml` |

El mapa nace **donde está Martha al empezar**: ese punto es el origen (`x=0, y=0, yaw=0`). Marca
el piso ahí (cinta) para volver a partir desde el mismo lugar. Después, Ctrl+C en la terminal 1.

**3 · Navegar y anotar los lugares:**

| Terminal | Comando | Qué hace |
|:-:|---|---|
| 1 | `./robot.sh nav sitio` | LiDAR + AMCL + PPO + twist_mux + RViz con ese mapa |
| 2 | `./robot.sh teleop` | llevar a Martha a cada lugar |
| 2 | `./robot.sh lugar sofa` | anotar dónde está Martha ahora como `sofa` en `maps/sitio_lugares.yaml` |

Si Martha no está donde empezó el mapeo: **2D Pose Estimate** en RViz (clic donde está y
arrastrar hacia donde mira). En cada lugar, Martha tiene que quedar **donde debe parar y mirando
hacia donde debe mirar** al llegar. `./robot.sh lugar` con un nombre que ya existe lo corrige.

Los lugares del reto HRI (los nombres que pide `hri_orchestrator`, en su `config/nombres.yaml`):

| Lugar | Para qué |
|---|---|
| `indoor` | la puerta, donde recibe a los invitados |
| `living_room` | la sala |
| `sofa` | donde les ofrece asiento |
| `coat_rack` | donde deja el bolso |

**4 · Probar sin HRI:**

```bash
./robot.sh ir --lista
```
```bash
./robot.sh ir sofa
```

`./robot.sh nav sitio dwb` usa Nav2 (DWB) en vez del PPO, de respaldo.

> **⚠️ HRI con un mapa real.** HRI no manda el nombre del lugar: lee las coordenadas de **su
> propia copia** de los lugares (`waypoints:` en `hri_orchestrator/config/topicos.yaml`, hoy
> `casa_lugares.yaml`, la casa de Gazebo) y manda la pose a `/nav/navigate_to_pose`. Con Martha
> física, esa línea tiene que apuntar al `maps/<sitio>_lugares.yaml` de este repo, el mismo que
> anotó `./robot.sh lugar`. Si no, HRI manda a Martha a las coordenadas del sofá de la casa
> virtual, que en el mapa real son cualquier punto.

> **⚠️ Seguridad.** El filtro de seguridad todavía no está conectado: twist_mux publica directo
> en `/cmd_vel`. Mientras tanto, alguien con el teleop abierto (el teclado le quita el control
> a la navegación) y a mano el botón de apagado de Martha. Si `/cmd_vel` deja de llegar por
> 0.5 s, el ESP32 suelta las ruedas: no frena, Martha rueda unos centímetros.

**Opciones** (se escriben antes del comando):

| Variable | Defecto | Para qué |
|---|---|---|
| `LIDAR=/dev/ttyUSB0` | `/dev/martha_lidar` | puerto del LiDAR si no instalaste las reglas udev |
| `RVIZ=false` | `true` si hay pantalla | no abrir RViz (por SSH); `./robot.sh rviz` lo abre aparte, también desde otro PC de la red |
| `MODELO=true` | lo que diga cada launch | lanzar aquí `robot_state_publisher` (solo si la base corre con `modelo:=false`) |

---

## 4. Todos los comandos

| Comando | Qué hace |
|---|---|
| `./sim.sh` | Gazebo (casa RoboCup@Home) + Martha + RViz |
| `./sim.sh teleop` | manejar con el teclado (con Shift, de lado) |
| `./sim.sh modelo` | solo el URDF en RViz, sin Gazebo |
| `./sim.sh pruebas` | pruebas (pytest) de todos los paquetes |
| `./sim.sh mecanum` | simulación con las ruedas mecanum y ros2_control (ver [Estado](#7-estado-y-lo-que-falta)) |
| `./sim.sh shell` | terminal dentro de Docker |
| `./sim.sh build` | recompilar si cambiaste código |
| `./sim.sh stop` | apagar el contenedor |
| `./sim.sh cpu` / `software` / `sin-gazebo` | sin NVIDIA / render por CPU / sin ventana de Gazebo |
| `./sim.sh gpu` | con qué tarjeta gráfica está dibujando |
| `./sim.sh buscar <objeto> [mueble]` | prueba de búsqueda con una visión simulada |
| `./sim.sh nav [mapa] [ppo\|dwb]` | navegación autónoma con un mapa de `maps/` (por defecto `casa`, con el PPO) |
| `./sim.sh ir <lugar> [...]` | mandar a Martha a uno o varios waypoints (`--lista` para verlos) |
| `./sim.sh mapear` | mapeo: Gazebo + slam_toolbox + RViz |
| `./sim.sh mapa [nombre]` | guardar el mapa en `maps/` (por defecto `sim_AAAAMMDD_HHMM`) |
| `./robot.sh` | en el laptop de Martha: deja listo el contenedor con acceso a los USB |
| `./robot.sh lidar` | LiDAR real + filtro de la torre + RViz (no necesita la base) |
| `./robot.sh mapear` | mapeo con Martha física |
| `./robot.sh mapa [nombre]` | guardar el mapa en `maps/` (por defecto `martha_AAAAMMDD_HHMM`) |
| `./robot.sh nav <mapa> [ppo\|dwb]` | navegación autónoma con Martha física (por defecto, el PPO) |
| `./robot.sh lugar <nombre>` | anotar dónde está Martha ahora como un lugar del mapa con que corre `nav` |
| `./robot.sh ir <lugar>` | mandar a Martha a un lugar del mapa con que corre `nav` |
| `./robot.sh teleop` / `rviz` / `puertos` | teclado / RViz aparte / puertos USB para udev |
| `./robot.sh shell` / `build` / `stop` | igual que en `sim.sh` |

---

## 5. Qué hay en el repo

```
martha_ws/
├── sim.sh                     todo lo de la simulación se lanza desde aquí
├── robot.sh                   y lo de Martha física, desde aquí (en su laptop)
├── docker/                    imagen de Docker (la de milo_ws + lo que necesita Martha)
│   ├── martha.repos           drivers que se compilan en la imagen (RPLIDAR y base, con versión fija)
│   ├── compose.robot.yaml     extra para el laptop de Martha: acceso a los USB-serie
│   └── udev/                  reglas para /dev/martha_esp32 y /dev/martha_lidar (en el host)
├── docs/navegacion/           informe de los lugares con nombre y GUIA.md (PPO, filtro, búsqueda)
├── maps/                      mapa de la casa (casa.pgm + casa.yaml) y sus waypoints
│                              (casa_lugares.yaml), y los mapas reales hechos con Martha
│                              (lab_robotica, salon_real); en Docker se ve como /maps
├── policies/                  política PPO de la tesis (martha_tower_holo_thin_rev.npz); en Docker es /policies
└── ros2_ws/src/
    ├── andesrobot_description   URDF de Martha (COPIA: el original está en el repo de Estructura)
    ├── andesrobot_gazebo        casa RoboCup@Home (y su generador, tools/) y spawn de Martha
    ├── andesrobot_navigation    Nav2 + PPO (ppo_controller), twist_mux, filtro de la torre,
    │                            LiDAR real y waypoints (marcar_lugar los anota en el robot)
    ├── andesrobot_safety        safety_filter_node: frena en la dirección en que se mueve
    ├── andesrobot_slam          modo mapeo: slam_toolbox (en Gazebo y en el robot)
    └── martha_nav               copia de la lógica del PPO de la tesis (no se edita aquí)
```

**El URDF** (`andesrobot_description/urdf/martha.urdf.xacro`) representa a la Martha real. Es de
Estructura: el original vive en el repo
[Structure-Embedded-Systems_MATHA](https://github.com/AndesRobot-Oficial/Structure-Embedded-Systems_MATHA)
y aquí hay una **copia** para la simulación. No la edites aquí: cambia el original y copia la
carpeta completa (ver `andesrobot_description/docs/ROBOT.md`). Argumentos:

| Argumento | Valores | Para qué |
|---|---|---|
| `drive` | `planar` (defecto) / `mecanum` | `planar`: Gazebo mueve el cuerpo directo con `/cmd_vel` (rápido, para navegación). `mecanum`: las 4 ruedas con rodillos y ros2_control (realista, lento) |
| `tower` | `true` (defecto) / `false` | la torre de aluminio; sus postes cruzan el plano del lidar |
| `sim` | `true` / `false` | agrega los plugins de Gazebo (`martha.sim.xacro`) |
| `lidar_samples` | `360` (defecto) | rayos por vuelta del lidar simulado |

> **Regla del URDF:** en los `.xacro` no se escribe nunca *dos puntos seguidos de un espacio*, ni
> en comentarios: con `drive:=mecanum`, `gazebo_ros2_control` lee el URDF como YAML y eso lo
> rompe. `./sim.sh pruebas` lo revisa.

**La casa** (`andesrobot_gazebo/worlds/robocup_casa.world`) es la misma de `milo_ws`: 12.6 × 12.6 m,
puertas de 1.4 m. Se genera con `andesrobot_gazebo/tools/gen_casa_robocup.py`, copiado igual
desde `milo_ws`; si cambia allá, se copian aquí el script y el mundo. Martha (huella 0.58 × 0.41 m, radio de giro 0.44 m) cabe donde cabe
Milo (radio de giro 0.59 m).

---

## 6. El contrato: qué publica Martha

Navegación y Estructura se conectan solo por estos tópicos. En Gazebo los publican los plugins;
en el robot real, los drivers. Nadie más cambia su código al pasar de uno a otro.

| Tópico / TF | Tipo | Quién lo publica | Simulación | Robot real |
|---|---|---|---|---|
| `/cmd_vel` | `geometry_msgs/Twist` (`linear.x`, `linear.y`, `angular.z`) | Navegación (filtro de seguridad) → Estructura | `planar_move` lo recibe | `base_driver_node` → ESP32 |
| `/base/odom` + TF `odom → base_footprint` | `nav_msgs/Odometry` | Estructura | `planar_move` | `odom_ekf_node` (ruedas + IMU) |
| `/base/imu` | `sensor_msgs/Imu` | Estructura | plugin IMU | giro Z del ESP32 (`base_driver_node`) |
| `/nav/scan` | `sensor_msgs/LaserScan`, frame `laser` | Navegación | plugin ray | `sllidar_ros2` (A2M8) |
| `/nav/safety_state` | `std_msgs/String` (`ok`, `slow`, `stop`) | Navegación (filtro de seguridad) | `safety_filter_node` | `safety_filter_node` |

Frames: `base_footprint` (suelo, raíz) → `base_link` → `laser`, `imu_link`, ruedas y torre.
`ROS_DOMAIN_ID` por defecto **12** (Martha); cada persona que simule en la misma red puede usar el
suyo: `ROS_DOMAIN_ID=31 ./sim.sh`.

---

## 7. Estado y lo que falta

**Funciona:** Docker, Martha en la casa RoboCup@Home con `planar_move`, teleop holonómico, lidar e
IMU simulados con los nombres del contrato, pruebas del URDF, navegación autónoma con Nav2 y el PPO
de la tesis sobre el mapa de la casa, con waypoints con nombre, filtro de seguridad a 360° probado en
Gazebo contra cajas (`andesrobot_safety/scripts/prueba_caja.py`), modo mapeo con slam_toolbox en
Gazebo, y `robot.sh` para Martha física (mapear, anotar lugares y navegar; todavía sin probar en el
robot).

**Lo que viene** (en este orden aproximado):

| Equipo | Qué | Paquete |
|---|---|---|
| Estructura | Probar en Martha la base real: puente serie con el ESP32 → `/base/wheel_odom` y `/base/imu`, EKF → `/base/odom` (ya está en la imagen, falta probarlo en el robot) | `andesrobot_base_driver` |
| Estructura | Simulación mecanum completa: puente `/cmd_vel` → `mecanum_drive_controller` → `/base/odom` | `andesrobot_base` |
| Navegación | `/nav/pose` y el servicio `/nav/set_initial_pose` del contrato (hoy AMCL parte en la pose del launch) | `andesrobot_navigation` |
| Navegación | Mapa y `base_zone` propios de Martha (la arquitectura los pide por robot; hoy `base` es la de Milo) | `maps/` |
| Navegación | Conectar el filtro de seguridad: el mux pasa a publicar `/nav/cmd_vel_mux` | `andesrobot_navigation` |
| Navegación | Probar en Martha física `./robot.sh mapear`, `lugar` y `nav` con la base de Estructura | raíz |

---

## 8. Problemas comunes

| Problema | Solución |
|---|---|
| Gazebo o RViz se ven **negros** | `./sim.sh stop` y después `./sim.sh software` |
| `permission denied` con Docker | falta reiniciar después de `usermod -aG docker` |
| Gazebo no abre (`exit 255`) | quedó un Gazebo colgado: `./sim.sh stop` |
| El teleop no responde | haz clic en la terminal del teleop antes de apretar teclas |
| Cambié código y no se nota | `./sim.sh build` (con la simulación abierta en otra terminal) |
| Después de un `git pull`: *file 'xxx.launch.py' was not found* | un launch nuevo en un paquete que ya estaba compilado: `./sim.sh build` |
| `./robot.sh mapear` o `nav` avisa *no llega /base/odom*, y el mapa no crece | falta la base (repo de Estructura) o usa otro `ROS_DOMAIN_ID` |
| Martha no se mueve de lado | el teleop necesita **Shift** apretado (`J` / `L` mayúsculas) |
| Con `./sim.sh nav`, `ir` se queda en *Esperando la acción* o Nav2 rechaza la meta | Nav2 no terminó de activarse (a veces se pierde una respuesta al arrancar, en el log sale `failed to send response`): `Ctrl+C` y otra vez `./sim.sh nav` |

---

<div align="center">
<sub>AndesRobot · RoboCup@Home 2027 · Docker y scripts adaptados de <a href="https://github.com/alejapinzonf/milo_ws">milo_ws</a></sub>
</div>
