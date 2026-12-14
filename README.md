# FR3 Pick and Place

Paquete de **ROS 2 Jazzy** que implementa una secuencia básica de recogida y
colocación para un Franka Research 3 (FR3) mediante **MoveIt 2** y la
arquitectura de control de Franka.

El repositorio contiene dos modos de uso:

- **Simulación cinemática** con hardware falso: permite validar los waypoints,
  el flujo de ejecución, la escena de MoveIt y el funcionamiento de la
  integración EMG sin enviar comandos a un robot físico.
- **Hardware real**, integrado con una puerta de seguridad EMG: incluye
  comprobaciones explícitas para armar y solicitar el ciclo.

> [!WARNING]
> La secuencia actual **no está validada para ejecución física**. Los waypoints
> y los parámetros de pinza son provisionales. En hardware real deben revisarse
> el puesto, las trayectorias, la escena de colisión, el objeto y la pinza por
> personal autorizado antes de habilitar movimiento.

## Cómo funciona

La secuencia parte de `home`, se aproxima al punto de recogida, abre la pinza,
se mueve a `pick`, ejecuta un grasp, retrae el objeto y lo transporta hasta
`place`. Al llegar abre la pinza y vuelve a `home`.

```text
home
  -> approach_pick
  -> pick
  -> approach_pick
  -> approach_place
  -> place
  -> approach_place
  -> home
```

El nodo principal, `pick_and_place_node`, carga los parámetros articulares,
planifica cada segmento con MoveIt y controla la pinza mediante las acciones
`/franka_gripper/move` y `/franka_gripper/grasp`. La ejecución solo es posible
cuando el parámetro `enabled` es `true`; por defecto está deshabilitada.

### Integración EMG

El receptor `myofranka_receptor_fr3.py` puede convertir un estado EMG clasificado
en una solicitud de ciclo. Requiere reposo EMG estable para armar, acepta la
cocontracción sostenida como orden y desarma el sistema después de cada ciclo.

La puerta publica estado en `/myofranka/estado_control` y consume:

- `/emg/state`: estado EMG, donde `0` es reposo y `3` cocontracción.
- `/myofranka/orden`: orden textual `INICIAR_CICLO`.

Antes de armar exige explícitamente:

- `permitir_movimiento`
- `mapa_verificado`
- `habilitar_pinza`

Además, valida que la señal EMG esté vigente. Si se pierde o caduca, bloquea
nuevos ciclos. **La pérdida de EMG no interrumpe un ciclo que ya comenzó**:
debe usarse el procedimiento de parada de emergencia aprobado en el puesto.

## Requisitos

El flujo de simulación probado corresponde a:

- Ubuntu Linux
- ROS 2 Jazzy
- MoveIt 2
- `franka_ros2` / paquetes Franka
- `franka_fr3_moveit_config`
- Acceso al workspace que contiene este paquete
- Colcon

El código usa C++17 y también incluye scripts Python 3.

La guía de hardware admite una instalación ROS 2 Humble distinta en el ordenador
del puesto, pero esta combinación no ha sido validada automáticamente. Consulta
[la guía de puesta en marcha](GUIA_PUESTA_EN_MARCHA_ROBOT.md) antes de intentar
cualquier ejecución real.

## Compilación

Desde la raíz del workspace:

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-select franka_fr3_moveit_config \
  fr3_pick_and_place --symlink-install
source install/setup.bash
```

Si Conda está activo, desactívalo antes de cargar el entorno ROS:

```bash
source "$(conda info --base)/etc/profile.d/conda.sh"
conda deactivate
source /opt/ros/jazzy/setup.bash
```

Comprueba que el paquete está disponible:

```bash
ros2 pkg prefix fr3_pick_and_place
ros2 pkg prefix franka_fr3_moveit_config
```

## Ejecución en simulación

El lanzamiento de simulación usa hardware falso y no inicia Gazebo ni controla
motores físicos. Es una reproducción cinemática que reflejará las posiciones
comandadas en `/joint_states` y permite inspeccionar la planificación en RViz.
No valida dinámicas físicas, contacto real ni fuerza de agarre.

En una terminal:

```bash
cd ~/UA/MyoFranka
export ROS_DOMAIN_ID=42
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch fr3_pick_and_place simulation.launch.py \
  use_rviz:=true run_sequence:=true
```

En otra terminal, solicita un ciclo:

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 service call /pick_and_place/start_cycle \
  std_srvs/srv/Trigger "{}"
```

Espera una respuesta con `success: true` antes de detener el lanzamiento.
Para inspeccionar el movimiento sin RViz:

```bash
ros2 topic echo /joint_states
```

La simulación puede ejecutarse sin RViz con `use_rviz:=false`. Si RViz no inicia
desde el terminal integrado de VS Code Snap, utiliza una terminal Ubuntu normal.

### Reinicio de la escena

La simulación crea un cubo virtual de 4 cm en la posición definida por
`config/simulation.yaml`. Al cerrar el gripper simulado, el cubo se adjunta a
`fr3_hand_tcp` mediante una escena de planificación adjunta. Al abrirlo se
desadjunta en la posición de colocación.

Después de un ciclo, reinicia completamente el lanzamiento antes de iniciar otro
si necesitas restaurar el cubo en su posición inicial de recogida.

## Ejecución con hardware real

El lanzamiento integrado de hardware real es:

```bash
source /opt/ros/humble/setup.bash
cd ~/ros2_ws
source install/setup.bash
ros2 launch fr3_pick_and_place myofranka_control.launch.py \
  robot_ip:=IP_REAL_DEL_ROBOT
```

Con los valores predeterminados, la secuencia y el receptor EMG comienzan
desarmados. Antes de habilitar movimiento es necesario:

1. Confirmar con el responsable del puesto la IP y el estado operativo del FR3.
2. Tener FCI habilitada y conocer el procedimiento de parada de emergencia.
3. Verificar `home`, todos los waypoints y los límites articulares.
4. Configurar y validar la escena de colisión de MoveIt.
5. Validar en persona la pinza, el objeto, el ancho de agarre y la fuerza.
6. Confirmar que las versiones de Franka, MoveIt y ROS 2 son compatibles.
7. Planificar primero sin ejecutar y revisar cada trayectoria.

El parámetro `enabled` debe cambiarse a `true` en
`config/pick_and_place.yaml` solo después de estas comprobaciones. Al habilitar
el nodo, el sistema estará listo para aceptar ciclos y puede comenzar
inmediatamente al recibir una solicitud.

No uses `simulation.launch.py` para controlar el FR3 real. No ejecutes
simultáneamente otro `franka_bringup` o `moveit.launch.py`, pues puede iniciar
controladores duplicados.

Sigue los procedimientos completos en
[GUIA_PUESTA_EN_MARCHA_ROBOT.md](GUIA_PUESTA_EN_MARCHA_ROBOT.md).

## Integración EMG por red

La integración prevista separa dos equipos:

```text
Noraxon MR3
  -- HTTP/Ethernet --> PC MATLAB
  -- ROS 2/DDS     --> PC de simulación
                         |
                         +-- MyoFrankaCycleGate
                         +-- MoveIt / hardware falso
```

El PC MATLAB clasifica la señal y publica `/emg/state` y
`/myofranka/orden`. El paquete no procesa muestras EMG crudas.

La puerta puede iniciarse para simulación con permisos explícitos:

```bash
ros2 run fr3_pick_and_place myofranka_receptor_fr3.py --ros-args \
  -p permitir_movimiento:=true \
  -p mapa_verificado:=true \
  -p habilitar_pinza:=true
```

Después, mantener reposo EMG estable durante al menos `0.35 s`, armar con:

```bash
ros2 service call /myofranka/armar std_srvs/srv/Trigger "{}"
```

Una cocontracción sostenida solicita `INICIAR_CICLO`. La puerta permanece armada
solo para un ciclo y vuelve a desarmarse al terminar.

La configuración detallada de dominio ROS 2, red, DDS y MATLAB está en
[GUIA_EMG_RED_SIMULACION.md](GUIA_EMG_RED_SIMULACION.md).

## Configuración

### `config/pick_and_place.yaml`

Contiene la configuración del nodo de secuencia:

- `enabled`: habilita el servicio de ejecución.
- `planning_group`: grupo de planificación, normalmente `fr3_arm`.
- `joint_names`: nombres y orden de las siete articulaciones.
- `home`: postura inicial y final.
- `waypoints`: posiciones articulares en radianes.
- `planning_time`: tiempo máximo de planificación.
- `velocity_scaling` y `acceleration_scaling`: factores de velocidad y
  aceleración, en el intervalo `(0, 1]`.
- `gripper`: apertura, ancho de grasp, velocidad, fuerza y tolerancias.

Los parámetros vigentes son:

| Parámetro | Valor actual |
|---|---:|
| `planning_time` | 5 s |
| `velocity_scaling` | 0.1 |
| `acceleration_scaling` | 0.1 |
| Apertura de pinza | 0.08 m |
| Ancho de grasp | 0.035 m |
| Fuerza de grasp | 10 N |

### `config/simulation.yaml`

Define el objeto virtual usado por los scripts de simulación:

- Frame de planificación: `base`
- Nombre: `pick_object`
- Forma: cubo de `0.04 x 0.04 x 0.04 m`
- Pose de recogida: configurable mediante posición y orientación
- Links a los que se permiten contactos con el objeto

### `config/fr3_simulation_ros_controllers.yaml`

Configura el `JointTrajectoryController` y los broadcasters necesarios para la
simulación con hardware falso.

## Interfaces ROS 2

| Tipo | Nombre | Uso |
|---|---|---|
| Servicio | `/pick_and_place/start_cycle` | Solicita un ciclo |
| Acción | `/franka_gripper/move` | Abre o mueve la pinza |
| Acción | `/franka_gripper/grasp` | Ejecuta el grasp |
| Servicio | `/myofranka/armar` | Arma la puerta EMG |
| Servicio | `/myofranka/desarmar` | Desarma la puerta EMG |
| Topic | `/emg/state` | Estado EMG clasificado |
| Topic | `/myofranka/orden` | Órdenes EMG |
| Topic | `/myofranka/estado_control` | Estado textual de la puerta |

## Nodos y lanzamientos

| Archivo | Función |
|---|---|
| `src/pick_and_place_node.cpp` | Planifica y ejecuta la secuencia |
| `scripts/simulation_setup.py` | Añade el cubo virtual y permite contactos |
| `scripts/simulated_gripper.py` | Simula las acciones de pinza y adjunta objetos |
| `scripts/myofranka_receptor_fr3.py` | Puerta de seguridad para solicitudes EMG |
| `launch/simulation.launch.py` | Stack completo de simulación |
| `launch/pick_and_place.launch.py` | Nodo de secuencia con descripción del robot |
| `launch/myofranka_control.launch.py` | Stack integrado de hardware real y EMG |

## Limitaciones y seguridad

- Los waypoints actuales no han sido validados con el objeto físico ni con el
  entorno real.
- MoveIt planifica los puntos de forma independiente; no garantiza una trayectoria
  cartesiana recta entre ellos.
- La velocidad y aceleración están reducidas a un 10 % en la configuración actual,
  pero esto no reemplaza la evaluación de riesgos ni los límites del puesto.
- La simulación no simula masa, gravedad, fuerza de contacto ni dinámica.
- La pinza simulada no verifica contacto o fuerza real.
- La escena física real no se configura automáticamente desde este paquete.
- El EMG no es un mecanismo de parada; solo genera solicitudes de ejecución.
- La desactivación o la pérdida de EMG no cancela una secuencia en curso.
- No habilites `enabled` ni los permisos EMG de hardware real hasta que el
  responsable del puesto haya aprobado toda la configuración.

## Licencia

Este paquete declara licencia **Apache-2.0** en `package.xml`.
