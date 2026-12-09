# Guía: conectar EMG por Ethernet con la simulación FR3

Esta guía explica cómo enviar estados EMG desde un ordenador con MATLAB al
ordenador que ejecuta la simulación ROS 2. El flujo previsto es:

```text
Noraxon MR3
    │ HTTP sobre Ethernet
    ▼
PC de adquisición (MATLAB)
    │ ROS 2 / DDS sobre la red entre ordenadores
    ▼
PC de simulación (ROS 2)
    ├── Puerta EMG
    └── MoveIt con hardware falso
```

El PC con MATLAB lee las muestras del MR3 por HTTP, las clasifica y publica
mensajes ROS 2. No se envían muestras EMG crudas: se publican un estado entero y,
cuando se detecta una cocontracción sostenida, una orden `INICIAR_CICLO`.

> **Solo simulación.** Las instrucciones de esta guía son para el lanzamiento
> `simulation.launch.py`, que utiliza hardware falso. No uses los permisos de
> prueba indicados aquí para conectar o habilitar un FR3 real. La puerta EMG no
> detiene un ciclo que ya haya comenzado.

## 1. Requisitos

- Dos ordenadores conectados a una red que permita comunicación IP entre ellos:
  - **PC de adquisición:** recibe EMG del Noraxon MR3 y ejecuta MATLAB con ROS
    Toolbox y soporte ROS 2.
  - **PC de simulación:** tiene ROS 2, el workspace MyoFranka compilado y
    ejecuta la simulación.
- MATLAB puede acceder al endpoint HTTP del MR3. En
  [MyoFranka_1_Estados.m](../MyoFranka_calibracion_y_cocontraccion/MyoFranka_1_Estados.m)
  los valores actuales son `192.168.1.127:9220`; confirma con la configuración
  autorizada del puesto que esa IP, puerto, modo de señal, frecuencia y canales
  corresponden al equipo.
- Ambos ordenadores usan un `ROS_DOMAIN_ID` igual y una configuración ROS 2/DDS
  compatible. Se recomienda el mismo `RMW_IMPLEMENTATION` en ambos equipos.
- La red permite el descubrimiento DDS entre ordenadores. Algunas redes
  corporativas, VLAN, puntos de acceso Wi-Fi o firewalls bloquean multicast o
  el tráfico DDS. Consulta al administrador de red para habilitar lo necesario;
  no desactives el firewall globalmente ni cambies IPs, máscaras o rutas sin
  autorización.

Si el PC de adquisición tiene un único puerto Ethernet conectado directamente
al MR3, ese enlace puede no proporcionar también conectividad al PC de
simulación. Usa una segunda interfaz o una topología de red aprobada que permita
alcanzar ambos equipos. No conectes redes distintas entre sí improvisando
puentes o rutas.

## 2. Comprobar la red

Obtén las direcciones IP asignadas a los dos ordenadores y verifica desde cada
uno la conectividad IP al otro:

```bash
ping -c 4 IP_DEL_OTRO_PC
```

Sustituye `IP_DEL_OTRO_PC` por la dirección confirmada. Que `ping` responda
comprueba conectividad IP básica, pero no garantiza por sí solo que DDS pueda
descubrir nodos.

En el PC de adquisición, comprueba además que MATLAB puede acceder al MR3 y que
Noraxon tiene activados los servicios de streaming y medida que requiere el
programa. La lectura HTTP del MR3 es independiente de la comunicación ROS 2
entre ordenadores.

## 3. Elegir el dominio ROS 2

Elige un dominio libre en el laboratorio. El ejemplo de esta guía usa `42`;
cámbialo si ese dominio ya está en uso. Debe ser el mismo en el PC de
adquisición y en el PC de simulación.

En todas las terminales ROS 2 del PC de simulación:

```bash
export ROS_DOMAIN_ID=42
source /opt/ros/jazzy/setup.bash
cd ~/UA/MyoFranka
source install/setup.bash
```

Adapta la distribución y las rutas a la instalación real. El workspace descrito
está preparado para Jazzy; no mezcles distribuciones ROS 2 en una misma
terminal.

## 4. Probar primero la comunicación ROS 2 sin accionar la simulación

Esta comprobación usa topics de prueba, que la puerta EMG no consume.

En el PC de simulación, abre una terminal y ejecuta:

```bash
export ROS_DOMAIN_ID=42
source /opt/ros/jazzy/setup.bash
cd ~/UA/MyoFranka
source install/setup.bash
ros2 topic echo /emg/state_test
```

En el PC de adquisición, inicia MATLAB y, antes de crear cualquier nodo ROS 2,
configura el mismo dominio:

```matlab
setenv('ROS_DOMAIN_ID','42');
```

Ejecuta `MyoFranka_2_Prueba_ROS.m` para publicar estados de prueba, o deja
`soloPruebas = true` en `MyoFranka_3_Completo.m`. En la ventana de prueba,
cambia entre reposo, bíceps, tríceps y ambos. El terminal del PC de simulación
debe mostrar valores en `/emg/state_test`.

Esta prueba verifica descubrimiento y transporte de topics ROS 2 sin conectar
la salida a la puerta de ciclo. Si no llegan mensajes, revisa el dominio,
conectividad entre PCs, configuración RMW/DDS y reglas de red antes de
continuar.

## 5. Iniciar la simulación

En el PC de simulación, ejecuta en una terminal:

```bash
export ROS_DOMAIN_ID=42
source /opt/ros/jazzy/setup.bash
cd ~/UA/MyoFranka
source install/setup.bash
ros2 launch fr3_pick_and_place simulation.launch.py \
  use_rviz:=false run_sequence:=true
```

`run_sequence:=true` habilita el servicio para solicitar ciclos de la
simulación. Mantén esta terminal abierta. La simulación es cinemática con
hardware falso; no inicia Gazebo ni controla motores físicos.

## 6. Iniciar la puerta EMG en el PC de simulación

`simulation.launch.py` no inicia automáticamente el nodo de puerta EMG. Abre
otra terminal en el PC de simulación, carga el mismo dominio y workspace e
inicia la puerta con los permisos requeridos **solo para la simulación**:

```bash
export ROS_DOMAIN_ID=42
source /opt/ros/jazzy/setup.bash
cd ~/UA/MyoFranka
source install/setup.bash
ros2 run fr3_pick_and_place myofranka_receptor_fr3.py --ros-args \
  -p permitir_movimiento:=true \
  -p mapa_verificado:=true \
  -p habilitar_pinza:=true
```

Estos parámetros no son una recomendación para un robot real. No ejecutes
`myofranka_control.launch.py` para esta prueba: ese lanzamiento inicia la pila
para hardware real.

## 7. Cambiar MATLAB a los topics de simulación

Una vez que los topics `_test` hayan llegado correctamente y la simulación y la
puerta estén iniciadas:

1. En `MyoFranka_3_Completo.m`, cambia `soloPruebas = true` a
   `soloPruebas = false`. El modo de prueba publica en
   `/emg/state_test` y `/myofranka_test/orden`; la puerta de simulación escucha
   `/emg/state` y `/myofranka/orden`.
2. En MATLAB, fija `ROS_DOMAIN_ID` al mismo valor (`42` en este ejemplo)
   **antes** de crear el nodo con `ros2node`.
3. Comprueba en `MyoFranka_1_Estados.m` que la dirección HTTP del MR3, puerto,
   canales, frecuencia, modo RAW/ENV y archivo de calibración coinciden con la
   configuración de adquisición.
4. Ejecuta `MyoFranka_3_Completo.m`.

Para observar los datos desde una terminal adicional del PC de simulación:

```bash
export ROS_DOMAIN_ID=42
source /opt/ros/jazzy/setup.bash
cd ~/UA/MyoFranka
source install/setup.bash
ros2 topic echo /emg/state
```

El estado `0` representa reposo, `1` bíceps, `2` tríceps, `3` cocontracción y
`-1` fallo o señal inválida. El estado debe llegar de forma continua: la puerta
considera caducada la EMG si no recibe un estado válido durante `0.75 s`.

## 8. Armar y solicitar un ciclo simulado

Antes de armar, confirma que:

- `/emg/state` publica valores válidos y la persona está en reposo (`0`).
- El topic `/myofranka/estado_control` informa que la puerta está activa.
- `simulation.launch.py` se inició con `run_sequence:=true`.

Observa el estado de la puerta, por ejemplo, desde el PC de simulación:

```bash
export ROS_DOMAIN_ID=42
source /opt/ros/jazzy/setup.bash
cd ~/UA/MyoFranka
source install/setup.bash
ros2 topic echo /myofranka/estado_control
```

Cuando la EMG lleve al menos `0.35 s` estable en reposo, arma la puerta desde
otra terminal del PC de simulación:

```bash
export ROS_DOMAIN_ID=42
source /opt/ros/jazzy/setup.bash
cd ~/UA/MyoFranka
source install/setup.bash
ros2 service call /myofranka/armar std_srvs/srv/Trigger "{}"
```

Una respuesta `success: true` confirma que se armó para **un solo ciclo**. Una
cocontracción sostenida aproximadamente `0.40 s` genera `INICIAR_CICLO`. Al
finalizar, la puerta queda desarmada; hay que volver a armarla para otro ciclo.
La pérdida de EMG bloquea nuevas órdenes, pero no interrumpe una secuencia ya
iniciada.

## 9. Diagnóstico

| Síntoma | Qué comprobar |
|---|---|
| MATLAB no recibe muestras del MR3 | IP y puerto del MR3, streaming HTTP, medida activa, canales y configuración RAW/ENV; esto no depende de ROS 2. |
| No aparecen mensajes de `/emg/state_test` en simulación | Mismo `ROS_DOMAIN_ID`, conectividad IP, soporte ROS 2 de MATLAB, configuración RMW/DDS y tráfico multicast/firewall. |
| Aparece `/emg/state_test`, pero no `/emg/state` | Cambia `soloPruebas` a `false` en `MyoFranka_3_Completo.m` cuando estés listo para enlazar la señal con la puerta. |
| No aparece `/myofranka/estado_control` | Comprueba que ejecutaste el comando de `ros2 run ... myofranka_receptor_fr3.py` y que cargaste el workspace correcto. |
| El armado falla por EMG | Comprueba señal válida reciente, reposo estable y que la puerta se inició con los tres parámetros requeridos para la simulación. |
| La orden se rechaza o no comienza un ciclo | Revisa la salida de la puerta y la terminal de `simulation.launch.py`; confirma que se usó `run_sequence:=true` y que el servicio de ciclo está disponible. |

Para volver a un modo sin órdenes de ciclo, detén MATLAB y la puerta con
`Ctrl+C`. Detén la simulación cuando no la necesites.
