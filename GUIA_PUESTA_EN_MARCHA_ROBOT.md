# Guía de puesta en marcha en un FR3 real

Esta guía sirve para copiar el paquete desde un USB al ordenador del puesto y
comprobar la conexión con el FR3. **No considera que la secuencia pick-and-place
esté validada para mover el robot.** Las poses articulares y los parámetros de
agarre actuales son provisionales y deben verificarse en el puesto por personal
autorizado.

El ordenador del puesto usa ROS 2 Humble. Este workspace se compiló y se probó
parcialmente con Jazzy, no con Humble. Que Humble y los paquetes básicos estén
instalados no demuestra que las versiones de Franka, MoveIt y este código sean
compatibles entre sí. Por eso, el primer objetivo en el puesto es compilar y
verificar interfaces **sin lanzar todavía el control del robot**. Si la compilación
o la comprobación de versiones falla, detente y no intentes adaptar dependencias
en el ordenador del robot durante la sesión.

## Antes de conectar

Lleva:

- El USB con la carpeta `fr3_pick_and_place/`.
- El USB con la carpeta `MyoFranka_calibracion_y_cocontraccion/` y
  `calibracion_MyoFranka.mat`.
- La dirección IP del robot y los datos de red aprobados para el puesto.
- Autorización y ayuda de la persona responsable del robot.
- La geometría y masa del objeto, y la ubicación prevista de recogida y depósito.

Confirma con la persona responsable que el robot es un FR3, que FCI está habilitada
en Franka Desk, que el robot está en el estado operativo esperado y que conoces la
ubicación y el procedimiento del paro de emergencia. Retira personas y objetos de
la zona de trabajo. No cambies la configuración de red ni intentes habilitar el
robot sin autorización.

## 1. Copiar el paquete desde el USB

Conecta el USB y, en el ordenador del puesto, abre una terminal. Comprueba qué
distribución de ROS 2 usa ese ordenador y cuál es su workspace:

```bash
echo "$ROS_DISTRO"
pwd
ls
```

Usa la distribución y el workspace que ya estén configurados en el puesto. **No
mezcles distribuciones de ROS 2** ni reemplaces archivos de configuración locales.
Si el workspace es, por ejemplo, `~/ros2_ws`, copia la carpeta completa
`fr3_pick_and_place` del USB a `~/ros2_ws/src/` usando el explorador de archivos.
Al final debe existir:

```text
~/ros2_ws/src/fr3_pick_and_place/package.xml
```

Si ya existe una carpeta con ese nombre, no la sobrescribas: consulta a la persona
responsable del puesto antes de combinar cambios.

Guarda también `MyoFranka_calibracion_y_cocontraccion/` en una ruta conocida fuera
del workspace, por ejemplo `~/MyoFranka_calibracion_y_cocontraccion/`. Mantén
`calibracion_MyoFranka.mat` en la misma carpeta que los archivos MATLAB.

## 2. Compilar

Abre una terminal nueva. Ajusta las rutas siguientes si el puesto usa otras:

```bash
source /opt/ros/humble/setup.bash
cd ~/ros2_ws
colcon build --packages-up-to fr3_pick_and_place --symlink-install
source install/setup.bash
```

Antes de compilar, comprueba que `echo "$ROS_DISTRO"` devuelve `humble` y que
existe `/opt/ros/humble/setup.bash`. No cambies la distribución para intentar
evitar errores. Si la compilación falla, guarda la salida completa y detente; pide
al responsable del sistema que confirme las versiones compatibles de Franka,
MoveIt y ROS 2 Humble. No instales ni actualices paquetes al azar en el ordenador
del robot.

Confirma que ROS encuentra el paquete:

```bash
ros2 pkg prefix fr3_pick_and_place
ros2 pkg prefix franka_fr3_moveit_config
```

Los dos comandos deben devolver una ruta. Si alguno falla, no continúes con el
lanzamiento de hardware.

## 3. Revisar la configuración antes de conectar

El archivo de secuencia está en:

```text
~/ros2_ws/src/fr3_pick_and_place/config/pick_and_place.yaml
```

Comprueba que:

- `enabled` sigue siendo `false`.
- Los siete valores de cada waypoint están en el orden de `joint_names` y en
  radianes.
- `home` es una postura aprobada para este robot y este puesto. No des por hecho
  que la postura de ejemplo es segura.
- La pinza instalada coincide con la que espera la configuración.
- El ancho, fuerza y velocidad de la pinza son adecuados y están aprobados para el
  objeto real. Los valores actuales son provisionales.

No habilites todavía la secuencia. Al habilitarla, el programa empieza
inmediatamente intentando ir a `home`; no ofrece un modo de previsualización o
confirmación interactiva.

## 4. Comprobar la red del robot

Obtén la IP del robot de la documentación del puesto o de su responsable. No uses
una IP de ejemplo como si fuera la real. En una terminal:

```bash
ping -c 4 IP_REAL_DEL_ROBOT
```

Sustituye `IP_REAL_DEL_ROBOT` por la dirección, por ejemplo `192.168.0.10`, solo si
esa es la dirección confirmada para el puesto. Si no responde, detente: verifica
cable, interfaz y configuración de red con el responsable. No cambies IPs,
máscaras o rutas por ensayo y error.

## 5. Iniciar la pila integrada en modo desarmado

El lanzamiento integrado inicia MoveIt, el servidor que espera solicitudes de ciclo
y el receptor EMG. Con los valores por defecto, el ciclo y el armado están
deshabilitados. No ejecutes también otro lanzamiento de `franka_bringup` o MoveIt.

```bash
source /opt/ros/humble/setup.bash
cd ~/ros2_ws
source install/setup.bash
ros2 launch fr3_pick_and_place myofranka_control.launch.py \
  robot_ip:=IP_REAL_DEL_ROBOT
```

Sustituye la IP. Ejecuta este paso **solo después de que el responsable del puesto
confirme que los paquetes y su lanzamiento son compatibles con Humble**, y que la
compilación anterior terminó correctamente. Deja esta terminal abierta y observa
los mensajes. Si aparece un error de FCI, conexión, hardware, controlador o pinza,
detente y consulta al responsable del puesto.

Este lanzamiento incluye el control del brazo y de la pinza. **No ejecutes al
mismo tiempo** `franka_bringup franka.launch.py` ni otro `moveit.launch.py`: eso
iniciaría interfaces/controladores duplicados. Tampoco uses
`simulation.launch.py` para controlar el robot real; ese lanzamiento usa hardware
falso y una escena virtual de MoveIt.

## 6. Verificar el estado sin ordenar movimiento

En una segunda terminal, carga el mismo entorno:

```bash
source /opt/ros/humble/setup.bash
cd ~/ros2_ws
source install/setup.bash
```

Comprueba que llega el estado articular:

```bash
ros2 topic echo /joint_states --once
```

Comprueba los controladores y acciones disponibles:

```bash
ros2 control list_controllers
ros2 action list
```

Antes de continuar, el responsable debe confirmar que los controladores relevantes
están `active`, que las articulaciones cambian de acuerdo con el estado real y que
las acciones de la pinza corresponden al equipo instalado. En una configuración
habitual de este paquete se esperan nombres como
`/fr3_arm_controller/follow_joint_trajectory`, `/franka_gripper/move` y
`/franka_gripper/grasp`; los nombres pueden variar con el namespace o la versión.
No envíes metas de prueba al robot durante esta comprobación.

Si RViz muestra un estado distinto del robot, articulaciones ausentes, errores de
TF o un modelo que no coincide, detente. No uses el botón de ejecución de RViz.

## 7. Validar el plan y el puesto antes de habilitar ciclos

Antes de autorizar movimiento, una persona competente debe:

1. Confirmar físicamente el estado actual y una ruta de parada segura.
2. Verificar que la postura `home` y cada waypoint corresponden a este robot y no
   llevan articulaciones fuera de límites.
3. Revisar el espacio de trabajo, mesa, objeto, herramientas, cables y cualquier
   obstáculo.
4. Añadir y verificar en la escena de colisión de MoveIt la mesa, el objeto y los
   obstáculos relevantes.
5. Validar la pinza real, el objeto, el ancho de agarre, la fuerza y la orientación.
6. Planificar primero sin ejecutar. Revisar la trayectoria completa y cada
   segmento con el operador responsable.

El paquete no configura automáticamente la escena física del puesto ni garantiza
que el agarre sea correcto. Los objetos definidos en `simulation.yaml` sirven para
la escena virtual de MoveIt, no para configurar la escena real. MoveIt planifica cada segmento por
separado; no garantiza una trayectoria cartesiana recta. La cocontracción solo
solicita el ciclo; una vez iniciado, la señal EMG no detiene la secuencia.

## 8. Probar primero la EMG sin movimiento

En MATLAB, cambia el directorio actual a
`~/MyoFranka_calibracion_y_cocontraccion/`. Comprueba con el responsable que la
IP de MR3 en `MyoFranka_1_Estados.m`, los canales 0/1, el
modo RAW/ENV y la frecuencia coinciden con la configuración de adquisición y el
archivo `calibracion_MyoFranka.mat`. Inicia primero con `soloPruebas = true` en
`MyoFranka_3_Completo.m`; esto publica en topics de prueba.

En otra terminal verifica que llegan estados de prueba:

```bash
ros2 topic echo /emg/state_test
```

Comprueba relajación, bíceps, tríceps y cocontracción sin armar el robot. La
cocontracción debe generar `INICIAR_CICLO` una sola vez, después de la duración
configurada, y exigir volver a reposo antes de poder generar otro evento. En este
modo el receptor real no escucha esos topics de prueba.

## 9. Habilitar un ciclo supervisado

**No lo hagas en la primera puesta en marcha ni sin autorización explícita del
responsable del robot.** Antes, confirma que `pick_and_place.yaml` tiene los
waypoints correctos para el puesto, que `home` es seguro, que el objeto y la
pinza están alineados, y que la escena real de colisión ha sido revisada.

Tras esa validación, detén el lanzamiento desarmado con `Ctrl+C` y vuelve a
iniciarlo habilitando cada barrera explícitamente:

```bash
ros2 launch fr3_pick_and_place myofranka_control.launch.py \
  robot_ip:=IP_REAL_DEL_ROBOT \
  cycle_enabled:=true \
  permitir_movimiento:=true \
  mapa_verificado:=true \
  habilitar_pinza:=true
```

Antes de ejecutar el script MATLAB, cambia `soloPruebas = true` a
`soloPruebas = false` en `MyoFranka_3_Completo.m` **solo cuando estés listo para
que una cocontracción pueda iniciar el ciclo**. Comprueba en `/myofranka/estado_control`
que el receptor está activo y en `/emg/state` que hay datos frescos. Con el
operador responsable presente y el área despejada, arma manualmente una sola vez:

```bash
ros2 service call /myofranka/armar std_srvs/srv/Trigger "{}"
```

El servicio solo arma si las tres barreras están habilitadas y la señal está
reciente y en reposo estable. Después, una cocontracción sostenida envía una única
solicitud al ciclo `home → approach_pick → pick → approach_place → place
→ approach_place → home`.
Al terminar, el receptor se desarma: hay que volver a llamar `/myofranka/armar`
antes de otro ciclo. Bíceps y tríceps por separado no ordenan movimientos.

La pérdida de EMG desarma el receptor y bloquea solicitudes nuevas, pero **no
interrumpe el ciclo ya iniciado**. La cancelación ROS no sustituye al paro de
emergencia físico. Mantén despejada la zona, supervisa el robot y sigue el
procedimiento aprobado del laboratorio.

## 10. Cierre

Cuando se hayan terminado las comprobaciones, detén los procesos de ROS con
`Ctrl+C` en sus terminales y espera a que se cierren. Confirma con el responsable
que el robot queda en el estado requerido por el puesto. No desconectes el cable ni
retires el USB durante una operación.

## Diagnóstico básico

- **No encuentra paquetes:** vuelve a cargar `setup.bash` de ROS y
  `~/ros2_ws/install/setup.bash` en esa misma terminal.
- **No puede conectar con el robot:** no continúes; comprueba la IP y la red con
  el responsable.
- **No aparece `/joint_states` o los controladores no están activos:** no lances
  la secuencia.
- **Falla FCI, MoveIt, controlador o pinza:** guarda el mensaje completo y pide
  ayuda al responsable. No pruebes comandos de movimiento para diagnosticarlo.
