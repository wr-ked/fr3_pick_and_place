#!/usr/bin/env python3
"""Gate MyoFranka EMG cycle requests before starting the FR3 sequence."""

import time

import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import Int32, String
from std_srvs.srv import Trigger


class MyoFrankaCycleGate(Node):
    def __init__(self):
        super().__init__('myofranka_cycle_gate')
        self.declare_parameter('permitir_movimiento', False)
        self.declare_parameter('mapa_verificado', False)
        self.declare_parameter('habilitar_pinza', False)
        self.declare_parameter('minimum_rest_seconds', 0.35)
        self.declare_parameter('emg_timeout_seconds', 0.75)

        self._motion_allowed = bool(self.get_parameter('permitir_movimiento').value)
        self._scene_verified = bool(self.get_parameter('mapa_verificado').value)
        self._gripper_allowed = bool(self.get_parameter('habilitar_pinza').value)
        self._minimum_rest = float(self.get_parameter('minimum_rest_seconds').value)
        self._emg_timeout = float(self.get_parameter('emg_timeout_seconds').value)
        if self._minimum_rest <= 0.0 or self._emg_timeout <= 0.0:
            raise ValueError('Rest and EMG timeout parameters must be positive.')

        self._armed = False
        self._busy = False
        self._fault_latched = False
        self._emg_state = -1
        self._last_emg_time = None
        self._rest_started = None
        self._last_start_time = 0.0

        self._status_publisher = self.create_publisher(
            String, '/myofranka/estado_control', 10
        )
        self.create_subscription(Int32, '/emg/state', self._receive_emg, 10)
        self.create_subscription(String, '/myofranka/orden', self._receive_order, 10)
        self.create_service(Trigger, '/myofranka/armar', self._arm)
        self.create_service(Trigger, '/myofranka/desarmar', self._disarm)
        self.create_timer(0.1, self._watch_emg)
        self._cycle_client = self.create_client(
            Trigger, '/pick_and_place/start_cycle'
        )

        if not (
            self._motion_allowed and self._scene_verified and self._gripper_allowed
        ):
            self._report(
                'INICIADO DESARMADO. Para habilitar ciclos se requieren '
                'permitir_movimiento, mapa_verificado y habilitar_pinza.'
            )
        else:
            self._report(
                'INICIADO DESARMADO. Confirma reposo EMG y llama /myofranka/armar.'
            )

    def _report(self, text):
        self.get_logger().info(text)
        message = String()
        message.data = text
        self._status_publisher.publish(message)

    def _receive_emg(self, message):
        now = time.monotonic()
        self._last_emg_time = now
        self._emg_state = int(message.data)
        if self._emg_state == 0:
            if self._rest_started is None:
                self._rest_started = now
        else:
            self._rest_started = None

        if self._emg_state not in (0, 1, 2, 3):
            self._latch_fault('EMG invalida o con fallo')

    def _emg_is_fresh(self):
        return (
            self._last_emg_time is not None
            and time.monotonic() - self._last_emg_time <= self._emg_timeout
            and self._emg_state in (0, 1, 2, 3)
        )

    def _watch_emg(self):
        if (
            (self._armed or self._busy)
            and not self._emg_is_fresh()
        ):
            self._latch_fault('Timeout de EMG; nuevas ordenes bloqueadas')

    def _latch_fault(self, reason):
        if self._fault_latched:
            return
        self._fault_latched = True
        self._armed = False
        self._report('BLOQUEADO: ' + reason)
        if self._busy:
            self.get_logger().error(
                'El ciclo ya iniciado no se interrumpe por perdida de EMG. '
                'Usa el procedimiento de parada de emergencia del puesto.'
            )

    def _arm(self, _request, response):
        now = time.monotonic()
        if not self._motion_allowed:
            response.success = False
            response.message = 'Movimiento deshabilitado: permitir_movimiento=false.'
        elif not self._scene_verified:
            response.success = False
            response.message = 'La escena debe verificarse antes de armar.'
        elif not self._gripper_allowed:
            response.success = False
            response.message = 'La pinza esta deshabilitada.'
        elif self._busy:
            response.success = False
            response.message = 'Hay un ciclo en curso.'
        elif not self._cycle_client.service_is_ready():
            response.success = False
            response.message = 'Servicio /pick_and_place/start_cycle no disponible.'
        elif not self._emg_is_fresh():
            response.success = False
            response.message = 'EMG ausente, caducada o invalida.'
        elif (
            self._emg_state != 0
            or self._rest_started is None
            or now - self._rest_started < self._minimum_rest
        ):
            response.success = False
            response.message = 'Mantén EMG en reposo estable antes de armar.'
        else:
            self._fault_latched = False
            self._armed = True
            response.success = True
            response.message = (
                'ARMADO para un ciclo. La cocontraccion inicia la secuencia.'
            )
            self._report(response.message)
        return response

    def _disarm(self, _request, response):
        self._armed = False
        response.success = True
        response.message = 'Desarmado; no se aceptaran nuevos ciclos.'
        self._report(response.message)
        if self._busy:
            self.get_logger().error(
                'El ciclo en curso continua; usa el procedimiento de parada '
                'de emergencia del puesto si necesitas detener el robot.'
            )
        return response

    def _receive_order(self, message):
        order = message.data.strip().upper()
        if order != 'INICIAR_CICLO':
            if order:
                self._report(
                    'ORDEN RECHAZADA: el control integrado solo acepta INICIAR_CICLO.'
                )
            return

        if not self._armed:
            self._report('CICLO RECHAZADO: el operador no ha armado el sistema.')
            return
        if self._busy:
            self._report('CICLO RECHAZADO: ya hay una secuencia en curso.')
            return
        if not self._emg_is_fresh():
            self._latch_fault('No hay señal EMG reciente al solicitar el ciclo')
            return
        if self._emg_state != 3:
            self._report('CICLO RECHAZADO: la señal EMG no indica cocontraccion.')
            return
        if not self._cycle_client.service_is_ready():
            self._report('CICLO RECHAZADO: servicio de secuencia no disponible.')
            return
        if time.monotonic() - self._last_start_time < 1.0:
            self._report('CICLO RECHAZADO: orden duplicada o demasiado cercana.')
            return

        self._busy = True
        self._armed = False
        self._last_start_time = time.monotonic()
        self._report('CICLO ACEPTADO: enviando solicitud a MoveIt.')
        future = self._cycle_client.call_async(Trigger.Request())
        future.add_done_callback(self._cycle_finished)

    def _cycle_finished(self, future):
        self._busy = False
        try:
            response = future.result()
        except Exception as error:
            self._latch_fault(f'Error en el servicio de ciclo: {error}')
            return

        if response.success:
            self._report(
                'CICLO TERMINADO. Sistema desarmado; rearma manualmente para otro.'
            )
        else:
            self._latch_fault(
                'La secuencia fallo: ' + (response.message or 'sin detalle')
            )


def main(args=None):
    rclpy.init(args=args)
    node = MyoFrankaCycleGate()
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node._armed = False
        if node._busy:
            node.get_logger().error(
                'El receptor se cierra, pero no puede cancelar el ciclo ya iniciado.'
            )
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
