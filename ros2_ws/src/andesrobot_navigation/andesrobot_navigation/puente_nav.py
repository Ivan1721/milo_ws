"""Puente de la acción de navegación: /nav/navigate_to_pose  ->  /navigate_to_pose.

En palabras simples: el orquestador de HRI le pide a Milo que vaya a un lugar llamando a la acción
"/nav/navigate_to_pose" (el nombre de la ficha de la líder, con el prefijo /nav/ del equipo). Pero
Nav2, tal como lo lanza el equipo de navegación (milo_mapeo), la ofrece con su nombre de fábrica,
"/navigate_to_pose". Son la MISMA acción (nav2_msgs/action/NavigateToPose) con dos nombres, así que
el orquestador pregunta y nadie contesta ("Navegacion no responde").

Este nodo es un intérprete entre los dos nombres: recibe la meta por un nombre, se la pasa a Nav2
por el otro, y devuelve el avance (feedback), el resultado y la cancelación. No calcula nada ni
cambia la meta. Sirve mientras los dos equipos no acuerden un solo nombre; cuando lo hagan, se
quita y listo (./robot.sh todo navegar lo lanza solo).

Parámetros: entrada (/nav/navigate_to_pose), salida (/navigate_to_pose),
            espera_servidor [s] que espera a Nav2 antes de rechazar la meta (5.0)

Uso: ros2 run andesrobot_navigation puente_nav
"""
import time

import rclpy
from action_msgs.msg import GoalStatus
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient, ActionServer, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node


class PuenteNav(Node):

    def __init__(self):
        super().__init__('puente_nav')
        entrada = self.declare_parameter('entrada', '/nav/navigate_to_pose').value
        salida = self.declare_parameter('salida', '/navigate_to_pose').value
        self.espera = float(self.declare_parameter('espera_servidor', 5.0).value)
        # Reentrante: mientras una meta está en curso (execute), tienen que poder entrar el
        # feedback de Nav2 y un pedido de cancelar.
        grupo = ReentrantCallbackGroup()
        self.nav2 = ActionClient(self, NavigateToPose, salida, callback_group=grupo)
        ActionServer(self, NavigateToPose, entrada, self.ejecutar, callback_group=grupo,
                     cancel_callback=lambda _: CancelResponse.ACCEPT)
        self.get_logger().info(f'Puente de navegación: {entrada} -> {salida}')

    def ejecutar(self, meta):
        """Una meta que llegó por `entrada`: pasarla a Nav2 y esperar su resultado."""
        p = meta.request.pose.pose.position
        marco = meta.request.pose.header.frame_id
        self.get_logger().info(f'Meta x={p.x:.2f} y={p.y:.2f} ({marco})')
        if not self.nav2.wait_for_server(timeout_sec=self.espera):
            self.get_logger().error('Nav2 no contesta: ¿está corriendo la navegación?')
            meta.abort()
            return NavigateToPose.Result()
        envio = self.nav2.send_goal_async(
            meta.request, feedback_callback=lambda f: meta.publish_feedback(f.feedback))
        while not envio.done():
            time.sleep(0.02)
        mano = envio.result()
        if not mano.accepted:
            self.get_logger().error('Nav2 rechazó la meta')
            meta.abort()
            return NavigateToPose.Result()
        final = mano.get_result_async()
        cancelada = False
        while not final.done():
            if meta.is_cancel_requested and not cancelada:
                self.get_logger().info('Cancelación pedida: se la paso a Nav2')
                mano.cancel_goal_async()
                cancelada = True
            time.sleep(0.05)
        estado = final.result().status
        if estado == GoalStatus.STATUS_SUCCEEDED:
            meta.succeed()
            self.get_logger().info('Llegó')
        elif estado == GoalStatus.STATUS_CANCELED and meta.is_cancel_requested:
            meta.canceled()
            self.get_logger().info('Cancelada')
        else:
            meta.abort()
            self.get_logger().warning(f'Nav2 no llegó (estado {estado})')
        return final.result().result


def main():
    rclpy.init()
    nodo = PuenteNav()
    ejecutor = MultiThreadedExecutor()
    ejecutor.add_node(nodo)
    try:
        ejecutor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
