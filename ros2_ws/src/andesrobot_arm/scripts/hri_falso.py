#!/usr/bin/env python3
"""Hace de la voz y el entendimiento de HRI para probar el orquestador SIN micrófono ni modelos.

En palabras simples: el orquestador de HRI (su `task_orchestrator_node`) habla, escucha y le pide a
dos modelos (un LLM y un BERT) que entiendan lo que dijo el invitado. Para probar que los GRUPOS se
entienden entre sí no hace falta nada de eso: este nodo contesta al instante lo que contestarían
esos cuatro nodos de HRI, con respuestas fijas. Lo usa `scripts/prueba_orquestador.sh`.

Qué contesta (los nombres salen de `hri_orchestrator/conectores.py`, clase Hri):
  /hri/say (String)            -> /hri/hablando True y, medio segundo después, False ("ya hablé")
  /hri/escuchar (String)       -> /hri/speech_text: una frase fija según el modo (libre u orden)
  /hri/llm/entrada (String)    -> /hri/llm/salida: JSON {"nombre", "bebida", "entendido"}
  /hri/bert/entrada (String)   -> /hri/bert/salida: JSON {"objeto", "lugar", "entendido"}

Parámetro: objeto ("red bull"): lo que "pide" el invitado; el orquestador lo traduce a la clase
(nombres.yaml de HRI: "red bull" -> redbull_can) y esa clase es la que le llega al brazo.
"""
import json
import threading

import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, String


class HriFalso(Node):

    def __init__(self):
        super().__init__('hri_falso')
        self.objeto = self.declare_parameter('objeto', 'red bull').value
        self.hablando = self.create_publisher(Bool, '/hri/hablando', 10)
        self.texto = self.create_publisher(String, '/hri/speech_text', 10)
        self.llm = self.create_publisher(String, '/hri/llm/salida', 10)
        self.bert = self.create_publisher(String, '/hri/bert/salida', 10)
        self.create_subscription(String, '/hri/say', self.decir, 10)
        self.create_subscription(String, '/hri/escuchar', self.escuchar, 10)
        self.create_subscription(String, '/hri/llm/entrada', self.entender_invitado, 10)
        self.create_subscription(String, '/hri/bert/entrada', self.entender_orden, 10)
        self.get_logger().info(f'hri_falso listo (el invitado pide: {self.objeto})')

    def luego(self, segundos, funcion):
        """Contestar un rato después: el orquestador primero limpia y recién ahí espera."""
        threading.Timer(segundos, funcion).start()

    def decir(self, msg):
        self.luego(0.2, lambda: self.hablando.publish(Bool(data=True)))
        self.luego(0.7, lambda: self.hablando.publish(Bool(data=False)))

    def escuchar(self, msg):
        frase = (f'bring me the {self.objeto}' if msg.data == 'orden'
                 else 'my name is Ana and I like water')
        self.luego(0.3, lambda: self.texto.publish(String(data=frase)))

    def entender_invitado(self, msg):
        r = {'nombre': 'Ana', 'bebida': 'water', 'entendido': True}
        self.luego(0.3, lambda: self.llm.publish(String(data=json.dumps(r))))

    def entender_orden(self, msg):
        r = {'objeto': self.objeto, 'lugar': None, 'entendido': True}
        self.luego(0.3, lambda: self.bert.publish(String(data=json.dumps(r))))


def main():
    rclpy.init()
    nodo = HriFalso()
    try:
        rclpy.spin(nodo)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
