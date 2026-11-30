# Para que serve: receber /publisher e estimar o intervalo publicação–recepção.
# Exercício relacionado: APS 2, Exercício 2 (correspondência confirmada).
# Fonte: https://insper.github.io/robotica-computacional/modulos/02-intro-ros/aps/enunciado/
"""Subscriber da APS 2, com relógio civil compatível com publisher.py.

PubSubAPS.msg não veio no ZIP. Os campos conhecidos são counter e time; consulte
ros2 interface show robcomp_interfaces/msg/PubSubAPS no ambiente instalado.
Para interpretar o intervalo como delay, os dois computadores precisam ter
relógios sincronizados. Float32 não representa horário Unix com precisão para
delay pequeno; imprimir nove casas não cria precisão que a mensagem não possui.
"""

import math
import time

from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from robcomp_interfaces.msg import PubSubAPS

from robcomp_util.execucao import executar


class Subscriber(Node):
    """Nó subscriber_node: guarda a última recepção e a apresenta pelo timer."""

    def __init__(self):
        """Prepara atributos antes das assinaturas, evitando acesso prematuro."""
        super().__init__('subscriber_node')
        self.current_msg = None  # [CORRIGIDO] None é ausência; zero é válido.
        self.current_delay = 0.0
        self.avisou_relogio = False

        tipos = PubSubAPS.get_fields_and_field_types()
        if 'counter' not in tipos or 'time' not in tipos:
            raise RuntimeError(
                'PubSubAPS precisa conter counter e time; confira a .msg instalada.')
        tipo_tempo = tipos['time']
        if tipo_tempo not in ('float', 'double', 'float32', 'float64'):
            raise RuntimeError(
                f'PubSubAPS.time tem tipo incompatível com segundos: {tipo_tempo!r}.')
        if tipo_tempo in ('float', 'float32'):
            self.get_logger().warning(
                'PubSubAPS.time é float32: o intervalo calculado não permite '
                'medir delay pequeno com horário Unix.')

        self.sub = self.create_subscription(
            PubSubAPS, '/publisher', self.odom_callback,
            QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE))
        self.timer = self.create_timer(0.25, self.control)

    def odom_callback(self, msg: PubSubAPS):
        """Recebe PubSubAPS e salva contador e intervalo estimado.

        O nome original odom_callback foi preservado por compatibilidade, embora
        a mensagem não seja Odometry. Parâmetro msg: PubSubAPS recebida.
        Retorno: None; os dados ficam nos atributos usados por control().
        """
        # [CORRIGIDO] Mesma referência Unix do publisher, sem relógio simulado.
        reception_time = time.time_ns() / 1e9
        pub_time = float(msg.time)
        if not math.isfinite(pub_time):
            self.get_logger().warning('Horário não finito recebido; mensagem ignorada.')
            return
        self.current_msg = msg.counter
        self.current_delay = reception_time - pub_time
        if self.current_delay < 0.0 and not self.avisou_relogio:
            # Pode vir de dessincronização ou arredondamento float32.
            self.get_logger().warning(
                'Intervalo negativo: confira sincronização dos relógios e '
                'precisão de time; não interprete como delay físico negativo.')
            self.avisou_relogio = True

    def control(self):
        """Exibe a última recepção; retorna None e não espera mensagens em loop.

        O intervalo foi medido na chegada, não agora: esperar o timer não deve
        aumentar artificialmente o delay. A última mensagem pode aparecer
        em mais de uma chamada se novas mensagens não tiverem chegado.
        """
        if self.current_msg is None:  # [CORRIGIDO] Não descarta counter == 0.
            return
        print(
            f'Olá, estou recebendo a mensagem: {self.current_msg} '
            f'que demorou {self.current_delay:.9f} segundos para ser recebida '
            '(intervalo estimado; depende dos relógios e da precisão da mensagem)')


def main(args=None):
    """Recebe args ROS e delega o ciclo de vida ao executor compartilhado."""
    executar(Subscriber, args=args)


if __name__ == '__main__':
    main()
