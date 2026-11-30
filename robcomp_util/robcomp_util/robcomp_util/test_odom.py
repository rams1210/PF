# Para que serve: executar um nó que mostra os dados recebidos pelo mixin Odom.
# Exercício relacionado: Capítulo 3, Atividade 3 — Entendendo a Odometria, seção Testando.
# Referência: https://insper.github.io/robotica-computacional/modulos/03-laser-e-robo/atividades/3-odometria/

"""Teste manual da odometria: ros2 run robcomp_util test_odom."""

from rclpy.node import Node

from robcomp_util.execucao import executar
from robcomp_util.odom import Odom


class TestOdomNode(Node, Odom):
    """Node fornece recursos ROS; Odom acrescenta a assinatura e a posição."""

    def __init__(self):
        """Inicializa o nó, o mixin e um timer de quatro chamadas por segundo."""
        # [CORRIGIDO] Node é inicializado uma vez; Odom não inicializa outro nó.
        Node.__init__(self, 'test_odom_node')
        Odom.__init__(self)
        self.timer = self.create_timer(0.25, self.control)  # 1 / 0,25 = 4 Hz.

    def control(self):
        """Mostra a pose se for recente; sem mensagem válida, informa a espera."""
        # [CORRIGIDO] Nunca formata None nem trata posição antiga como atual.
        if not self.odom_recente(limite=1.0):
            detalhe = self.erro_odom or 'aguardando /odom ou leitura antiga'
            self.get_logger().info(f'Odometria indisponível: {detalhe}.')
            return
        self.get_logger().info(
            f'x={self.x:.3f} m | y={self.y:.3f} m | yaw={self.yaw:.3f} rad'
        )


def main(args=None):
    """Recebe argumentos ROS opcionais e executa o nó com limpeza ao encerrar."""
    # [CORRIGIDO] O executor comum trata Ctrl+C, destruição dos nós e shutdown.
    executar(TestOdomNode, args=args)


if __name__ == '__main__':
    main()
