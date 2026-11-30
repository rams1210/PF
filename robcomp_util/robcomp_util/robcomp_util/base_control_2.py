# [ADICIONADO] Nome com underscore para permitir import Python convencional.
# Para que serve: modelo de controle em um único nó, sem ação auxiliar.
# Exercício relacionado: Capítulo 3, atividade 2 — Estrutura básica de um nó.
"""Variante distinta de base_control.py: aqui os estados pertencem ao próprio nó.

O arquivo original tinha hífen no nome; não o importe por sintaxe de módulo com ponto.
Para reaproveitá-lo em um pacote, copie o modelo para um nome válido e adapte-o.
"""

from geometry_msgs.msg import Twist
from rclpy.node import Node

from robcomp_util.execucao import executar


class BaseControlNode(Node):
    """Controlador de nó único que, sem adaptação, só publica parada."""

    def __init__(self):
        """Inicializa estados e publisher antes de criar o timer de 0,25 s."""
        super().__init__('base_control_node')
        self.robot_state = 'stop'
        self.state_machine = {'stop': self.stop}
        self.twist = Twist()
        self.cmd_vel_pub = self.create_publisher(Twist, 'cmd_vel', 10)
        # [CORRIGIDO] O timer fica por último; os atributos já existem ao disparar.
        self.timer = self.create_timer(0.25, self.control)

    def stop(self):
        """Estado permanente de parada; retorna None e não inicia outro nó."""
        self.twist = Twist()

    def control(self):
        """Zera, executa o estado atual e publica o comando de um único nó."""
        self.twist = Twist()
        self.state_machine[self.robot_state]()
        self.cmd_vel_pub.publish(self.twist)


def main(args=None):
    """Mantém o controlador ativo até interrupção, com limpeza pelo helper."""
    executar(BaseControlNode, args=args)


if __name__ == '__main__':
    main()
