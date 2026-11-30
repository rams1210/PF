# Para que serve: gerenciar GoTo para um único destino Point(0, 1.2, 0).
# Exercício relacionado: Não encontrado no site; cliente de GoTo (Cap. 8, atividade 1).
"""O nome histórico Quadrado foi preservado, mas o código NÃO desenha um quadrado.

O exemplo contém apenas um destino no referencial odom. Quatro lados/destinos
exigiriam uma sequência adicional, que não foi inventada nesta revisão.
"""

import rclpy
from geometry_msgs.msg import Point, Twist
from rclpy.node import Node

from robcomp_util.execucao import executar
from robcomp_util.goto import GoTo


class Quadrado(Node):
    """Cliente de uma tarefa GoTo; nome original mantido por compatibilidade."""

    def __init__(self):
        """Cria o nó auxiliar e uma flag explícita de início da ação."""
        super().__init__('quadrado_node')
        self.goto_node = GoTo()
        self.acao_iniciada = False
        self.robot_state = 'client_goto'
        self.state_machine = {'client_goto': self.goto, 'done': self.done}
        self.estados_clientes = ['client_goto']
        self.twist = Twist()
        self.cmd_vel_pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.timer = self.create_timer(0.1, self.control)

    def processa_acao(self):
        """Processa até dez callbacks prontos do filho, sem espera bloqueante."""
        for _ in range(10):
            rclpy.spin_once(self.goto_node, timeout_sec=0.0)

    def goto(self):
        """Inicia GoTo uma vez e espera o estado done, sem reiniciar após terminar."""
        # [CORRIGIDO] timer=None também ocorre após o fim; não serve como flag de início.
        if not self.acao_iniciada:
            self.processa_acao()
            self.goto_node.reset(Point(x=0.0, y=1.2, z=0.0))
            self.acao_iniciada = True
        self.processa_acao()
        if self.goto_node.robot_state == 'done':
            self.goto_node.control()  # Estado final seguro: publica zero.
            self.robot_state = 'done'

    def done(self):
        """Mantém o comando do gerenciador zerado quando o filho terminou."""
        self.twist = Twist()

    def control(self):
        """Delega ao filho; só publica pelo pai em estados não clientes."""
        estado_no_inicio = self.robot_state
        self.state_machine[estado_no_inicio]()
        if estado_no_inicio not in self.estados_clientes:
            self.cmd_vel_pub.publish(self.twist)


def main(args=None):
    """Executa até done; o helper também encerra e destrói goto_node."""
    executar(Quadrado, ate_done=True, args=args)


if __name__ == '__main__':
    main()
