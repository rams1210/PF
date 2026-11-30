# Para que serve: modelo de tarefa local iniciada por reset() e finalizada em done.
# Exercício relacionado: Capítulo 3, atividade 2 — Estrutura básica de um nó de ação.
"""Ação local didática: não é um ActionServer do protocolo ROS 2.

O objetivo físico deve ser definido pelo enunciado. Este modelo, sem adaptação,
apenas publica zero e termina: não inventa um movimento para preencher o exemplo.
"""

from geometry_msgs.msg import Twist
from rclpy.node import Node

from robcomp_util.execucao import executar


class Acao(Node):
    """Estrutura reset -> acao -> stop -> done, sem requisito de movimento."""

    def __init__(self, node='acao_node'):
        """Cria o nó com nome configurável e publisher de velocidade."""
        super().__init__(node)
        self.timer = None
        self.twist = Twist()
        self.robot_state = 'done'  # A instância só começa depois de reset().
        self.state_machine = {
            'acao': self.acao,
            'stop': self.stop,
            'done': self.done,  # [CORRIGIDO] done não volta a cancelar o timer.
        }
        self.cmd_vel_pub = self.create_publisher(Twist, 'cmd_vel', 10)

    def reset(self):
        """Inicia a tarefa, zera comandos e cria o timer se necessário; retorna None."""
        self.twist = Twist()
        self.robot_state = 'acao'
        if self.timer is None:
            self.timer = self.create_timer(0.25, self.control)

    def acao(self):
        """Placeholder sem movimento: substitua pelo passo exigido pela questão.

        Defina aqui o critério de término e os comandos da tarefa real. O modelo
        sem adaptação termina em dois ciclos, sempre com velocidade zero.
        """
        # [CORRIGIDO] O pass original deixava a tarefa rodar para sempre.
        self.twist = Twist()
        self.robot_state = 'stop'

    def stop(self):
        """Interrompe o timer uma vez e sinaliza o fim; pode ser chamada novamente."""
        self.twist = Twist()
        timer = self.timer
        self.timer = None
        if timer is not None:  # [CORRIGIDO] Evita None.cancel() no término repetido.
            timer.cancel()
            self.destroy_timer(timer)  # Um próximo reset criará outro timer.
        self.robot_state = 'done'

    def done(self):
        """Estado final idempotente: zera o comando, sem reiniciar nem cancelar."""
        self.twist = Twist()

    def control(self):
        """Executa um estado e publica; único publisher durante a tarefa normal."""
        self.twist = Twist()  # Não herda uma velocidade do ciclo anterior.
        self.state_machine[self.robot_state]()
        self.cmd_vel_pub.publish(self.twist)


def main(args=None):
    """Executa apenas o placeholder; o helper também cuida da saída por sinais."""
    executar(Acao, iniciar=lambda no: no.reset(), ate_done=True, args=args)


if __name__ == '__main__':
    main()
