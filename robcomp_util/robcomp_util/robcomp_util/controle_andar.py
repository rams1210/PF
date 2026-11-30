# Para que serve: iniciar Andar uma vez e acompanhar sua distância estimada.
# Exercício relacionado: Capítulo 3, atividade 5 — Cliente da ação de andar.
"""A distância exibida é v * dt; não é posição medida pelo tópico /odom."""

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node

from robcomp_util.andar import Andar
from robcomp_util.execucao import executar


class ControleAndar(Node):
    """Gerenciador que delega movimento ao nó andar_node e espera por done."""

    def __init__(self):
        """Cria o filho e a flag de início antes de ativar o timer."""
        super().__init__('controle_andar_node')
        self.andar_node = Andar()
        self.acao_iniciada = False
        self.robot_state = 'andar'
        self.state_machine = {'andar': self.andar, 'done': self.done}
        self.estados_clientes = ['andar']
        self.twist = Twist()
        self.dist = 0.0
        self.cmd_vel_pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.timer = self.create_timer(0.1, self.control)

    def processa_acao(self):
        """Processa até dez callbacks do filho sem bloquear o timer do pai."""
        for _ in range(10):
            rclpy.spin_once(self.andar_node, timeout_sec=0.0)

    def andar(self):
        """Chama reset(1.0) uma única vez e detecta o término por robot_state."""
        # [CORRIGIDO] Uma flag evita confundir o done inicial com término/reinício.
        if not self.acao_iniciada:
            self.processa_acao()
            self.andar_node.reset(distancia=1.0)
            self.acao_iniciada = True
        self.processa_acao()
        # dt é inicializado em Andar; este cálculo é só uma estimativa em malha aberta.
        self.dist = self.andar_node.v * self.andar_node.dt
        self.get_logger().info(f'Distância estimada: {self.dist:.3f} m')
        if self.andar_node.robot_state == 'done':
            self.andar_node.control()  # Reforça zero; não reinicia nem recancela.
            self.robot_state = 'done'

    def done(self):
        """Mantém comando próprio zerado quando a tarefa do filho terminou."""
        self.twist = Twist()

    def control(self):
        """Publica pelo pai apenas em estados que não delegam movimento."""
        estado_no_inicio = self.robot_state
        self.state_machine[estado_no_inicio]()
        if estado_no_inicio not in self.estados_clientes:
            self.cmd_vel_pub.publish(self.twist)


def main(args=None):
    """Executa até done; o helper também cancela e destrói andar_node ao sair."""
    executar(ControleAndar, ate_done=True, args=args)


if __name__ == '__main__':
    main()
