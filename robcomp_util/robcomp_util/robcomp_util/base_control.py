# Para que serve: gerenciar um nó de ação local, aguardando seu término.
# Exercício relacionado: Capítulo 3, atividade 2 — Nó cliente da ação.
"""Cliente do modelo Acao; a tarefa de Acao deve ser adaptada ao enunciado."""

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node

# [CORRIGIDO] O pacote instalado é robcomp_util, não RobComp.
from robcomp_util.base_action import Acao
from robcomp_util.execucao import executar


class BaseControlNode(Node):
    """Gerenciador: chama reset uma vez e processa os callbacks do nó auxiliar."""

    def __init__(self):
        """Cria o gerenciador e a ação; só um deles publica em cada etapa."""
        super().__init__('base_control_node')
        self.acao_node = Acao()
        self.acao_iniciada = False  # [CORRIGIDO] done sozinho não distingue início/fim.
        self.robot_state = 'acao'
        self.state_machine = {'acao': self.acao, 'done': self.done}
        self.estados_clientes = ['acao']
        self.twist = Twist()
        self.cmd_vel_pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.timer = self.create_timer(0.1, self.control)

    def processa_acao(self):
        """Processa até dez callbacks prontos, sem esperar mensagens; retorna None."""
        # [CORRIGIDO] Esperar sem timeout dentro do timer bloqueava o gerenciador.
        for _ in range(10):
            rclpy.spin_once(self.acao_node, timeout_sec=0.0)

    def acao(self):
        """Inicia a ação uma vez e avança para done quando o nó filho termina."""
        if not self.acao_iniciada:
            self.processa_acao()
            self.acao_node.reset()
            self.acao_iniciada = True
        self.processa_acao()
        if self.acao_node.robot_state == 'done':
            self.acao_node.control()  # done é idempotente e publica zero.
            self.robot_state = 'done'
            # Não zere a flag aqui: uma chamada extra não deve reiniciar a ação.

    def done(self):
        """Mantém o comando do gerenciador zerado depois do fim da ação."""
        self.twist = Twist()

    def control(self):
        """Despacha o estado; não disputa velocidade com a ação corrente."""
        estado_no_inicio = self.robot_state
        self.state_machine[estado_no_inicio]()
        # [CORRIGIDO] Também evita publicação do pai no ciclo de término do filho.
        if estado_no_inicio not in self.estados_clientes:
            self.cmd_vel_pub.publish(self.twist)


def main(args=None):
    """Executa o gerenciador até done e destrói também acao_node ao encerrar."""
    executar(BaseControlNode, ate_done=True, args=args)


if __name__ == '__main__':
    main()
