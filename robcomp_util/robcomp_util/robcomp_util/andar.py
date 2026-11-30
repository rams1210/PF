# Para que serve: avançar uma distância ESTIMADA por velocidade e tempo.
# Exercício relacionado: Capítulo 3, atividade 5 — Ação de andar.
"""Andar usa malha aberta: distancia = v * dt não é uma medição de odometria.

A distância física depende de atrasos, atrito e escorregamento. Para uma questão
que exige distância medida, a condição de término deve usar o tópico /odom.
"""

import math

from geometry_msgs.msg import Twist
from rclpy.node import Node

from robcomp_util.execucao import executar


class Andar(Node):
    """Ação local com estados andar -> stop -> done e API reset(distancia)."""

    def __init__(self):
        """Inicializa velocidade em m/s, tempo em segundos e distância em metros."""
        super().__init__('andar_node')
        self.timer = None
        self.robot_state = 'done'
        self.state_machine = {
            'andar': self.andar,
            'stop': self.stop,
            'done': self.done,
        }
        self.twist = Twist()
        self.v = 0.3  # m/s; deve ser finita e positiva para avanço.
        self.dt = 0.0  # [CORRIGIDO] Existe antes do primeiro callback do timer.
        self.threshold = 0.0  # Duração-alvo em segundos, apesar do nome original.
        self.distancia_alvo = 0.0
        self.tempo_inicial = None
        self.cmd_vel_pub = self.create_publisher(Twist, 'cmd_vel', 10)

    def reset(self, distancia):
        """Inicia avanço estimado de distancia metros; retorna None.

        Aceita distância finita >= 0 e self.v finita > 0. Valores inválidos
        geram ValueError; não há divisão por zero nem duração negativa.
        """
        distancia = float(distancia)
        velocidade = float(self.v)
        # [CORRIGIDO] Valida antes de calcular tempo = distancia / velocidade.
        if not math.isfinite(distancia) or distancia < 0:
            raise ValueError('distancia deve ser finita e maior ou igual a zero')
        if not math.isfinite(velocidade) or velocidade <= 0:
            raise ValueError('v deve ser finita e maior que zero')
        duracao = distancia / velocidade
        if not math.isfinite(duracao):
            raise ValueError('a duração calculada precisa ser finita')
        self.twist = Twist()
        self.v = velocidade
        self.distancia_alvo = distancia
        self.threshold = duracao
        self.dt = 0.0
        self.tempo_inicial = self.get_clock().now()
        self.robot_state = 'andar' if distancia > 0 else 'stop'
        if self.timer is None:
            self.timer = self.create_timer(0.1, self.control)

    def andar(self):
        """Atualiza dt; avança enquanto dt < duração-alvo, senão zera e para."""
        self.twist = Twist()
        if self.tempo_inicial is None:
            self.robot_state = 'stop'
            return
        self.dt = (self.get_clock().now() - self.tempo_inicial).nanoseconds / 1e9
        if (not math.isfinite(self.dt) or self.dt < 0
                or not math.isfinite(self.v) or self.v <= 0):
            # [CORRIGIDO] Relógio retrocedendo ou velocidade inválida: não avança.
            self.robot_state = 'stop'
            return
        if self.dt >= self.threshold:  # Igualdade também conclui a tarefa.
            self.robot_state = 'stop'
            return
        self.twist.linear.x = self.v

    def stop(self):
        """Finaliza uma vez, descartando o timer; chamadas repetidas são seguras."""
        self.twist = Twist()
        timer = self.timer
        self.timer = None
        if timer is not None:
            timer.cancel()
            self.destroy_timer(timer)
        self.robot_state = 'done'

    def done(self):
        """Mantém velocidade zero, sem reiniciar o avanço."""
        self.twist = Twist()

    def control(self):
        """Executa o estado e publica; somente aqui publica durante a ação normal."""
        self.twist = Twist()
        self.state_machine[self.robot_state]()
        self.cmd_vel_pub.publish(self.twist)


def main(args=None):
    """Demonstra 1 m estimado; o helper trata também a interrupção por Ctrl+C."""
    executar(Andar, iniciar=lambda no: no.reset(1.0), ate_done=True, args=args)


if __name__ == '__main__':
    main()
