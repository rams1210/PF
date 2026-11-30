# Para que serve: orientar e deslocar o robô até um ponto no referencial odom.
# Exercício relacionado: Capítulo 8, atividade 1 — GoTo.
"""Controle proporcional local, sem planejamento de caminho nem desvio de obstáculos.

A API é reset(Point). O alvo deve usar o mesmo referencial de x, y e yaw de /odom.
Uma posição de mapa não pode ser usada diretamente sem transformar coordenadas.
"""

import math
import time

from geometry_msgs.msg import Point, Twist
from rclpy.node import Node

from robcomp_util.execucao import executar
from robcomp_util.odom import Odom


class GoTo(Node, Odom):
    """Ação center -> goto -> stop -> done; aguarda odometria válida e recente."""

    def __init__(self, node='goto_node'):
        """Cria o nó e o mixin Odom, sem esperar dados dentro do construtor."""
        Node.__init__(self, node)
        Odom.__init__(self)
        self.timer = None
        self.robot_state = 'done'
        self.state_machine = {
            'center': self.center,
            'goto': self.goto,
            'stop': self.stop,
            'done': self.done,  # [CORRIGIDO] Estado final não recancela o timer.
        }
        self.threshold_angle = math.radians(1.0)
        self.threshold_distance = 0.1  # m.
        self.kp_ang = 0.5  # Ganho angular; erro em radianos.
        self.kp_lin = 0.5  # Ganho linear; distância em metros.
        self.vel_max = 0.2  # m/s.
        self.min_abs_ang_vel = 0.02  # rad/s extras para vencer zona morta no giro.
        # [CORRIGIDO] Limites didáticos adicionados; calibre conforme a base real.
        self.max_ang_vel = 0.6  # rad/s: saturação angular em center e goto.
        self.threshold_recenter = math.radians(30.0)  # Erro grande: volta a girar parado.
        self.timeout_odom = 1.0  # s desde a última recepção local de odometria.
        self.twist = Twist()
        self.point = None
        self.erro = None
        self.d = None
        self._aviso_odom = False
        self.cmd_vel_pub = self.create_publisher(Twist, 'cmd_vel', 10)

    def reset(self, point):
        """Define alvo Point finito e inicia em center; retorna None.

        Copia o alvo para que alterações externas no Point não mudem a tarefa.
        O timer pode começar sem sensor: control publica zero enquanto espera.
        """
        x, y, z = float(point.x), float(point.y), float(point.z)
        if not all(math.isfinite(valor) for valor in (x, y, z)):
            raise ValueError('as coordenadas do Point precisam ser finitas')
        self.point = Point(x=x, y=y, z=z)
        self.twist = Twist()
        self.erro = None
        self.d = None
        self._aviso_odom = False
        self.robot_state = 'center'
        if self.timer is None:
            self.timer = self.create_timer(0.1, self.control)

    def odometria_disponivel(self):
        """Retorna bool: pose recebida, finita e com idade local de no máximo 1 s."""
        if not self.odom_ready or self.ultima_odom is None:
            return False
        if any(valor is None for valor in (self.x, self.y, self.yaw)):
            return False
        idade = time.monotonic() - self.ultima_odom
        return (0.0 <= idade <= self.timeout_odom
                and all(math.isfinite(valor) for valor in (self.x, self.y, self.yaw)))

    def ajuste_angulo(self, angulo):
        """Recebe radianos e retorna o ângulo equivalente em [-pi, pi]."""
        return math.atan2(math.sin(angulo), math.cos(angulo))

    def get_angular_error(self):
        """Atualiza erro angular (rad) e distância (m); retorna (erro, d) ou None.

        theta = atan2(y_alvo-y, x_alvo-x); erro = wrap(theta-yaw).
        Dentro da tolerância de chegada, a direção deixa de importar: erro=0.
        """
        if self.point is None or not self.odometria_disponivel():
            self.erro = self.d = None
            return None
        dx = self.point.x - self.x
        dy = self.point.y - self.y
        self.d = math.hypot(dx, dy)
        # [CORRIGIDO] Alvo já atingido não exige um giro baseado em atan2(0, 0).
        self.erro = (0.0 if self.d <= self.threshold_distance
                     else self.ajuste_angulo(math.atan2(dy, dx) - self.yaw))
        return self.erro, self.d

    def velocidade_angular(self, compensar=False):
        """Retorna rad/s saturados; opcionalmente soma a compensação de zona morta."""
        velocidade = self.kp_ang * self.erro
        if compensar and self.erro != 0.0:
            # [CORRIGIDO] copysign substitui abs(w)/w, que dividia por zero.
            velocidade += math.copysign(self.min_abs_ang_vel, self.erro)
        return max(-self.max_ang_vel, min(self.max_ang_vel, velocidade))

    def center(self):
        """Gira parado até alinhar; se já chegou, vai direto para stop."""
        self.twist = Twist()
        if self.d is None or self.erro is None:
            return
        if self.d <= self.threshold_distance:
            self.robot_state = 'stop'
        elif abs(self.erro) <= self.threshold_angle:
            self.robot_state = 'goto'
        else:
            self.twist.angular.z = self.velocidade_angular(compensar=True)

    def goto(self):
        """Avança com P linear/angular; grande desvio exige novo alinhamento parado."""
        self.twist = Twist()
        if self.d is None or self.erro is None:
            return
        if self.d <= self.threshold_distance:
            self.robot_state = 'stop'
            return
        if abs(self.erro) > self.threshold_recenter:
            # [CORRIGIDO] Não avança apontando para longe do alvo.
            self.robot_state = 'center'
            return
        self.twist.angular.z = self.velocidade_angular()
        self.twist.linear.x = min(self.kp_lin * self.d, self.vel_max)

    def stop(self):
        """Zera, cancela o timer se existir e sinaliza done; é idempotente."""
        self.twist = Twist()
        timer = self.timer
        self.timer = None
        if timer is not None:
            timer.cancel()
            self.destroy_timer(timer)
        self.robot_state = 'done'

    def done(self):
        """Mantém zero, sem precisar de sensor nem cancelar novamente."""
        self.twist = Twist()

    def control(self):
        """Valida odometria, atualiza erro, executa o estado e publica o comando."""
        self.twist = Twist()
        if self.robot_state in ('center', 'goto'):
            # [CORRIGIDO] None ou pose antiga nunca geram comando de avanço.
            if self.get_angular_error() is None:
                if not self._aviso_odom:
                    self.get_logger().warning('Aguardando odometria válida e recente; velocidade zero.')
                    self._aviso_odom = True
                self.robot_state = 'center'
                self.cmd_vel_pub.publish(self.twist)
                return
            self._aviso_odom = False
        self.state_machine[self.robot_state]()
        self.cmd_vel_pub.publish(self.twist)


def main(args=None):
    """Demonstra o alvo efetivo do original: Point(0, 1.2, 0), em odom."""
    # [CORRIGIDO] Foi removido o primeiro Point, sobrescrito antes de ser usado.
    executar(GoTo, iniciar=lambda no: no.reset(Point(x=0.0, y=1.2, z=0.0)),
             ate_done=True, args=args)


if __name__ == '__main__':
    main()
