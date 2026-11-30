# Para que serve: reutilizar a leitura da posição e da orientação publicadas em /odom.
# Exercício relacionado: Capítulo 3, Atividade 3 — Entendendo a Odometria.
# Referência: https://insper.github.io/robotica-computacional/modulos/03-laser-e-robo/atividades/3-odometria/

"""Leitura de odometria como mixin: combine esta classe com um Node já iniciado."""

import math
from time import monotonic

from nav_msgs.msg import Odometry
from rclpy.qos import QoSProfile, ReliabilityPolicy


def quaternion_para_euler(componentes):
    """Recebe (x, y, z, w) e retorna (roll, pitch, yaw), em radianos.

    Um quaternion descreve a orientação em quatro números. ValueError indica
    orientação inválida; não se deve substituir essa situação por yaw igual a zero.
    """
    # [CORRIGIDO] Valida e normaliza o quaternion antes das fórmulas trigonométricas.
    x, y, z, w = (float(valor) for valor in componentes)
    if not all(math.isfinite(valor) for valor in (x, y, z, w)):
        raise ValueError('Quaternion contém componente não finita.')
    escala = max(abs(valor) for valor in (x, y, z, w))
    if escala <= 1e-12:
        raise ValueError('Quaternion nulo ou quase nulo não representa uma orientação.')
    # Dividir primeiro pela maior componente evita estouro ao calcular a norma.
    x, y, z, w = (valor / escala for valor in (x, y, z, w))
    norma = math.hypot(x, y, z, w)  # Comprimento do vetor, agora entre 1 e 2.
    x, y, z, w = (valor / norma for valor in (x, y, z, w))

    # Roll é a rotação ao redor de x; atan2 preserva o quadrante do ângulo.
    roll = math.atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y))
    # [CORRIGIDO] O clamp limita o argumento a [-1, 1], domínio de asin.
    seno_pitch = max(-1.0, min(1.0, 2.0 * (w * y - z * x)))
    pitch = math.asin(seno_pitch)  # Rotação ao redor de y.
    yaw = math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
    return roll, pitch, yaw  # Yaw é a orientação no plano do chão, ao redor de z.


class Odom:
    """Acrescenta /odom a um Node; esta classe sozinha não é um nó ROS 2."""

    def __init__(self):
        """Cria a assinatura; pressupõe que Node.__init__(self, nome) já rodou."""
        # [CORRIGIDO] None significa “ainda não recebi”; zero seria uma posição válida.
        self.x = None
        self.y = None
        self.yaw = None
        self.odom_ready = False
        self.ultima_odom = None  # Instante monotônico da última mensagem válida.
        self.erro_odom = None
        self.odom_sub = self.create_subscription(
            Odometry,  # Mensagem que traz posição, orientação e velocidades.
            '/odom',
            self.odom_callback,  # Passa o método sem parênteses; o ROS o chamará.
            # [CORRIGIDO] Aceita publishers BEST_EFFORT ou RELIABLE.
            QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT),
        )
        # [CORRIGIDO] Sem spin_once aqui: o main processa callbacks sem travar o construtor.

    def euler_from_quaternion(self, orientation):
        """Recebe geometry_msgs/Quaternion e retorna roll, pitch e yaw em radianos."""
        return quaternion_para_euler(
            (orientation.x, orientation.y, orientation.z, orientation.w)
        )

    def odom_callback(self, msg: Odometry):
        """Atualiza x/y/yaw a cada Odometry válida; não retorna valor."""
        try:
            x = float(msg.pose.pose.position.x)  # Metros no referencial de odometria.
            y = float(msg.pose.pose.position.y)
            if not math.isfinite(x) or not math.isfinite(y):
                raise ValueError('Posição da odometria não é finita.')
            # [-1] pega o último elemento da tupla (roll, pitch, yaw).
            yaw = self.euler_from_quaternion(msg.pose.pose.orientation)[-1]
        except (ValueError, TypeError, OverflowError) as erro:
            # [CORRIGIDO] Mensagem inválida não autoriza usar a posição anterior.
            self.odom_ready = False
            self.erro_odom = str(erro)
            return

        self.x, self.y, self.yaw = x, y, yaw
        self.ultima_odom = monotonic()  # Não depende de pausas do relógio ROS.
        self.odom_ready = True
        self.erro_odom = None

    def odom_recente(self, limite=0.5):
        """Retorna True se há posição válida com idade de até limite segundos."""
        # [CORRIGIDO] Uma mensagem recebida uma vez não garante que o sensor continue ativo.
        return (
            self.odom_ready
            and self.ultima_odom is not None
            and 0.0 <= monotonic() - self.ultima_odom <= limite
        )
