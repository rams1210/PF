# Para que serve: controlar o seguimento de linha com erro visual normalizado.
# Exercício relacionado: capítulo 7, atividade 2, Prática 1; apoio à APS 7, Ex. 1.
# Fonte: https://insper.github.io/robotica-computacional/modulos/07-controle/atividades/2-segue-linha/
"""Controlador proporcional, separado do produtor de visão.

Premissa explícita: /vision/erro_linha envia std_msgs/msg/Float64 contendo
erro = (cx_linha - metade_largura) / metade_largura, no intervalo [-1, 1].
Com essa convenção, linha à direita dá erro positivo e angular.z negativo.
O produtor desse tópico não veio no ZIP. Este módulo não detecta a linha nem
resolve sozinho a volta completa pedida na APS 7. Ausência, NaN, valor fora da
faixa e dado recebido há mais de 0,5 s mantêm a velocidade zero.

É uma ação local por estados, sem ActionServer/ActionClient da ROS 2.
"""

import math
import time

from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from std_msgs.msg import Float64

from robcomp_util.execucao import executar


class SegueLinha(Node):
    """Segue com erro válido e recente, até o cliente pedir o estado stop."""

    def __init__(self):
        """Inicializa estados, dados e interfaces antes de iniciar o timer."""
        super().__init__('seguelinha_node')
        self.robot_state = 'seguir'
        self.state_machine = {
            'seguir': self.seguir,
            'stop': self.stop,
            'done': self.done,  # [CORRIGIDO] Estado alcançado por stop agora existe.
        }
        self.twist = Twist()
        self.erro = None
        self.ultima_mensagem = None
        self.avisou_invalido = False
        self.kp = 0.7  # Ganho proporcional preservado do arquivo enviado.
        self.base_linear = 0.22  # m/s; valide a escolha na pista do laboratório.
        self.limite_angular = 0.4  # rad/s; preserva a saturação original.
        self.timeout_erro = 0.5  # [CORRIGIDO] Não segue usando leitura abandonada.

        self.cmd_vel_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.erro_sub = self.create_subscription(
            Float64, '/vision/erro_linha', self.erro_callback,
            QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.timer = self.create_timer(0.08, self.control)  # 12,5 Hz nominais.
        self.get_logger().info('SegueLinha aguardando erro visual normalizado.')

    def erro_callback(self, msg: Float64):
        """Valida o erro e marca o instante monotônico da recepção local.

        Parâmetro msg: Float64 normalizado; NaN pode indicar perda da linha no
        produtor. Retorno: None; erro inválido apaga a leitura anterior.
        """
        erro = float(msg.data)
        if not math.isfinite(erro) or not -1.0 <= erro <= 1.0:
            # [CORRIGIDO] Não mantém a última correção depois de dado inválido.
            self.erro = None
            self.ultima_mensagem = None
            if not self.avisou_invalido:
                self.get_logger().warning(
                    'Erro de linha inválido: esperado valor finito em [-1, 1]. '
                    'Movimento suspenso até uma nova leitura válida.')
            self.avisou_invalido = True
            return
        self.erro = erro
        self.ultima_mensagem = time.monotonic()
        self.avisou_invalido = False

    def seguir(self):
        """Calcula Twist com erro recente; retorna None sem bloquear.

        A linha não é encontrada aqui: o dado vem do subscriber. A publicação
        de velocidade fica exclusivamente em control().
        """
        if self.erro is None or self.ultima_mensagem is None:
            return  # control() já zerou a velocidade neste ciclo.
        if time.monotonic() - self.ultima_mensagem > self.timeout_erro:
            # [CORRIGIDO] Sensor sem atualizar: aguarda dado novo sem avançar.
            self.erro = None
            self.ultima_mensagem = None
            self.get_logger().warning('Erro visual desatualizado; robô parado.')
            return
        rot = self.kp * self.erro
        # Saturação mantém o comando angular dentro do limite definido.
        rot = max(-self.limite_angular, min(rot, self.limite_angular))
        self.twist.linear.x = self.base_linear
        self.twist.angular.z = -rot  # Sinal depende da premissa do cabeçalho.

    def stop(self):
        """Solicita parada e finaliza a tarefa local; retorna None."""
        self.twist = Twist()
        self.robot_state = 'done'

    def done(self):
        """Mantém o robô parado enquanto o nó existir; retorna None."""
        self.twist = Twist()  # [CORRIGIDO] Estado final acessível, sem KeyError.

    def control(self):
        """Despacha um estado e publica uma vez, sem loop bloqueante."""
        # [CORRIGIDO] Nenhum estado herda velocidade do ciclo anterior.
        self.twist = Twist()
        estado = self.state_machine.get(self.robot_state)
        if estado is None:
            self.get_logger().error(
                f'Estado desconhecido {self.robot_state!r}; finalizando parado.')
            self.stop()
        else:
            estado()  # O dicionário guarda métodos, não o retorno dos métodos.
        self.cmd_vel_pub.publish(self.twist)

    def reset(self):
        """Reinicia a tarefa, exigindo mensagem visual posterior ao reset.

        Parâmetros: apenas self. Retorno: None. Não cria timers adicionais.
        O timer normal publica zero até erro_callback receber dado válido.
        """
        self.twist = Twist()
        self.robot_state = 'seguir'
        self.erro = None
        self.ultima_mensagem = None  # [CORRIGIDO] Dado anterior não autoriza avanço.
        self.avisou_invalido = False


def main(args=None):
    """Executa o nó e delega a parada no encerramento ao executor comum."""
    executar(SegueLinha, args=args)


if __name__ == '__main__':
    main()
