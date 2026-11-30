# Para que serve: reutilizar odometria e laser sem movimentar o robô.
# Exercício relacionado: exemplo novo de integração dos sensores do capítulo 3.
from rclpy.node import Node
from robcomp_util.odom import Odom
from robcomp_util.laser import Laser
from robcomp_util.execucao import executar


class Consulta(Node, Odom, Laser):
    def __init__(self):
        Node.__init__(self, 'consulta_prova')  # Uma única inicialização de Node.
        Odom.__init__(self)  # Cria /odom e atributos; não espera mensagem aqui.
        Laser.__init__(self)  # Cria /scan e os setores.
        self.opening = 10.0  # Meia abertura do setor em graus.
        self.timer = self.create_timer(0.25, self.control)

    def control(self):
        if not self.odom_recente(1.0) or not self.scan_recente(0.5):
            self.get_logger().info('Aguardando sensores recentes...')
            return
        texto = (f'x={self.x:.2f} m; y={self.y:.2f} m; '
                 f'yaw={self.yaw:.2f} rad; '
                 f'frente confirmada livre >0.5 m? {self.frente_livre(0.5)}')
        self.get_logger().info(texto)


def main(args=None):
    executar(Consulta, args=args)


if __name__ == '__main__':
    main()
