# Para que serve: inspecionar o setor frontal do laser sem comandar movimento.
# Exercício relacionado: Capítulo 3, Atividade 4 — Entendendo o Laser, seção Testando.
# Referência: https://insper.github.io/robotica-computacional/modulos/03-laser-e-robo/atividades/4-laser/

"""Teste manual do laser: ros2 run robcomp_util test_laser."""

from rclpy.node import Node

from robcomp_util.execucao import executar
from robcomp_util.laser import Laser


class TestLaser(Node, Laser):
    """Combina os recursos de Node com a leitura e a validação do Laser."""

    def __init__(self):
        """Inicializa a assinatura e ajusta o setor frontal para -10° a +10°."""
        Node.__init__(self, 'test_laser_node')
        Laser.__init__(self)
        self.opening = 10.0  # Meia abertura, em graus; o setor tem abertura total de 20°.
        self.timer = self.create_timer(0.25, self.control)

    def control(self):
        """Distingue obstáculo conhecido, caminho livre e medida insuficiente."""
        if not self.scan_recente(limite=1.0):
            detalhe = self.erro_scan or 'aguardando /scan ou leitura antiga'
            self.get_logger().info(f'Laser indisponível: {detalhe}.')
            return
        # [CORRIGIDO] Leituras válidas revelam obstáculo mesmo em setor incompleto.
        obstaculo = bool(self.validos_frente) and min(self.validos_frente) < 1.0
        self.get_logger().info(f'Frente: {self.front} | obstáculo a menos de 1 m: {obstaculo}')
        if not self.front_valid:
            self.get_logger().info('Há medidas desconhecidas: não é possível afirmar frente livre.')
        else:
            self.get_logger().info(
                f'Todas as medidas frontais válidas; livre > 1 m: '
                f'{self.frente_livre(distancia=1.0, limite=1.0)}'
            )


def main(args=None):
    """Executa o nó de inspeção com os argumentos ROS opcionais recebidos."""
    executar(TestLaser, args=args)


if __name__ == '__main__':
    main()
