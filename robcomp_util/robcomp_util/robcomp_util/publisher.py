# Para que serve: publicar o horário Unix e um contador no tópico /publisher.
# Exercício relacionado: APS 2, Exercício 1 (correspondência confirmada).
# Fonte: https://insper.github.io/robotica-computacional/modulos/02-intro-ros/aps/enunciado/
"""Publisher da APS 2, preservando a interface PubSubAPS instalada.

A definição .msg de PubSubAPS não veio no ZIP. Antes de executar, confira:
    ros2 interface show robcomp_interfaces/msg/PubSubAPS

O site menciona int8 para counter e float32 para time, mas também mostra um
contador maior que 127. [CORRIGIDO] O código consulta os tipos reais; não altera
a interface para tentar resolver essa inconsistência. Se time for float32, o
horário Unix perde precisão de dezenas de segundos e não serve para medir delay
pequeno. Mesmo float64 não preserva nanossegundos individuais na época atual.
"""

import time

from rclpy.node import Node
from robcomp_interfaces.msg import PubSubAPS

from robcomp_util.execucao import executar


# [CORRIGIDO] Cada inteiro ROS possui um limite: Python int não tem esse limite,
# mas o campo serializado tem. O contador não pode simplesmente crescer sem fim.
LIMITES_INTEIROS = {
    'int8': (-(2**7), 2**7 - 1),
    'uint8': (0, 2**8 - 1),
    'int16': (-(2**15), 2**15 - 1),
    'uint16': (0, 2**16 - 1),
    'int32': (-(2**31), 2**31 - 1),
    'uint32': (0, 2**32 - 1),
    'int64': (-(2**63), 2**63 - 1),
    'uint64': (0, 2**64 - 1),
}


class Publisher(Node):
    """Nó publisher_node: envia PubSubAPS a cada 0,25 segundo."""

    def __init__(self):
        """Inicializa campos, confere a interface e registra publisher/timer."""
        super().__init__('publisher_node')
        self.count = 0  # [CORRIGIDO] A primeira mensagem tem counter igual a 0.

        # Os metadados pertencem à classe gerada a partir da .msg instalada.
        self.tipos_campos = PubSubAPS.get_fields_and_field_types()
        tipo_contador = self.tipos_campos.get('counter')
        tipo_tempo = self.tipos_campos.get('time')
        if tipo_contador not in LIMITES_INTEIROS:
            raise RuntimeError(
                'PubSubAPS.counter precisa ser um inteiro ROS conhecido. '
                f'Tipo instalado: {tipo_contador!r}. Confira ros2 interface show.')
        if tipo_tempo not in ('float', 'double', 'float32', 'float64'):
            raise RuntimeError(
                'PubSubAPS.time precisa representar segundos como float. '
                f'Tipo instalado: {tipo_tempo!r}. Confira ros2 interface show.')
        self.limites_contador = LIMITES_INTEIROS[tipo_contador]
        if tipo_tempo in ('float', 'float32'):
            self.get_logger().warning(
                'PubSubAPS.time é float32: horário Unix perde precisão; '
                'o subscriber não poderá estimar delays pequenos com fidelidade.')

        self.vel_pub = self.create_publisher(PubSubAPS, '/publisher', 10)
        # 10 = profundidade da fila; o perfil padrão rclpy é RELIABLE/VOLATILE.
        self.timer = self.create_timer(0.25, self.control)

    def control(self):
        """Publica a mensagem atual e só então incrementa.

        Parâmetros: apenas self, fornecido pela instância.
        Retorno: None; o resultado observável é a publicação em /publisher.
        Não há loop bloqueante: o timer agenda a próxima chamada.
        """
        minimo, maximo = self.limites_contador
        if not minimo <= self.count <= maximo:
            # [CORRIGIDO] Cancela antes de atribuir valor que causaria overflow.
            self.get_logger().warning(
                f'Contador esgotou o tipo {self.tipos_campos["counter"]}: '
                f'último valor possível é {maximo}. Publicações interrompidas; '
                'confirme a interface exigida pelo exercício.')
            self.timer.cancel()
            return

        msg = PubSubAPS()  # Não são inventados campos além dos dois conhecidos.
        msg.counter = self.count
        # [CORRIGIDO] Tempo civil Unix nos dois nós, mesmo com use_sim_time=True.
        # A resolução da origem é ns; divisão e mensagem usam ponto flutuante.
        current_time = time.time_ns() / 1e9
        msg.time = current_time
        self.vel_pub.publish(msg)
        print(
            f'Olá, são {current_time:.9f} e estou publicando '
            f'pela {self.count}ª vez')
        self.count += 1  # [CORRIGIDO] Incrementa depois da publicação.


def main(args=None):
    """Recebe args do CLI e delega init/spin/limpeza ao executor compartilhado."""
    executar(Publisher, args=args)


if __name__ == '__main__':
    main()
