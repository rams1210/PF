# Para que serve: modelo canônico de nó que recebe dados, processa e publica resultados.
# Exercício relacionado: Capítulo 3, atividade 2 — Estrutura básica de um nó.
"""Ponto de partida: acrescente assinaturas, publishers e a lógica de control()."""

from rclpy.node import Node

from robcomp_util.execucao import executar


class BaseNode(Node):
    """Nó básico com um timer; não comanda movimento por conta própria."""

    def __init__(self):
        """Cria o nó, seus atributos e, por último, o timer de 0,25 s."""
        super().__init__('base_node')
        # Inicialize aqui os atributos lidos pelos callbacks, antes das assinaturas.
        # Crie aqui subscribers e publishers exigidos pelo enunciado.
        # [CORRIGIDO] Não há spin_once no construtor: ele podia bloquear sem callbacks.
        self.timer = self.create_timer(0.25, self.control)

    def control(self):
        """Executa um passo de processamento a cada 0,25 s; retorna None.

        Um callback deve retornar rapidamente, para os sensores também serem
        processados. Adapte este método à questão antes de publicar resultados.
        """
        self.get_logger().info('running...')


def main(args=None):
    """Delega inicialização, spin e encerramento ao helper compartilhado."""
    executar(BaseNode, args=args)


if __name__ == '__main__':
    main()
