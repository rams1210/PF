# Para que serve: Executar um nó e tentar enviar velocidade zero ao encerrar.
# Exercício relacionado: Não encontrado no site; apoio novo desta revisão para
# reduzir a repetição de main() e limpar também os nós auxiliares dos clientes.
# [ADICIONADO] Não garante parada física em falha de rede, energia ou kill -9.
"""Inicialização, processamento de callbacks e encerramento dos exemplos."""

import signal
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.executors import ExternalShutdownException
from rclpy.signals import SignalHandlerOptions


def executar(criar_no, iniciar=None, ate_done=False, args=None):
    """Cria e executa um nó; retorna None.

    criar_no: classe ou função sem argumentos que devolve um Node.
    iniciar: função opcional chamada uma vez, por exemplo lambda no: no.reset(1).
    ate_done: termina quando robot_state vira 'done'; False espera Ctrl+C.
    args: argumentos opcionais enviados à inicialização ROS.
    Use no main, na thread principal; não chame dentro de um callback.
    """
    encerrar = False

    def solicitar_parada(numero, frame):
        # O sinal apenas marca uma flag; a limpeza ocorre fora do callback.
        nonlocal encerrar
        encerrar = True

    # [CORRIGIDO] O contexto deve continuar válido para publicar a parada final.
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    anteriores = {}
    no = None
    try:
        for numero in (signal.SIGINT, signal.SIGTERM):
            anteriores[numero] = signal.signal(numero, solicitar_parada)
        no = criar_no()
        if iniciar is not None:
            iniciar(no)
        # timeout impede ficar bloqueado sem callbacks depois de receber sinal.
        while rclpy.ok() and not encerrar:
            if ate_done and getattr(no, 'robot_state', None) == 'done':
                break
            rclpy.spin_once(no, timeout_sec=0.1)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if no is not None:
            nos = [no]
            # Os três clientes do material guardam seus filhos nestes atributos.
            for nome in ('acao_node', 'andar_node', 'goto_node'):
                filho = getattr(no, nome, None)
                if filho is not None and all(filho is not item for item in nos):
                    nos.append(filho)
            for item in nos:
                for nome in ('timer', 'ctrl_timer'):
                    timer = getattr(item, nome, None)
                    if timer is not None:
                        timer.cancel()
            for _ in range(3):
                if not rclpy.ok():
                    break
                for item in nos:
                    pub = getattr(item, 'cmd_vel_pub', None)
                    if pub is not None:
                        pub.publish(Twist())
                time.sleep(0.03)  # Só na saída; nunca no controle periódico.
            for item in reversed(nos):
                fechar = getattr(item, 'fechar_janelas', None)
                if fechar is not None:
                    fechar()
                item.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        for numero, anterior in anteriores.items():
            signal.signal(numero, anterior)
