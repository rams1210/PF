# Para que serve: publicar posições para o ombro e para os dedos da garra do robô.
# Exercício relacionado: Capítulo 7, atividade 3 — Controlando a Garra.
# https://insper.github.io/robotica-computacional/modulos/07-controle/atividades/3-garra/
"""Mixin da garra: inicializar depois de uma instância de Node.

Comandos/valores preservados do arquivo enviado. São posições dos controladores;
confirme os limites mecânicos no robô antes de usar. Publicar não confirma que
o servo chegou à posição nem que há um objeto preso.
"""

import math
import time

from std_msgs.msg import Float64


class Garra:
    """Acrescenta publishers e o método controla_garra a um nó ROS 2."""

    def __init__(self):
        self.delay = 2.0  # Tempo nominal de acomodação [s], não feedback do servo.
        self.ombro_pub = self.create_publisher(
            Float64, '/joint1_position_controller/command', 10)
        self.garra_pub = self.create_publisher(
            Float64, '/joint2_position_controller/command', 10)

    def controla_garra(self, command: str, aguardar=True):
        """Publica um comando; retorna seu tempo nominal de acomodação em s.

        command: 'open', 'close', 'up', 'mid' ou 'down' (API original).
        aguardar=True mantém a espera antiga; False retorna imediatamente.
        Em callbacks prefira False e aguarde por estado/deadline: sleep também
        bloqueia os callbacks de câmera/laser no executor de uma única thread.
        Comando desconhecido ou delay inválido gera ValueError, sem publicação.
        """
        posicoes = {
            'open': (self.garra_pub, -1.0),
            'close': (self.garra_pub, 0.0),
            'up': (self.ombro_pub, 1.5),
            'mid': (self.ombro_pub, 0.0),
            'down': (self.ombro_pub, -1.0),
        }
        if command not in posicoes:
            raise ValueError(f'Comando de garra desconhecido: {command!r}')
        atraso = float(self.delay)
        if not math.isfinite(atraso) or atraso < 0.0:
            raise ValueError('delay da garra deve ser finito e não negativo.')
        publisher, posicao = posicoes[command]
        publisher.publish(Float64(data=posicao))
        # [CORRIGIDO] Repetir imediatamente a publicação não é confirmação de
        # entrega: uma mensagem contém o comando. Valide os servos fisicamente.
        if aguardar:
            time.sleep(atraso)  # Compatibilidade; PegaCreeper usa aguardar=False.
        return atraso
