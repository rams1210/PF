# Para que serve: ler /scan e separar distâncias à frente, à esquerda, atrás e à direita.
# Exercício relacionado: Capítulo 3, Atividade 4 — Entendendo o Laser.
# Referência: https://insper.github.io/robotica-computacional/modulos/03-laser-e-robo/atividades/4-laser/

"""Mixin de LaserScan com validação de medidas e setores definidos em graus."""

import math
from time import monotonic

from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan


class Laser:
    """Acrescenta /scan a um Node já inicializado.

    Pressupõe que o eixo x do frame do laser aponte à frente do robô. Uma montagem
    girada exige transformar os ângulos por TF ou adaptar os centros dos setores.
    """

    def __init__(self):
        """Inicializa listas e assinatura; o processamento ROS fica a cargo do main."""
        self.opening = 5.0  # Meia abertura em graus: setor de -5° a +5°.
        # [CORRIGIDO] Infinito mantém listas utilizáveis, mas NÃO confirma espaço livre.
        self.laser_msg = []
        self.front = [math.inf]
        self.left = [math.inf]
        self.back = [math.inf]
        self.right = [math.inf]
        self.scan_ready = False  # Chegou um scan com estrutura utilizável.
        self.front_valid = False  # TODAS as amostras do setor frontal são válidas.
        self.validos_frente = []  # Valores finitos e dentro dos limites do sensor.
        self.setores_validos = {nome: False for nome in ('front', 'left', 'back', 'right')}
        self.ultima_leitura = None
        self.erro_scan = None
        self.scan_sub = self.create_subscription(
            LaserScan,
            '/scan',
            self.scan_callback,
            QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT),
        )
        # [CORRIGIDO] Não há spin_once bloqueante no construtor.

    def _invalidar_scan(self, motivo):
        """Marca uma mensagem inutilizável; motivo descreve o problema para diagnóstico."""
        self.scan_ready = False
        self.front_valid = False
        self.validos_frente = []
        self.laser_msg = []
        for nome in self.setores_validos:
            setattr(self, nome, [math.inf])
            self.setores_validos[nome] = False
        self.erro_scan = motivo

    def scan_callback(self, robcompehlegal: LaserScan):
        """Recebe LaserScan e atualiza setores e flags; preserva o argumento original."""
        msg = robcompehlegal  # Nome curto local; não muda a API do método.
        try:
            angulo_inicial = float(msg.angle_min)
            incremento = float(msg.angle_increment)
            minimo, maximo = float(msg.range_min), float(msg.range_max)
            abertura = math.radians(float(self.opening))  # Graus → radianos.
            metadados = (angulo_inicial, incremento, minimo, maximo, abertura)
            if not all(math.isfinite(valor) for valor in metadados):
                raise ValueError('Metadados do laser não são finitos.')
            if not msg.ranges or incremento == 0.0 or minimo < 0.0 or maximo <= minimo:
                raise ValueError('Scan vazio ou limites/incremento inválidos.')
            if not 0.0 < abertura <= math.pi:
                raise ValueError('opening deve estar entre 0 e 180 graus, excluindo zero.')
            valores = [float(valor) for valor in msg.ranges]
        except (ValueError, TypeError, OverflowError) as erro:
            self._invalidar_scan(str(erro))
            return

        # [CORRIGIDO] Zero, NaN, infinito e valores fora do alcance são desconhecidos.
        validas = [math.isfinite(valor) and 0.0 < valor and minimo <= valor <= maximo
                   for valor in valores]
        self.laser_msg = [valor if valida else math.inf
                          for valor, valida in zip(valores, validas)]
        # [CORRIGIDO] Índice → angle_min + índice * angle_increment.
        # Não pressupomos uma amostra por grau nem que o índice zero aponte à frente.
        angulos = [angulo_inicial + indice * incremento for indice in range(len(valores))]
        for nome, centro in (('front', 0.0), ('left', math.pi / 2.0),
                             ('back', math.pi), ('right', -math.pi / 2.0)):
            # atan2(sin, cos) reduz a diferença angular ao intervalo [-pi, pi].
            indices = [indice for indice, angulo in enumerate(angulos)
                       if abs(math.atan2(math.sin(angulo - centro),
                                         math.cos(angulo - centro))) <= abertura + 1e-12]
            setor = [self.laser_msg[indice] for indice in indices]
            setattr(self, nome, setor if setor else [math.inf])
            # Setor sem amostras ou com medida desconhecida não é seguro.
            self.setores_validos[nome] = bool(indices) and all(validas[i] for i in indices)

        self.validos_frente = [valor for valor in self.front if math.isfinite(valor)]
        self.front_valid = self.setores_validos['front']
        self.scan_ready = True  # Estrutura utilizável não significa frente confiável.
        self.ultima_leitura = monotonic()
        self.erro_scan = None

    def scan_recente(self, limite=0.5):
        """Retorna True se chegou um scan estruturalmente válido até limite segundos atrás."""
        return (
            self.scan_ready
            and self.ultima_leitura is not None
            and 0.0 <= monotonic() - self.ultima_leitura <= limite
        )

    def frente_livre(self, distancia=0.5, limite=0.5):
        """Retorna True com frente recente, toda válida e além de distancia metros."""
        # [CORRIGIDO] min([inf]) > distancia sozinho não prova caminho livre.
        return self.scan_recente(limite) and self.front_valid and min(self.front) > distancia
