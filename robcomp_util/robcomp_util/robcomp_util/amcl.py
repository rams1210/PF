# Para que serve: combinar TF map→odom, odometria e mapa para consultar a pose no mapa.
# Exercício relacionado: Capítulo 8, Atividade 3 — AMCL Node.
# Referência: https://insper.github.io/robotica-computacional/modulos/08-slam/util/amcl.py

"""Leitor didático de localização e mapa, preservado como mixin.

Esta classe NÃO implementa o filtro de partículas AMCL. Um localizador externo,
como o AMCL do Nav2 ou um sistema SLAM, precisa publicar TF map→odom. /odom fornece
odom→base; /map fornece OccupancyGrid. A composição abaixo é planar e usa os
últimos dados recebidos, sem interpolação temporal: não substitui tf2 para navegação.
"""

import math
from time import monotonic

import numpy as np
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from tf2_msgs.msg import TFMessage

from robcomp_util.execucao import executar
from robcomp_util.odom import quaternion_para_euler


class AMCL:
    """Mixin: inicialize Node antes de AMCL; o construtor nunca espera mensagens."""

    def __init__(self):
        """Inicializa dados e assinaturas; prontidão é consultada pelas flags públicas."""
        # [CORRIGIDO] Cada fonte tem sua flag; nenhuma depende da ordem das callbacks.
        self.odom_ready = False
        self.tf_ready = False
        self.map_ready = False
        self.pose_ready = False
        self.amcl_ready = False  # Pose + mapa recebidos e posição dentro da imagem.
        self.odom_x = self.odom_y = self.odom_yaw = None
        self.x = self.y = self.yaw = None
        self.start = None  # (linha, coluna) do robô na imagem; None quando indisponível.
        self.dentro_mapa = False
        self.ultima_odom = None
        self.ultima_tf = None
        self.ultimo_mapa = None
        self.erro_amcl = None
        self.map_frame = 'map'
        self.odom_frame = 'odom'
        self.map_to_odom = None  # Tupla (translação_x, translação_y, yaw).
        self.resolution = None  # Metros por célula da grade.
        self.origin_x = self.origin_y = self.origin_yaw = None
        self.height = self.width = 0
        self.map_array = None  # Imagem uint8: livre=255, ocupado=0, desconhecido=128.
        self.occupancy_grid = None  # Grade de ocupação original, antes do flip vertical.

        self.odom_sub = self.create_subscription(
            Odometry, '/odom', self.odom_callback,
            QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT),
        )
        self.tf_sub = self.create_subscription(
            TFMessage, '/tf', self.tf_callback,
            QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE),
        )
        # [CORRIGIDO] Uma transformação fixa pode ser publicada em /tf_static.
        self.tf_static_sub = self.create_subscription(
            TFMessage, '/tf_static', self.tf_callback,
            QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        self.map_sub = self.create_subscription(
            OccupancyGrid, '/map', self.map_callback,
            # [CORRIGIDO] Recebe também o mapa retido por um map_server já iniciado.
            # O publisher de /map precisa oferecer TRANSIENT_LOCAL e RELIABLE.
            QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        # [CORRIGIDO] Não há while/spin_once no construtor nem espera por mapa/TF.

    def euler_from_quaternion(self, quaternion: list):
        """Recebe [x, y, z, w] e retorna roll, pitch, yaw em radianos, com validação."""
        return quaternion_para_euler(quaternion)

    def odom_callback(self, msg):
        """Recebe Odometry em odom e atualiza a composição quando os dados são válidos."""
        try:
            # A posição recebida precisa estar no mesmo referencial usado no TF map→odom.
            frame = msg.header.frame_id.lstrip('/')
            if frame and frame != self.odom_frame:
                raise ValueError(f'/odom está no frame {frame}, esperado {self.odom_frame}.')
            x, y = float(msg.pose.pose.position.x), float(msg.pose.pose.position.y)
            if not math.isfinite(x) or not math.isfinite(y):
                raise ValueError('Posição de /odom não é finita.')
            q = msg.pose.pose.orientation
            roll, pitch, yaw = self.euler_from_quaternion([q.x, q.y, q.z, q.w])
            if abs(roll) > 1e-3 or abs(pitch) > 1e-3:
                raise ValueError('Este exemplo planar pressupõe roll e pitch próximos de zero.')
        except (ValueError, TypeError, OverflowError) as erro:
            self.odom_ready = False
            self.pose_ready = self.amcl_ready = False
            self.start = None
            self.erro_amcl = str(erro)
            return
        self.odom_x, self.odom_y, self.odom_yaw = x, y, yaw
        self.odom_ready = True
        self.ultima_odom = monotonic()
        self._atualizar_pose()

    def tf_callback(self, msg):
        """Lê TFMessage e guarda somente a transformação direta map→odom."""
        for transformacao in msg.transforms:
            pai = transformacao.header.frame_id.lstrip('/')
            filho = transformacao.child_frame_id.lstrip('/')
            # [CORRIGIDO] Validar somente o filho 'odom' aceitava pais incorretos.
            if pai != self.map_frame or filho != self.odom_frame:
                continue
            try:
                t = transformacao.transform.translation
                x, y = float(t.x), float(t.y)
                if not math.isfinite(x) or not math.isfinite(y):
                    raise ValueError('Translação map→odom não é finita.')
                q = transformacao.transform.rotation
                roll, pitch, yaw = self.euler_from_quaternion([q.x, q.y, q.z, q.w])
                if abs(roll) > 1e-3 or abs(pitch) > 1e-3:
                    raise ValueError('TF map→odom precisa ser planar neste exemplo.')
            except (ValueError, TypeError, OverflowError) as erro:
                self.tf_ready = False
                self.pose_ready = self.amcl_ready = False
                self.start = None
                self.erro_amcl = str(erro)
                return
            self.map_to_odom = (x, y, yaw)
            self.tf_ready = True
            self.ultima_tf = monotonic()
        # [CORRIGIDO] Também funciona se TF chegou antes de /odom ou /map.
        self._atualizar_pose()

    def _atualizar_pose(self):
        """Compõe pose 2D usando os dados disponíveis; recalcula o pixel quando há mapa."""
        self.pose_ready = self.odom_ready and self.tf_ready
        self.amcl_ready = False
        self.start = None
        self.dentro_mapa = False
        if not self.pose_ready:
            return
        tx, ty, angulo = self.map_to_odom
        c, s = math.cos(angulo), math.sin(angulo)
        # map→base = map→odom × odom→base: gira a posição e soma a translação.
        self.x = tx + c * self.odom_x - s * self.odom_y
        self.y = ty + s * self.odom_x + c * self.odom_y
        soma = angulo + self.odom_yaw
        self.yaw = math.atan2(math.sin(soma), math.cos(soma))  # Ângulo entre -pi e pi.
        if self.map_ready:
            linha, coluna = self.world_to_map(self.x, self.y)
            self.dentro_mapa = 0 <= linha < self.height and 0 <= coluna < self.width
            if self.dentro_mapa:
                self.start = (linha, coluna)
                self.amcl_ready = True
        self.erro_amcl = None

    def process_map(self, map_array):
        """Recebe grade 2D de ocupação e retorna imagem uint8 com a mesma dimensão."""
        grade = np.asarray(map_array)
        if grade.ndim != 2:
            raise ValueError('A grade de ocupação precisa ter duas dimensões.')
        imagem = np.full(grade.shape, 128, dtype=np.uint8)  # Desconhecido em cinza.
        imagem[(grade >= 0) & (grade < 60)] = 255  # Mantém o limiar do código original.
        imagem[(grade >= 60) & (grade <= 100)] = 0  # Probabilidade alta: ocupado, preto.
        # [CORRIGIDO] Sem morfologia ou padding: não apaga obstáculos nem altera coordenadas.
        # A grade cresce em y para cima; a imagem cresce em linhas para baixo.
        return np.flipud(imagem).copy()

    def map_callback(self, msg):
        """Recebe OccupancyGrid, valida metadados e atualiza imagem e transformação de pixels."""
        try:
            resolucao = float(msg.info.resolution)
            largura, altura = int(msg.info.width), int(msg.info.height)
            if not math.isfinite(resolucao) or resolucao <= 0.0:
                raise ValueError('Resolução do mapa precisa ser positiva e finita.')
            if largura <= 0 or altura <= 0 or len(msg.data) != largura * altura:
                raise ValueError('Dimensões do mapa incompatíveis com o tamanho de data.')
            origem = msg.info.origin
            ox, oy = float(origem.position.x), float(origem.position.y)
            if not math.isfinite(ox) or not math.isfinite(oy):
                raise ValueError('Origem do mapa não é finita.')
            q = origem.orientation
            roll, pitch, angulo = self.euler_from_quaternion([q.x, q.y, q.z, q.w])
            if abs(roll) > 1e-3 or abs(pitch) > 1e-3:
                raise ValueError('A origem de OccupancyGrid precisa ser planar.')
            frame = msg.header.frame_id.lstrip('/') or self.map_frame
            if frame != self.map_frame:
                raise ValueError(f'/map está no frame {frame}, esperado {self.map_frame}.')
            grade = np.asarray(msg.data, dtype=np.int16).reshape((altura, largura))
            imagem = self.process_map(grade)
        except (ValueError, TypeError, OverflowError) as erro:
            self.map_ready = self.amcl_ready = False
            self.start = None
            self.erro_amcl = str(erro)
            return
        self.resolution = resolucao
        self.width, self.height = largura, altura
        self.origin_x, self.origin_y, self.origin_yaw = ox, oy, angulo
        self.occupancy_grid, self.map_array = grade, imagem
        self.map_ready = True
        self.ultimo_mapa = monotonic()
        self._atualizar_pose()

    def map_to_world(self, map_x, map_y):
        """Recebe (coluna, linha) da IMAGEM e retorna (x, y) do CENTRO da célula, em metros.

        A ordem dos argumentos é a original: map_x é coluna, map_y é linha.
        Se world_to_map retornou (linha, coluna), use map_to_world(coluna, linha).
        Índices fora da imagem são convertidos, mas não representam células do mapa.
        """
        if not self.map_ready:
            raise ValueError('Receba um /map válido antes de converter coordenadas.')
        coluna, linha = float(map_x), float(map_y)
        if not math.isfinite(coluna) or not math.isfinite(linha):
            raise ValueError('Coordenadas de pixel precisam ser finitas.')
        # [CORRIGIDO] +0,5 seleciona o centro; height-1-linha desfaz o flip vertical.
        local_x = (coluna + 0.5) * self.resolution
        local_y = (self.height - 1 - linha + 0.5) * self.resolution
        c, s = math.cos(self.origin_yaw), math.sin(self.origin_yaw)
        # [CORRIGIDO] A origem de OccupancyGrid também pode estar rotacionada.
        return (self.origin_x + c * local_x - s * local_y,
                self.origin_y + s * local_x + c * local_y)

    def world_to_map(self, world_x, world_y):
        """Recebe (x, y) em metros e retorna (linha, coluna) da IMAGEM, sem limitar à borda."""
        if not self.map_ready:
            raise ValueError('Receba um /map válido antes de converter coordenadas.')
        x, y = float(world_x), float(world_y)
        if not math.isfinite(x) or not math.isfinite(y):
            raise ValueError('Coordenadas do mundo precisam ser finitas.')
        dx, dy = x - self.origin_x, y - self.origin_y
        c, s = math.cos(self.origin_yaw), math.sin(self.origin_yaw)
        # Rotação inversa leva o ponto do mundo para os eixos locais da grade.
        local_x, local_y = c * dx + s * dy, -s * dx + c * dy
        coluna = math.floor(local_x / self.resolution)
        # [CORRIGIDO] floor também funciona para números negativos; int truncaria para zero.
        linha = self.height - 1 - math.floor(local_y / self.resolution)
        return linha, coluna  # NumPy e OpenCV acessam imagem[linha, coluna].

    def localizacao_recente(self, limite=1.0):
        """Retorna se há pose no mapa e /odom recente; não valida sincronismo do TF."""
        # TF pode ser atualizado lentamente ou ser fixo; não impomos a mesma idade a ele.
        # Para um robô em produção, use tf2 com timestamps e transformações sincronizadas.
        return (
            self.amcl_ready
            and self.ultima_odom is not None
            and 0.0 <= monotonic() - self.ultima_odom <= limite
        )


class AMCLNode(Node, AMCL):
    """Wrapper executável de inspeção; não inicia o localizador nem um servidor de mapas."""

    def __init__(self):
        """Cria um único Node e usa o mixin para assinar mapa, odometria e TF."""
        Node.__init__(self, 'amcl_estudo_node')
        AMCL.__init__(self)
        self.timer = self.create_timer(0.5, self.control)

    def control(self):
        """Mostra prontidão das fontes ou a pose e o pixel atuais, sem mover o robô."""
        if not self.localizacao_recente(limite=1.0):
            self.get_logger().info(
                f'Aguardando localização utilizável: odom={self.odom_ready}, '
                f'TF map→odom={self.tf_ready}, mapa={self.map_ready}, '
                f'dentro do mapa={self.dentro_mapa}; erro={self.erro_amcl}'
            )
            return
        self.get_logger().info(
            f'map: x={self.x:.3f} m, y={self.y:.3f} m, yaw={self.yaw:.3f} rad; '
            f'imagem (linha, coluna)={self.start}'
        )


def main(args=None):
    """Executa o wrapper: ros2 run robcomp_util amcl; args contém opções ROS opcionais."""
    executar(AMCLNode, args=args)


if __name__ == '__main__':
    main()
