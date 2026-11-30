# 4. Arquivos comentados e corrigidos na íntegra

## __init__.py

```python
# Para que serve: identificar a pasta robcomp_util como pacote Python importável.
# Exercício relacionado: Capítulo 2, Atividade 3 — Criando um Pacote.
# Referência: https://insper.github.io/robotica-computacional/modulos/02-intro-ros/atividades/3-creating-package/

"""Utilitários didáticos de ROS 2 para a disciplina Robótica Computacional.

Exemplo: ``from robcomp_util.odom import Odom`` importa a classe de odometria.
Este arquivo não inicia nós e não movimenta o robô ao importar o pacote.
"""
```

## af24b.py

```python
# Para que serve: preservar o esboço de fluxo encontrado no arquivo af24b.py.
# Exercício relacionado: não encontrado no site com correspondência confirmada.
# Fonte: https://insper.github.io/robotica-computacional/ (consulta geral, sem vínculo confirmado)
# Fonte do esboço: arquivo af24b.py do ZIP fornecido nesta conversa.
"""Anotação de estudo; este módulo não implementa um nó executável.

Ideia original identificada como Q1:
    seguir linha → encontrar bifurcação e ler ID → enviar mensagem ao Handler
    → aguardar resposta do Handler → voltar a andar.

Os nomes history e message abaixo vieram apenas como comentários. Não há no
arquivo definição .msg/.srv/.action, tipo ROS, tópico ou contrato do Handler.
[CORRIGIDO] O esboço permanece identificado como anotação: nenhuma interface,
resposta, condição de transição ou solução de prova foi inventada.

Para transformar o esboço em programa, é necessário obter o enunciado e as
interfaces correspondentes, definir como detectar bifurcações/IDs e tratar
ausência ou timeout da resposta. Esses comportamentos não estão implementados.
"""

# string history
# string message
```

## amcl.py

```python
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
```

## andar.py

```python
# Para que serve: avançar uma distância ESTIMADA por velocidade e tempo.
# Exercício relacionado: Capítulo 3, atividade 5 — Ação de andar.
"""Andar usa malha aberta: distancia = v * dt não é uma medição de odometria.

A distância física depende de atrasos, atrito e escorregamento. Para uma questão
que exige distância medida, a condição de término deve usar o tópico /odom.
"""

import math

from geometry_msgs.msg import Twist
from rclpy.node import Node

from robcomp_util.execucao import executar


class Andar(Node):
    """Ação local com estados andar -> stop -> done e API reset(distancia)."""

    def __init__(self):
        """Inicializa velocidade em m/s, tempo em segundos e distância em metros."""
        super().__init__('andar_node')
        self.timer = None
        self.robot_state = 'done'
        self.state_machine = {
            'andar': self.andar,
            'stop': self.stop,
            'done': self.done,
        }
        self.twist = Twist()
        self.v = 0.3  # m/s; deve ser finita e positiva para avanço.
        self.dt = 0.0  # [CORRIGIDO] Existe antes do primeiro callback do timer.
        self.threshold = 0.0  # Duração-alvo em segundos, apesar do nome original.
        self.distancia_alvo = 0.0
        self.tempo_inicial = None
        self.cmd_vel_pub = self.create_publisher(Twist, 'cmd_vel', 10)

    def reset(self, distancia):
        """Inicia avanço estimado de distancia metros; retorna None.

        Aceita distância finita >= 0 e self.v finita > 0. Valores inválidos
        geram ValueError; não há divisão por zero nem duração negativa.
        """
        distancia = float(distancia)
        velocidade = float(self.v)
        # [CORRIGIDO] Valida antes de calcular tempo = distancia / velocidade.
        if not math.isfinite(distancia) or distancia < 0:
            raise ValueError('distancia deve ser finita e maior ou igual a zero')
        if not math.isfinite(velocidade) or velocidade <= 0:
            raise ValueError('v deve ser finita e maior que zero')
        duracao = distancia / velocidade
        if not math.isfinite(duracao):
            raise ValueError('a duração calculada precisa ser finita')
        self.twist = Twist()
        self.v = velocidade
        self.distancia_alvo = distancia
        self.threshold = duracao
        self.dt = 0.0
        self.tempo_inicial = self.get_clock().now()
        self.robot_state = 'andar' if distancia > 0 else 'stop'
        if self.timer is None:
            self.timer = self.create_timer(0.1, self.control)

    def andar(self):
        """Atualiza dt; avança enquanto dt < duração-alvo, senão zera e para."""
        self.twist = Twist()
        if self.tempo_inicial is None:
            self.robot_state = 'stop'
            return
        self.dt = (self.get_clock().now() - self.tempo_inicial).nanoseconds / 1e9
        if (not math.isfinite(self.dt) or self.dt < 0
                or not math.isfinite(self.v) or self.v <= 0):
            # [CORRIGIDO] Relógio retrocedendo ou velocidade inválida: não avança.
            self.robot_state = 'stop'
            return
        if self.dt >= self.threshold:  # Igualdade também conclui a tarefa.
            self.robot_state = 'stop'
            return
        self.twist.linear.x = self.v

    def stop(self):
        """Finaliza uma vez, descartando o timer; chamadas repetidas são seguras."""
        self.twist = Twist()
        timer = self.timer
        self.timer = None
        if timer is not None:
            timer.cancel()
            self.destroy_timer(timer)
        self.robot_state = 'done'

    def done(self):
        """Mantém velocidade zero, sem reiniciar o avanço."""
        self.twist = Twist()

    def control(self):
        """Executa o estado e publica; somente aqui publica durante a ação normal."""
        self.twist = Twist()
        self.state_machine[self.robot_state]()
        self.cmd_vel_pub.publish(self.twist)


def main(args=None):
    """Demonstra 1 m estimado; o helper trata também a interrupção por Ctrl+C."""
    executar(Andar, iniciar=lambda no: no.reset(1.0), ate_done=True, args=args)


if __name__ == '__main__':
    main()
```

## base-2.py

```python
# Para que serve: compatibilidade com a segunda cópia do modelo BaseNode.
# Exercício relacionado: Capítulo 3, atividade 2 — Estrutura básica de um nó.
"""Use robcomp_util.base como fonte única do modelo de nó básico."""

# [CORRIGIDO] A cópia duplicada agora reutiliza a versão canônica, sem divergências.
# O hífen do nome deste arquivo impede um import Python convencional por ponto.
# Para novos códigos, escreva: from robcomp_util.base import BaseNode.
from robcomp_util.base import BaseNode, main

__all__ = ['BaseNode', 'main']


if __name__ == '__main__':
    main()
```

## base.py

```python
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
```

## base_action.py

```python
# Para que serve: modelo de tarefa local iniciada por reset() e finalizada em done.
# Exercício relacionado: Capítulo 3, atividade 2 — Estrutura básica de um nó de ação.
"""Ação local didática: não é um ActionServer do protocolo ROS 2.

O objetivo físico deve ser definido pelo enunciado. Este modelo, sem adaptação,
apenas publica zero e termina: não inventa um movimento para preencher o exemplo.
"""

from geometry_msgs.msg import Twist
from rclpy.node import Node

from robcomp_util.execucao import executar


class Acao(Node):
    """Estrutura reset -> acao -> stop -> done, sem requisito de movimento."""

    def __init__(self, node='acao_node'):
        """Cria o nó com nome configurável e publisher de velocidade."""
        super().__init__(node)
        self.timer = None
        self.twist = Twist()
        self.robot_state = 'done'  # A instância só começa depois de reset().
        self.state_machine = {
            'acao': self.acao,
            'stop': self.stop,
            'done': self.done,  # [CORRIGIDO] done não volta a cancelar o timer.
        }
        self.cmd_vel_pub = self.create_publisher(Twist, 'cmd_vel', 10)

    def reset(self):
        """Inicia a tarefa, zera comandos e cria o timer se necessário; retorna None."""
        self.twist = Twist()
        self.robot_state = 'acao'
        if self.timer is None:
            self.timer = self.create_timer(0.25, self.control)

    def acao(self):
        """Placeholder sem movimento: substitua pelo passo exigido pela questão.

        Defina aqui o critério de término e os comandos da tarefa real. O modelo
        sem adaptação termina em dois ciclos, sempre com velocidade zero.
        """
        # [CORRIGIDO] O pass original deixava a tarefa rodar para sempre.
        self.twist = Twist()
        self.robot_state = 'stop'

    def stop(self):
        """Interrompe o timer uma vez e sinaliza o fim; pode ser chamada novamente."""
        self.twist = Twist()
        timer = self.timer
        self.timer = None
        if timer is not None:  # [CORRIGIDO] Evita None.cancel() no término repetido.
            timer.cancel()
            self.destroy_timer(timer)  # Um próximo reset criará outro timer.
        self.robot_state = 'done'

    def done(self):
        """Estado final idempotente: zera o comando, sem reiniciar nem cancelar."""
        self.twist = Twist()

    def control(self):
        """Executa um estado e publica; único publisher durante a tarefa normal."""
        self.twist = Twist()  # Não herda uma velocidade do ciclo anterior.
        self.state_machine[self.robot_state]()
        self.cmd_vel_pub.publish(self.twist)


def main(args=None):
    """Executa apenas o placeholder; o helper também cuida da saída por sinais."""
    executar(Acao, iniciar=lambda no: no.reset(), ate_done=True, args=args)


if __name__ == '__main__':
    main()
```

## base_control-2.py

```python
# Para que serve: preservar o arquivo antigo e encaminhar ao controle de nó único.
# Exercício relacionado: Capítulo 3, atividade 2 - Estrutura Básica de um Nó.
# [CORRIGIDO] Hífen não funciona no import usual. Use base_control_2 na sua prova.
# A implementação comentada está em base_control_2.py; não confundir com
# base_control.py, que gerencia uma ação auxiliar.
"""Compatibilidade com o nome original; prefira o módulo sem hífen."""
from robcomp_util.base_control_2 import BaseControlNode, main

if __name__ == '__main__':
    main()
```

## base_control.py

```python
# Para que serve: gerenciar um nó de ação local, aguardando seu término.
# Exercício relacionado: Capítulo 3, atividade 2 — Nó cliente da ação.
"""Cliente do modelo Acao; a tarefa de Acao deve ser adaptada ao enunciado."""

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node

# [CORRIGIDO] O pacote instalado é robcomp_util, não RobComp.
from robcomp_util.base_action import Acao
from robcomp_util.execucao import executar


class BaseControlNode(Node):
    """Gerenciador: chama reset uma vez e processa os callbacks do nó auxiliar."""

    def __init__(self):
        """Cria o gerenciador e a ação; só um deles publica em cada etapa."""
        super().__init__('base_control_node')
        self.acao_node = Acao()
        self.acao_iniciada = False  # [CORRIGIDO] done sozinho não distingue início/fim.
        self.robot_state = 'acao'
        self.state_machine = {'acao': self.acao, 'done': self.done}
        self.estados_clientes = ['acao']
        self.twist = Twist()
        self.cmd_vel_pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.timer = self.create_timer(0.1, self.control)

    def processa_acao(self):
        """Processa até dez callbacks prontos, sem esperar mensagens; retorna None."""
        # [CORRIGIDO] Esperar sem timeout dentro do timer bloqueava o gerenciador.
        for _ in range(10):
            rclpy.spin_once(self.acao_node, timeout_sec=0.0)

    def acao(self):
        """Inicia a ação uma vez e avança para done quando o nó filho termina."""
        if not self.acao_iniciada:
            self.processa_acao()
            self.acao_node.reset()
            self.acao_iniciada = True
        self.processa_acao()
        if self.acao_node.robot_state == 'done':
            self.acao_node.control()  # done é idempotente e publica zero.
            self.robot_state = 'done'
            # Não zere a flag aqui: uma chamada extra não deve reiniciar a ação.

    def done(self):
        """Mantém o comando do gerenciador zerado depois do fim da ação."""
        self.twist = Twist()

    def control(self):
        """Despacha o estado; não disputa velocidade com a ação corrente."""
        estado_no_inicio = self.robot_state
        self.state_machine[estado_no_inicio]()
        # [CORRIGIDO] Também evita publicação do pai no ciclo de término do filho.
        if estado_no_inicio not in self.estados_clientes:
            self.cmd_vel_pub.publish(self.twist)


def main(args=None):
    """Executa o gerenciador até done e destrói também acao_node ao encerrar."""
    executar(BaseControlNode, ate_done=True, args=args)


if __name__ == '__main__':
    main()
```

## base_control_2.py

```python
# [ADICIONADO] Nome com underscore para permitir import Python convencional.
# Para que serve: modelo de controle em um único nó, sem ação auxiliar.
# Exercício relacionado: Capítulo 3, atividade 2 — Estrutura básica de um nó.
"""Variante distinta de base_control.py: aqui os estados pertencem ao próprio nó.

O arquivo original tinha hífen no nome; não o importe por sintaxe de módulo com ponto.
Para reaproveitá-lo em um pacote, copie o modelo para um nome válido e adapte-o.
"""

from geometry_msgs.msg import Twist
from rclpy.node import Node

from robcomp_util.execucao import executar


class BaseControlNode(Node):
    """Controlador de nó único que, sem adaptação, só publica parada."""

    def __init__(self):
        """Inicializa estados e publisher antes de criar o timer de 0,25 s."""
        super().__init__('base_control_node')
        self.robot_state = 'stop'
        self.state_machine = {'stop': self.stop}
        self.twist = Twist()
        self.cmd_vel_pub = self.create_publisher(Twist, 'cmd_vel', 10)
        # [CORRIGIDO] O timer fica por último; os atributos já existem ao disparar.
        self.timer = self.create_timer(0.25, self.control)

    def stop(self):
        """Estado permanente de parada; retorna None e não inicia outro nó."""
        self.twist = Twist()

    def control(self):
        """Zera, executa o estado atual e publica o comando de um único nó."""
        self.twist = Twist()
        self.state_machine[self.robot_state]()
        self.cmd_vel_pub.publish(self.twist)


def main(args=None):
    """Mantém o controlador ativo até interrupção, com limpeza pelo helper."""
    executar(BaseControlNode, args=args)


if __name__ == '__main__':
    main()
```

## controle_andar.py

```python
# Para que serve: iniciar Andar uma vez e acompanhar sua distância estimada.
# Exercício relacionado: Capítulo 3, atividade 5 — Cliente da ação de andar.
"""A distância exibida é v * dt; não é posição medida pelo tópico /odom."""

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node

from robcomp_util.andar import Andar
from robcomp_util.execucao import executar


class ControleAndar(Node):
    """Gerenciador que delega movimento ao nó andar_node e espera por done."""

    def __init__(self):
        """Cria o filho e a flag de início antes de ativar o timer."""
        super().__init__('controle_andar_node')
        self.andar_node = Andar()
        self.acao_iniciada = False
        self.robot_state = 'andar'
        self.state_machine = {'andar': self.andar, 'done': self.done}
        self.estados_clientes = ['andar']
        self.twist = Twist()
        self.dist = 0.0
        self.cmd_vel_pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.timer = self.create_timer(0.1, self.control)

    def processa_acao(self):
        """Processa até dez callbacks do filho sem bloquear o timer do pai."""
        for _ in range(10):
            rclpy.spin_once(self.andar_node, timeout_sec=0.0)

    def andar(self):
        """Chama reset(1.0) uma única vez e detecta o término por robot_state."""
        # [CORRIGIDO] Uma flag evita confundir o done inicial com término/reinício.
        if not self.acao_iniciada:
            self.processa_acao()
            self.andar_node.reset(distancia=1.0)
            self.acao_iniciada = True
        self.processa_acao()
        # dt é inicializado em Andar; este cálculo é só uma estimativa em malha aberta.
        self.dist = self.andar_node.v * self.andar_node.dt
        self.get_logger().info(f'Distância estimada: {self.dist:.3f} m')
        if self.andar_node.robot_state == 'done':
            self.andar_node.control()  # Reforça zero; não reinicia nem recancela.
            self.robot_state = 'done'

    def done(self):
        """Mantém comando próprio zerado quando a tarefa do filho terminou."""
        self.twist = Twist()

    def control(self):
        """Publica pelo pai apenas em estados que não delegam movimento."""
        estado_no_inicio = self.robot_state
        self.state_machine[estado_no_inicio]()
        if estado_no_inicio not in self.estados_clientes:
            self.cmd_vel_pub.publish(self.twist)


def main(args=None):
    """Executa até done; o helper também cancela e destrói andar_node ao sair."""
    executar(ControleAndar, ate_done=True, args=args)


if __name__ == '__main__':
    main()
```

## execucao.py

```python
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
```

## garra.py

```python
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
```

## goto.py

```python
# Para que serve: orientar e deslocar o robô até um ponto no referencial odom.
# Exercício relacionado: Capítulo 8, atividade 1 — GoTo.
"""Controle proporcional local, sem planejamento de caminho nem desvio de obstáculos.

A API é reset(Point). O alvo deve usar o mesmo referencial de x, y e yaw de /odom.
Uma posição de mapa não pode ser usada diretamente sem transformar coordenadas.
"""

import math
import time

from geometry_msgs.msg import Point, Twist
from rclpy.node import Node

from robcomp_util.execucao import executar
from robcomp_util.odom import Odom


class GoTo(Node, Odom):
    """Ação center -> goto -> stop -> done; aguarda odometria válida e recente."""

    def __init__(self, node='goto_node'):
        """Cria o nó e o mixin Odom, sem esperar dados dentro do construtor."""
        Node.__init__(self, node)
        Odom.__init__(self)
        self.timer = None
        self.robot_state = 'done'
        self.state_machine = {
            'center': self.center,
            'goto': self.goto,
            'stop': self.stop,
            'done': self.done,  # [CORRIGIDO] Estado final não recancela o timer.
        }
        self.threshold_angle = math.radians(1.0)
        self.threshold_distance = 0.1  # m.
        self.kp_ang = 0.5  # Ganho angular; erro em radianos.
        self.kp_lin = 0.5  # Ganho linear; distância em metros.
        self.vel_max = 0.2  # m/s.
        self.min_abs_ang_vel = 0.02  # rad/s extras para vencer zona morta no giro.
        # [CORRIGIDO] Limites didáticos adicionados; calibre conforme a base real.
        self.max_ang_vel = 0.6  # rad/s: saturação angular em center e goto.
        self.threshold_recenter = math.radians(30.0)  # Erro grande: volta a girar parado.
        self.timeout_odom = 1.0  # s desde a última recepção local de odometria.
        self.twist = Twist()
        self.point = None
        self.erro = None
        self.d = None
        self._aviso_odom = False
        self.cmd_vel_pub = self.create_publisher(Twist, 'cmd_vel', 10)

    def reset(self, point):
        """Define alvo Point finito e inicia em center; retorna None.

        Copia o alvo para que alterações externas no Point não mudem a tarefa.
        O timer pode começar sem sensor: control publica zero enquanto espera.
        """
        x, y, z = float(point.x), float(point.y), float(point.z)
        if not all(math.isfinite(valor) for valor in (x, y, z)):
            raise ValueError('as coordenadas do Point precisam ser finitas')
        self.point = Point(x=x, y=y, z=z)
        self.twist = Twist()
        self.erro = None
        self.d = None
        self._aviso_odom = False
        self.robot_state = 'center'
        if self.timer is None:
            self.timer = self.create_timer(0.1, self.control)

    def odometria_disponivel(self):
        """Retorna bool: pose recebida, finita e com idade local de no máximo 1 s."""
        if not self.odom_ready or self.ultima_odom is None:
            return False
        if any(valor is None for valor in (self.x, self.y, self.yaw)):
            return False
        idade = time.monotonic() - self.ultima_odom
        return (0.0 <= idade <= self.timeout_odom
                and all(math.isfinite(valor) for valor in (self.x, self.y, self.yaw)))

    def ajuste_angulo(self, angulo):
        """Recebe radianos e retorna o ângulo equivalente em [-pi, pi]."""
        return math.atan2(math.sin(angulo), math.cos(angulo))

    def get_angular_error(self):
        """Atualiza erro angular (rad) e distância (m); retorna (erro, d) ou None.

        theta = atan2(y_alvo-y, x_alvo-x); erro = wrap(theta-yaw).
        Dentro da tolerância de chegada, a direção deixa de importar: erro=0.
        """
        if self.point is None or not self.odometria_disponivel():
            self.erro = self.d = None
            return None
        dx = self.point.x - self.x
        dy = self.point.y - self.y
        self.d = math.hypot(dx, dy)
        # [CORRIGIDO] Alvo já atingido não exige um giro baseado em atan2(0, 0).
        self.erro = (0.0 if self.d <= self.threshold_distance
                     else self.ajuste_angulo(math.atan2(dy, dx) - self.yaw))
        return self.erro, self.d

    def velocidade_angular(self, compensar=False):
        """Retorna rad/s saturados; opcionalmente soma a compensação de zona morta."""
        velocidade = self.kp_ang * self.erro
        if compensar and self.erro != 0.0:
            # [CORRIGIDO] copysign substitui abs(w)/w, que dividia por zero.
            velocidade += math.copysign(self.min_abs_ang_vel, self.erro)
        return max(-self.max_ang_vel, min(self.max_ang_vel, velocidade))

    def center(self):
        """Gira parado até alinhar; se já chegou, vai direto para stop."""
        self.twist = Twist()
        if self.d is None or self.erro is None:
            return
        if self.d <= self.threshold_distance:
            self.robot_state = 'stop'
        elif abs(self.erro) <= self.threshold_angle:
            self.robot_state = 'goto'
        else:
            self.twist.angular.z = self.velocidade_angular(compensar=True)

    def goto(self):
        """Avança com P linear/angular; grande desvio exige novo alinhamento parado."""
        self.twist = Twist()
        if self.d is None or self.erro is None:
            return
        if self.d <= self.threshold_distance:
            self.robot_state = 'stop'
            return
        if abs(self.erro) > self.threshold_recenter:
            # [CORRIGIDO] Não avança apontando para longe do alvo.
            self.robot_state = 'center'
            return
        self.twist.angular.z = self.velocidade_angular()
        self.twist.linear.x = min(self.kp_lin * self.d, self.vel_max)

    def stop(self):
        """Zera, cancela o timer se existir e sinaliza done; é idempotente."""
        self.twist = Twist()
        timer = self.timer
        self.timer = None
        if timer is not None:
            timer.cancel()
            self.destroy_timer(timer)
        self.robot_state = 'done'

    def done(self):
        """Mantém zero, sem precisar de sensor nem cancelar novamente."""
        self.twist = Twist()

    def control(self):
        """Valida odometria, atualiza erro, executa o estado e publica o comando."""
        self.twist = Twist()
        if self.robot_state in ('center', 'goto'):
            # [CORRIGIDO] None ou pose antiga nunca geram comando de avanço.
            if self.get_angular_error() is None:
                if not self._aviso_odom:
                    self.get_logger().warning('Aguardando odometria válida e recente; velocidade zero.')
                    self._aviso_odom = True
                self.robot_state = 'center'
                self.cmd_vel_pub.publish(self.twist)
                return
            self._aviso_odom = False
        self.state_machine[self.robot_state]()
        self.cmd_vel_pub.publish(self.twist)


def main(args=None):
    """Demonstra o alvo efetivo do original: Point(0, 1.2, 0), em odom."""
    # [CORRIGIDO] Foi removido o primeiro Point, sobrescrito antes de ser usado.
    executar(GoTo, iniciar=lambda no: no.reset(Point(x=0.0, y=1.2, z=0.0)),
             ate_done=True, args=args)


if __name__ == '__main__':
    main()
```

## gotocliente.py

```python
# Para que serve: gerenciar GoTo para um único destino Point(0, 1.2, 0).
# Exercício relacionado: Não encontrado no site; cliente de GoTo (Cap. 8, atividade 1).
"""O nome histórico Quadrado foi preservado, mas o código NÃO desenha um quadrado.

O exemplo contém apenas um destino no referencial odom. Quatro lados/destinos
exigiriam uma sequência adicional, que não foi inventada nesta revisão.
"""

import rclpy
from geometry_msgs.msg import Point, Twist
from rclpy.node import Node

from robcomp_util.execucao import executar
from robcomp_util.goto import GoTo


class Quadrado(Node):
    """Cliente de uma tarefa GoTo; nome original mantido por compatibilidade."""

    def __init__(self):
        """Cria o nó auxiliar e uma flag explícita de início da ação."""
        super().__init__('quadrado_node')
        self.goto_node = GoTo()
        self.acao_iniciada = False
        self.robot_state = 'client_goto'
        self.state_machine = {'client_goto': self.goto, 'done': self.done}
        self.estados_clientes = ['client_goto']
        self.twist = Twist()
        self.cmd_vel_pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.timer = self.create_timer(0.1, self.control)

    def processa_acao(self):
        """Processa até dez callbacks prontos do filho, sem espera bloqueante."""
        for _ in range(10):
            rclpy.spin_once(self.goto_node, timeout_sec=0.0)

    def goto(self):
        """Inicia GoTo uma vez e espera o estado done, sem reiniciar após terminar."""
        # [CORRIGIDO] timer=None também ocorre após o fim; não serve como flag de início.
        if not self.acao_iniciada:
            self.processa_acao()
            self.goto_node.reset(Point(x=0.0, y=1.2, z=0.0))
            self.acao_iniciada = True
        self.processa_acao()
        if self.goto_node.robot_state == 'done':
            self.goto_node.control()  # Estado final seguro: publica zero.
            self.robot_state = 'done'

    def done(self):
        """Mantém o comando do gerenciador zerado quando o filho terminou."""
        self.twist = Twist()

    def control(self):
        """Delega ao filho; só publica pelo pai em estados não clientes."""
        estado_no_inicio = self.robot_state
        self.state_machine[estado_no_inicio]()
        if estado_no_inicio not in self.estados_clientes:
            self.cmd_vel_pub.publish(self.twist)


def main(args=None):
    """Executa até done; o helper também encerra e destrói goto_node."""
    executar(Quadrado, ate_done=True, args=args)


if __name__ == '__main__':
    main()
```

## image_subscriber.py

```python
# Para que serve: receber imagens ROS, converter para OpenCV e controlar a exibição.
# Exercício relacionado: capítulo 6, atividade 1 — Visão na ROS 2 (base de visão).
# Fonte: https://insper.github.io/robotica-computacional/modulos/06-visao-p3/atividades/1-image_subscriber/
"""Base de visão: Image ou CompressedImage, com conversão compatível.

Parâmetros de inicialização: comprimida (bool, False), mostrar (bool, True) e
topico_imagem (string). O tópico padrão depende de comprimida. Mudar esses
parâmetros depois de iniciar não recria a assinatura; reinicie o nó.
Exemplo sem ambiente gráfico: --ros-args -p mostrar:=false
"""

import cv2
from cv_bridge import CvBridge, CvBridgeError
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage, Image
from std_msgs.msg import String

from robcomp_util.execucao import executar


class ImageNode(Node):
    """Mantém o nome image_tool_node e os tópicos usados na base original."""

    def __init__(self):
        """Configura o transporte antes de criar a assinatura correspondente."""
        super().__init__('image_tool_node')
        self.runnable = True  # Atributo original: permite pausar o processamento.
        self.bridge = CvBridge()
        self.cv_image = None  # ndarray BGR mais recente, quando houver frame válido.

        # [CORRIGIDO] Tipo, tópico e conversão são escolhidos como um conjunto.
        self.comprimida = self.declare_parameter('comprimida', False).value
        self.mostrar = self.declare_parameter('mostrar', True).value
        padrao = ('/camera/image_raw/compressed' if self.comprimida
                  else '/camera/image_raw')
        topico = self.declare_parameter('topico_imagem', padrao).value
        tipo = CompressedImage if self.comprimida else Image
        qos_sensor = QoSProfile(
            depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.image_sub = self.create_subscription(
            tipo, topico, self.image_callback, qos_sensor)
        self.flag_sub = self.create_subscription(
            String, '/vision/image_flag', self.flag_callback, qos_sensor)
        # BEST_EFFORT recebe de publishers BEST_EFFORT ou RELIABLE; confira outras
        # políticas de QoS no sistema ativo se houver falha de comunicação.

    def flag_callback(self, msg: String):
        """Interpreta a flag sem usar bool('false'), que daria True.

        Parâmetro msg: String com true/false ou 1/0, sem diferenciar maiúsculas.
        Retorno: None. Texto desconhecido gera aviso e mantém o estado anterior.
        """
        # [CORRIGIDO] Converte o conteúdo, não a verdade de uma string não vazia.
        valor = msg.data.strip().lower()
        if valor in ('true', '1'):
            self.runnable = True
        elif valor in ('false', '0'):
            self.runnable = False
            self.fechar_janelas()  # Frame antigo não deve parecer imagem ao vivo.
        else:
            self.get_logger().warning(
                f'Flag desconhecida: {msg.data!r}. Use true/false ou 1/0.')

    def image_callback(self, msg):
        """Converte Image/CompressedImage e mostra o frame quando habilitado.

        Parâmetro msg: deve ter o tipo escolhido no construtor.
        Retorno: None. A imagem válida fica em self.cv_image como ndarray BGR.
        O callback retorna rapidamente; não há loop de captura de webcam.
        """
        if not self.runnable:
            return  # Não repete mensagens de pausa a cada frame.
        try:
            if self.comprimida:
                cv_image = self.bridge.compressed_imgmsg_to_cv2(msg, 'bgr8')
            else:
                cv_image = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        except (CvBridgeError, cv2.error) as erro:
            # [CORRIGIDO] Codificação inválida não encerra o nó.
            self.get_logger().warning(f'Não foi possível converter a imagem: {erro}')
            return
        if cv_image is None or cv_image.size == 0:
            self.get_logger().warning('Imagem convertida vazia; frame ignorado.')
            return
        self.cv_image = cv_image

        # Acrescente aqui o processamento; nenhuma segmentação foi inventada.
        # O bridge entregou BGR: converta para HSV antes de usar máscara HSV.
        # Este arquivo não publica /vision/erro_linha.
        if not self.mostrar:
            return
        try:
            cv2.imshow('Image', cv_image)
            tecla = cv2.waitKey(1) & 0xFF  # Atende eventos da janela sem bloquear.
            if tecla == ord('q'):
                self.mostrar = False
                self.fechar_janelas()
        except cv2.error as erro:
            # [CORRIGIDO] Falha de HighGUI desabilita apenas a apresentação.
            # Sem display, use mostrar:=false já na inicialização.
            self.mostrar = False
            self.get_logger().warning(f'Visualização desativada: {erro}')
            self.fechar_janelas()

    def fechar_janelas(self):
        """Fecha janelas e retorna None; pode ser chamada mais de uma vez.

        O executor compartilhado chama esta limpeza antes de destruir o nó.
        Também aceita um OpenCV sem suporte a HighGUI.
        """
        try:
            cv2.destroyAllWindows()
        except cv2.error:
            pass  # [CORRIGIDO] Builds headless podem não implementar HighGUI.


def main(args=None):
    """Delega init/spin e a limpeza fechar_janelas ao executor compartilhado."""
    executar(ImageNode, args=args)


if __name__ == '__main__':
    main()
```

## laser.py

```python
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
```

## odom.py

```python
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
```

## pega_creeper.py

```python
# Para que serve: procurar creeper por cor/ID, alinhar, aproximar e comandar a garra.
# Exercício relacionado: Não encontrado no site; integra visão/AprilTag e
# controle da garra (Capítulo 7, atividade 3, referência relacionada).
# Referência relacionada, não enunciado desta coleta:
# https://insper.github.io/robotica-computacional/modulos/07-controle/atividades/3-garra/
"""Coleta por estados, preservando os nomes dos auxiliares originais.

Exemplo: ros2 run robcomp_util pega_creeper --ros-args -p cor:=green -p id:=150
Aceita também verde/azul/vermelho. Parâmetros são lidos ao iniciar.
Premissas: detector externo publica TaginfoArray em /tag_list (id, center);
câmera compressed/laser ativos; HSV/áreas/garra calibrados para o robô.
O retorno frontal pode ser de parede: não é identificação da distância do alvo.
Sem retorno frontal válido o robô espera parado: infinito não significa livre.
"""

import math
import time

import cv2
import numpy as np
from cv_bridge import CvBridge, CvBridgeError
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from robcomp_interfaces.msg import TaginfoArray
from sensor_msgs.msg import CompressedImage

# [CORRIGIDO] entregavel_p.auxiliar.garra não existia neste pacote.
from robcomp_util.garra import Garra
from robcomp_util.laser import Laser


class PegaCreeper(Node, Laser, Garra):
    """Procura→aproximação→preparo→avanço curto→pega→done, em um único timer."""

    def __init__(self, node='pega_creeper_node'):
        Node.__init__(self, node)
        Laser.__init__(self)
        Garra.__init__(self)
        # [CORRIGIDO] Sem input() bloqueante. Alvo não configurado termina parado,
        # evitando escolher arbitrariamente uma cor/ID para movimentar o robô.
        cor = str(self.declare_parameter('cor', '').value).strip().lower()
        self.cor_escolhido = {
            'verde': 'green', 'azul': 'blue', 'vermelho': 'red',
        }.get(cor, cor)
        self.id_escolhido = int(self.declare_parameter('id', -1).value)

        # Valores didáticos/calibráveis. Unidades são parte da especificação.
        self.kp = 0.20                # rad/s por unidade de erro normalizado.
        self.max_angular = 0.30       # Saturação angular [rad/s].
        self.margem = 10              # Tolerância no centro da imagem [px].
        self.area_minima = 7000       # Área mínima do contorno [px²].
        self.velocidade = 0.05        # Avanço final [m/s], API original.
        self.vel_aproximacao = 0.10   # Aproximação inicial [m/s].
        self.distancia_segura = 0.25  # Para antes do preparo da garra [m].
        self.arm_distance = 0.10      # Margem frontal nominal do encaixe [m].
        self.tolerancia_distancia_final = 0.02  # Aceitação da manobra [m]; calibrar.
        self.max_idade = 0.75         # Idade máxima da recepção local [s].
        self.max_diferenca_sensores = 0.30  # Câmera/tags próximas no tempo [s].
        self.limite_associacao = 0.15  # Separação horizontal máxima/largura.

        self.frame = None
        self.last_tags = []
        self.ultima_imagem = None
        self.ultima_tag = None
        self.erro_norm = None
        self.finaliza_started = False
        self.garra_prepara = False
        self._preparo_etapa = None
        self._pega_etapa = None
        self._prazo_garra_ns = None
        self._avance_planejado = 0.0
        self._distancia_final_esperada = None
        self.threshold = 0.0
        self.tempo_inicial = None
        self.twist = Twist()
        self.resultado = None
        self.sequencia_concluida = False
        self.captura_confirmada = None  # Esta API não tem sensor de objeto preso.
        self.bridge = CvBridge()
        self.kernel = cv2.getStructuringElement(cv2.MORPH_RECT, (5, 5))

        # [CORRIGIDO] Uma máscara única serve à procura E à aproximação.
        # Vermelho ocupa as duas pontas do H OpenCV (0..179). Faixas iniciais:
        # ainda precisam de calibração local; verde/azul não se sobrepõem aqui.
        self.faixas_hsv = {
            'green': [((35, 50, 50), (94, 255, 255))],
            'blue': [((95, 120, 120), (135, 255, 255))],
            'red': [((0, 144, 121), (10, 255, 255)),
                    ((170, 144, 121), (179, 255, 255))],
        }
        self.state_machine = {
            'procura': self.procura, 'aproximar': self.aproximar,
            'finaliza': self.finaliza, 'andar': self.andar,
            'pega': self.pega, 'stop': self.stop, 'done': self.done,
        }
        self.robot_state = 'procura'
        if self.cor_escolhido not in self.faixas_hsv or self.id_escolhido < 0:
            self.robot_state = 'done'
            self.resultado = 'alvo_nao_configurado'
            self.get_logger().error('Defina -p cor:=green|blue|red e -p id:=ID.')

        self.cmd_vel_pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.image_sub = self.create_subscription(
            CompressedImage, '/camera/image_raw/compressed', self.image_callback,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.tag_sub = self.create_subscription(
            TaginfoArray, '/tag_list', self.tag_callback,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
        # [CORRIGIDO] São dois nomes para o MESMO timer, não dois timers.
        # stop precisa continuar recebendo ciclos para chegar ao estado pega.
        self.ctrl_timer = self.create_timer(0.1, self.control)
        self.timer = self.ctrl_timer

    def image_callback(self, msg):
        """Converte CompressedImage em BGR; falha invalida o quadro anterior."""
        try:
            frame = self.bridge.compressed_imgmsg_to_cv2(msg, 'bgr8')
            if frame is None or frame.size == 0:
                raise ValueError('Imagem vazia.')
            self.frame = frame
            self.ultima_imagem = time.monotonic()
        except (CvBridgeError, cv2.error, ValueError, TypeError) as erro:
            self.frame = None
            self.ultima_imagem = None
            self.get_logger().error(f'Erro ao converter a imagem: {erro}')

    def tag_callback(self, msg):
        """Guarda tags, inclusive lista vazia: vazia significa alvo ausente."""
        self.last_tags = list(msg.tags)
        self.ultima_tag = time.monotonic()

    def _recente(self, instante):
        """True se o instante de recepção monotônico existe e ainda é recente."""
        return (instante is not None
                and 0.0 <= time.monotonic() - instante <= self.max_idade)

    def _visao_recente(self):
        """Exige imagem/tags recentes e próximas na recepção local.

        Isto reduz associação entre frames diferentes, mas não substitui
        sincronização por timestamps nem calibração do detector/câmera.
        """
        return (self.frame is not None and self._recente(self.ultima_imagem)
                and self._recente(self.ultima_tag)
                and abs(self.ultima_imagem - self.ultima_tag)
                <= self.max_diferenca_sensores)

    def filtrar_laser(self):
        """Retorna menor retorno frontal válido/recente [m], ou None.

        Laser revisado usa angle_min/angle_increment e range_min/range_max.
        [CORRIGIDO] Também exige frescor; vazio/atrasado/só inf => não avançar.
        """
        if (not getattr(self, 'scan_ready', False)
                or not getattr(self, 'front_valid', False)
                or not self._recente(getattr(self, 'ultima_leitura', None))):
            return None
        valores = [float(r) for r in self.front
                   if r is not None and math.isfinite(r) and r > 0.0]
        return min(valores) if valores else None

    def calcular_centros(self, mask):
        """Máscara binária → [(cx, cy)] dos contornos grandes.

        Momentos: área=m00, cx=m10/m00, cy=m01/m00. Área mínima evita divisão
        por zero. RETR_EXTERNAL não interpreta buracos como novos objetos.
        """
        contornos, _ = cv2.findContours(
            mask.copy(), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        centros = []
        for contorno in contornos:
            momentos = cv2.moments(contorno)
            if momentos['m00'] < self.area_minima:
                continue
            centros.append((int(momentos['m10'] / momentos['m00']),
                            int(momentos['m01'] / momentos['m00'])))
        return centros

    def segmentar_cores(self, bgr):
        """Devolve dicionários color/center, preservando a API original.

        BGR→HSV; OR das faixas; abertura retira ruído pequeno e fechamento
        preenche falhas pequenas. Segmentar cor não confirma forma de creeper.
        """
        hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
        encontrados = []
        for cor, faixas in self.faixas_hsv.items():
            mask = np.zeros(hsv.shape[:2], dtype=np.uint8)
            for minimo, maximo in faixas:
                parte = cv2.inRange(hsv, np.array(minimo), np.array(maximo))
                mask = cv2.bitwise_or(mask, parte)
            mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, self.kernel)
            mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, self.kernel)
            for centro in self.calcular_centros(mask):
                encontrados.append({'color': cor, 'center': centro})
        return encontrados

    def creeper_mais_proximo(self, centros_creepers, tags):
        """Associa cada tag ao centro de cor mais próximo na coluna da imagem.

        Retorno mantém id/tag_center/color/center. 'Mais próximo' aqui significa
        |x_tag-x_mancha| em pixels, não distância física ao robô.
        [CORRIGIDO] Rejeita pares horizontalmente distantes; alvos alinhados
        ainda podem se confundir. Usa só os campos de mensagem já existentes.
        """
        largura = self.frame.shape[1] if self.frame is not None else 0
        limite = self.limite_associacao * largura
        associados = []
        for tag in tags:
            x_tag, y_tag = float(tag.center.x), float(tag.center.y)
            if not math.isfinite(x_tag) or not math.isfinite(y_tag):
                continue
            if not centros_creepers:
                continue
            centro = min(centros_creepers,
                         key=lambda c: abs(x_tag - c['center'][0]))
            if abs(x_tag - centro['center'][0]) > limite:
                continue
            associados.append({
                'id': tag.id, 'tag_center': (x_tag, y_tag),
                'color': centro['color'], 'center': centro['center'],
            })
        return associados

    def _alvo_atual(self):
        """Retorna associação da cor E ID escolhidos, ou None se não há alvo."""
        if not self._visao_recente():
            return None
        centros = self.segmentar_cores(self.frame)
        for alvo in self.creeper_mais_proximo(centros, self.last_tags):
            if (alvo['color'] == self.cor_escolhido
                    and int(alvo['id']) == self.id_escolhido):
                return alvo
        return None

    def centraliza_no_creeper(self, tags_com_creepers, img):
        """Atualiza Twist para centralizar; retorna alvo selecionado ou None.

        erro_norm=(cx-W/2)/(W/2); direita => erro positivo => omega negativo.
        [CORRIGIDO] P saturado e zero explícito se não houver o alvo escolhido.
        """
        self.twist = Twist()
        self.erro_norm = None
        for alvo in tags_com_creepers:
            if (alvo['color'] != self.cor_escolhido
                    or int(alvo['id']) != self.id_escolhido):
                continue
            meio = img.shape[1] / 2.0
            erro = alvo['center'][0] - meio
            self.erro_norm = erro / meio
            if abs(erro) > self.margem:
                self.twist.angular.z = float(np.clip(
                    -self.kp * self.erro_norm,
                    -self.max_angular, self.max_angular))
            return alvo
        return None

    def procura(self):
        """Gira só com sensores válidos; alvo centralizado leva a aproximar."""
        self.twist = Twist()
        if not self._visao_recente() or self.filtrar_laser() is None:
            return  # [CORRIGIDO] Não gira às cegas sem imagem/scan válidos.
        alvo = self._alvo_atual()
        if alvo is None:
            self.twist.angular.z = 0.20
            return
        self.centraliza_no_creeper([alvo], self.frame)
        erro_px = alvo['center'][0] - self.frame.shape[1] / 2.0
        if abs(erro_px) <= self.margem:
            self.robot_state = 'aproximar'

    def aproximar(self):
        """Avança com P só enquanto vê o ID/cor pedidos e há laser válido."""
        self.twist = Twist()
        distancia = self.filtrar_laser()
        if distancia is None or not self._visao_recente():
            return  # [CORRIGIDO] Zero se sensor some ou fica velho.
        alvo = self._alvo_atual()
        if alvo is None:
            self.robot_state = 'procura'
            return  # Ausência não vira erro artificialmente igual a zero.
        self.centraliza_no_creeper([alvo], self.frame)
        if distancia <= self.distancia_segura:
            self.twist = Twist()
            self.robot_state = 'finaliza'
            return
        erro_px = alvo['center'][0] - self.frame.shape[1] / 2.0
        if abs(erro_px) <= self.margem:
            self.twist.linear.x = self.vel_aproximacao
        # Fora da margem, gira parado em vez de avançar desalinhado.

    def _comandar_garra(self, comando):
        """Publica zero e comanda servo sem sleep; agenda um prazo no relógio ROS."""
        self.twist = Twist()
        self.cmd_vel_pub.publish(self.twist)
        # [CORRIGIDO] Zero sai ANTES de comandar a garra, não só no fim do ciclo.
        atraso = self.controla_garra(comando, aguardar=False)
        self._prazo_garra_ns = (
            self.get_clock().now().nanoseconds + int(atraso * 1e9))

    def _garra_assentou(self):
        """Prazo nominal vencido não é feedback real de posição do servo."""
        return (self._prazo_garra_ns is not None
                and self.get_clock().now().nanoseconds >= self._prazo_garra_ns)

    def _abortar(self, motivo):
        """Termina sem novo movimento; não declara captura física como sucesso."""
        self.twist = Twist()
        self.resultado = 'interrompida: ' + motivo
        self.robot_state = 'done'
        self.get_logger().warning(self.resultado)

    def finaliza(self):
        """Sequencia mid→espera→open→espera→avanço sem bloquear callbacks."""
        self.twist = Twist()
        if not self.finaliza_started:
            distancia = self.filtrar_laser()
            if distancia is None or self._alvo_atual() is None:
                self._abortar('alvo ou laser indisponível antes de preparar')
                return
            self.finaliza_started = True
            # Mesma conta original: até 5 cm, preservando 10 cm frontais.
            # Não mede deslocamento nem a geometria física do braço.
            self._distancia_final_esperada = max(
                distancia - 0.05, self.arm_distance)
            self._avance_planejado = min(
                0.05, max(0.0, distancia - self._distancia_final_esperada))
            self._preparo_etapa = 'mid'
            self._comandar_garra('mid')
        elif self._garra_assentou():
            if self._preparo_etapa == 'mid':
                self._preparo_etapa = 'open'
                self._comandar_garra('open')
            elif self._preparo_etapa == 'open':
                self.garra_prepara = True
                if self.filtrar_laser() is None or self._alvo_atual() is None:
                    self._abortar('alvo ou laser perdido durante o preparo')
                elif self._avance_planejado > 0.0:
                    self.reset(self._avance_planejado)
                else:
                    self.robot_state = 'pega'

    def reset(self, distancia=0.05):
        """Inicia SOMENTE o avanço curto original, não reinicia a busca inteira.

        distancia em m; threshold=distancia/velocidade em s. É malha aberta
        por tempo, não odometria. Valores inválidos não iniciam movimento.
        """
        self.twist = Twist()
        if (not math.isfinite(distancia) or not 0.0 <= distancia <= 0.05
                or not math.isfinite(self.velocidade) or self.velocidade <= 0.0):
            raise ValueError('Avanço deve estar em [0, 0.05] m e velocidade > 0.')
        self.threshold = distancia / self.velocidade
        self.tempo_inicial = self.get_clock().now().nanoseconds / 1e9
        self.robot_state = 'andar' if distancia > 0.0 else 'stop'
        # Timer único já ativo: não criar um segundo timer em reset().

    def andar(self):
        """Avança até 5 cm com sensores válidos e alvo ainda centralizado."""
        self.twist = Twist()
        distancia = self.filtrar_laser()
        alvo = self._alvo_atual()
        if distancia is None or alvo is None:
            self._abortar('sensor/alvo perdido no avanço final')
            return
        dt = self.get_clock().now().nanoseconds / 1e9 - self.tempo_inicial
        if dt < 0.0:
            self._abortar('relógio ROS voltou durante o avanço')
        elif dt >= self.threshold or distancia <= self.arm_distance:
            self.robot_state = 'stop'
        else:
            erro_px = alvo['center'][0] - self.frame.shape[1] / 2.0
            if abs(erro_px) > self.margem:
                self._abortar('alvo desalinhado no avanço final')
            else:
                self.twist.linear.x = self.velocidade

    def stop(self):
        """Zera a base e deixa o próximo ciclo executar pega."""
        self.twist = Twist()
        # [CORRIGIDO] Cancelar o timer aqui impedia a transição até 'pega'.
        self.robot_state = 'pega'

    def pega(self):
        """Fecha→espera→levanta→espera após validar sensores e manobra nominal.

        O limite verifica se o retorno frontal mudou aproximadamente como
        planejado; NÃO prova que o alvo está entre os dedos da garra.
        """
        self.twist = Twist()
        if self._pega_etapa is None:
            distancia = self.filtrar_laser()
            if distancia is None or self._alvo_atual() is None:
                self._abortar('não há alvo/laser válido para fechar a garra')
                return
            if not self.garra_prepara or self._distancia_final_esperada is None:
                self._abortar('preparo da garra não foi concluído')
                return
            # [CORRIGIDO] Aproximar para em até 25 cm e o avanço é só de 5 cm:
            # exigir distância <=15 cm tornava o fluxo nominal impossível.
            # Aceitamos o valor esperado pela manobra + tolerância calibrável.
            if distancia > (self._distancia_final_esperada
                            + self.tolerancia_distancia_final):
                self._abortar('retorno frontal não confirma a aproximação planejada')
                return
            self._pega_etapa = 'close'
            self._comandar_garra('close')
        elif self._garra_assentou():
            if self._pega_etapa == 'close':
                self._pega_etapa = 'up'
                self._comandar_garra('up')
            elif self._pega_etapa == 'up':
                self.sequencia_concluida = True
                self.resultado = 'sequencia_concluida_captura_nao_verificada'
                self.get_logger().info(
                    'Sequência concluída; captura física não verificada por sensor.')
                self.robot_state = 'done'

    def done(self):
        """Terminal parado: nenhuma nova abertura ou tentativa automática."""
        self.twist = Twist()
        if self.timer is not None:
            self.timer.cancel()
            self.timer = None

    def control(self):
        """A cada 0,1 s: zera, executa estado e publica o Twist calculado."""
        self.twist = Twist()
        estado = self.state_machine.get(self.robot_state)
        if estado is None:
            self._abortar(f'estado desconhecido: {self.robot_state}')
        else:
            estado()
        self.cmd_vel_pub.publish(self.twist)


def main(args=None):
    """Executor comum cuida de done/Ctrl+C e da publicação zero na limpeza."""
    from robcomp_util.execucao import executar
    executar(PegaCreeper, ate_done=True, args=args)


if __name__ == '__main__':
    main()
```

## publisher.py

```python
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
```

## seguelinha.py

```python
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
```

## subscriber.py

```python
# Para que serve: receber /publisher e estimar o intervalo publicação–recepção.
# Exercício relacionado: APS 2, Exercício 2 (correspondência confirmada).
# Fonte: https://insper.github.io/robotica-computacional/modulos/02-intro-ros/aps/enunciado/
"""Subscriber da APS 2, com relógio civil compatível com publisher.py.

PubSubAPS.msg não veio no ZIP. Os campos conhecidos são counter e time; consulte
ros2 interface show robcomp_interfaces/msg/PubSubAPS no ambiente instalado.
Para interpretar o intervalo como delay, os dois computadores precisam ter
relógios sincronizados. Float32 não representa horário Unix com precisão para
delay pequeno; imprimir nove casas não cria precisão que a mensagem não possui.
"""

import math
import time

from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from robcomp_interfaces.msg import PubSubAPS

from robcomp_util.execucao import executar


class Subscriber(Node):
    """Nó subscriber_node: guarda a última recepção e a apresenta pelo timer."""

    def __init__(self):
        """Prepara atributos antes das assinaturas, evitando acesso prematuro."""
        super().__init__('subscriber_node')
        self.current_msg = None  # [CORRIGIDO] None é ausência; zero é válido.
        self.current_delay = 0.0
        self.avisou_relogio = False

        tipos = PubSubAPS.get_fields_and_field_types()
        if 'counter' not in tipos or 'time' not in tipos:
            raise RuntimeError(
                'PubSubAPS precisa conter counter e time; confira a .msg instalada.')
        tipo_tempo = tipos['time']
        if tipo_tempo not in ('float', 'double', 'float32', 'float64'):
            raise RuntimeError(
                f'PubSubAPS.time tem tipo incompatível com segundos: {tipo_tempo!r}.')
        if tipo_tempo in ('float', 'float32'):
            self.get_logger().warning(
                'PubSubAPS.time é float32: o intervalo calculado não permite '
                'medir delay pequeno com horário Unix.')

        self.sub = self.create_subscription(
            PubSubAPS, '/publisher', self.odom_callback,
            QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE))
        self.timer = self.create_timer(0.25, self.control)

    def odom_callback(self, msg: PubSubAPS):
        """Recebe PubSubAPS e salva contador e intervalo estimado.

        O nome original odom_callback foi preservado por compatibilidade, embora
        a mensagem não seja Odometry. Parâmetro msg: PubSubAPS recebida.
        Retorno: None; os dados ficam nos atributos usados por control().
        """
        # [CORRIGIDO] Mesma referência Unix do publisher, sem relógio simulado.
        reception_time = time.time_ns() / 1e9
        pub_time = float(msg.time)
        if not math.isfinite(pub_time):
            self.get_logger().warning('Horário não finito recebido; mensagem ignorada.')
            return
        self.current_msg = msg.counter
        self.current_delay = reception_time - pub_time
        if self.current_delay < 0.0 and not self.avisou_relogio:
            # Pode vir de dessincronização ou arredondamento float32.
            self.get_logger().warning(
                'Intervalo negativo: confira sincronização dos relógios e '
                'precisão de time; não interprete como delay físico negativo.')
            self.avisou_relogio = True

    def control(self):
        """Exibe a última recepção; retorna None e não espera mensagens em loop.

        O intervalo foi medido na chegada, não agora: esperar o timer não deve
        aumentar artificialmente o delay. A última mensagem pode aparecer
        em mais de uma chamada se novas mensagens não tiverem chegado.
        """
        if self.current_msg is None:  # [CORRIGIDO] Não descarta counter == 0.
            return
        print(
            f'Olá, estou recebendo a mensagem: {self.current_msg} '
            f'que demorou {self.current_delay:.9f} segundos para ser recebida '
            '(intervalo estimado; depende dos relógios e da precisão da mensagem)')


def main(args=None):
    """Recebe args ROS e delega o ciclo de vida ao executor compartilhado."""
    executar(Subscriber, args=args)


if __name__ == '__main__':
    main()
```

## test_laser.py

```python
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
```

## test_odom.py

```python
# Para que serve: executar um nó que mostra os dados recebidos pelo mixin Odom.
# Exercício relacionado: Capítulo 3, Atividade 3 — Entendendo a Odometria, seção Testando.
# Referência: https://insper.github.io/robotica-computacional/modulos/03-laser-e-robo/atividades/3-odometria/

"""Teste manual da odometria: ros2 run robcomp_util test_odom."""

from rclpy.node import Node

from robcomp_util.execucao import executar
from robcomp_util.odom import Odom


class TestOdomNode(Node, Odom):
    """Node fornece recursos ROS; Odom acrescenta a assinatura e a posição."""

    def __init__(self):
        """Inicializa o nó, o mixin e um timer de quatro chamadas por segundo."""
        # [CORRIGIDO] Node é inicializado uma vez; Odom não inicializa outro nó.
        Node.__init__(self, 'test_odom_node')
        Odom.__init__(self)
        self.timer = self.create_timer(0.25, self.control)  # 1 / 0,25 = 4 Hz.

    def control(self):
        """Mostra a pose se for recente; sem mensagem válida, informa a espera."""
        # [CORRIGIDO] Nunca formata None nem trata posição antiga como atual.
        if not self.odom_recente(limite=1.0):
            detalhe = self.erro_odom or 'aguardando /odom ou leitura antiga'
            self.get_logger().info(f'Odometria indisponível: {detalhe}.')
            return
        self.get_logger().info(
            f'x={self.x:.3f} m | y={self.y:.3f} m | yaw={self.yaw:.3f} rad'
        )


def main(args=None):
    """Recebe argumentos ROS opcionais e executa o nó com limpeza ao encerrar."""
    # [CORRIGIDO] O executor comum trata Ctrl+C, destruição dos nós e shutdown.
    executar(TestOdomNode, args=args)


if __name__ == '__main__':
    main()
```

## setup.py

```python
# Para que serve: instalar o pacote e expor funções main como comandos ros2 run.
# Exercício relacionado: Módulo 2, atividade 3 - Criando um Pacote.
# [CORRIGIDO] Registro inclui os nós existentes e os wrappers desta revisão.
from setuptools import find_packages, setup

package_name = 'robcomp_util'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],  # ROS vai no package.xml, não no pip.
    zip_safe=True,
    maintainer='borg',
    maintainer_email='dpsoler09@gmail.com',
    description='Utilitários ROS 2 revisados e comentados para estudo',
    license='TODO: License declaration',  # Licença do original: confirmar com os autores.
    extras_require={'test': ['pytest']},
    entry_points={'console_scripts': [
        'test_odom = robcomp_util.test_odom:main',
        'test_laser = robcomp_util.test_laser:main',
        'andar = robcomp_util.andar:main',
        'controle_andar = robcomp_util.controle_andar:main',
        'goto = robcomp_util.goto:main',
        'gotocliente = robcomp_util.gotocliente:main',
        'base = robcomp_util.base:main',
        'base_action = robcomp_util.base_action:main',
        'base_control = robcomp_util.base_control:main',
        'controle_simples = robcomp_util.base_control_2:main',
        'publisher = robcomp_util.publisher:main',
        'subscriber = robcomp_util.subscriber:main',
        'image_subscriber = robcomp_util.image_subscriber:main',
        'seguelinha = robcomp_util.seguelinha:main',
        'pega_creeper = robcomp_util.pega_creeper:main',
        'amcl = robcomp_util.amcl:main',
    ]},
)

```
