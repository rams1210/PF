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
