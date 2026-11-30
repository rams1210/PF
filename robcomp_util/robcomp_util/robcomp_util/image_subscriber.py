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
