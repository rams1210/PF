# ABRINDO O SIMULADOR
ros2 launch my_gazebo pista-23B.launch.py

#  ABRINDO A CÂMERA DO ROBÔ
ros2 run rqt_image_view rqt_image_view

#  TELEOPERAR O ROBÔ
ros2 run turtlebot3_teleop teleop_keyboard

# VISUALIZANDO OS TÓPICOS DA ROS2
ros2 topic list

# VISUALIZANDO O TIPO DE MENSAGEM DE UM TÓPICO (informa publishers, subscribers e o tipo de mensagem)
ros2 topic info {nome_do_tópico}

# VISUALIZANDO AS MENSAGENS DOS TÓPICOS
ros2 topic echo {nome_do_tópico}

#  VISUALIZANDO A ESTRUTURA DAS MENSAGENS
ros2 interface show {nome_do_pacote}/msg/{nome_da_mensagem}

# CRIANDO UM PACOTE
cd ~/colcon_ws/src  # Acessando o diretório
ros2 pkg create sub --build-type ament_python --dependencies rclpy std_msgs geometry_msgs

# COMPILANDO O PACOTE
cd ~/colcon_ws
colcon build
# Pode ser substituido por (não é necessário voltar para o src, já faz automaticamente)
cb
source install/setup.bash


#  PARA VERIFICAR SE O PACOTE FOI ENCONTRADO
ros2 pkg list | grep {nome_do_pacote}

# PARA CONCEDER PERMISSÃO DE EXECUÇÃO AOS ARQUIVOS PYTHON (após criar o arquivo python)
chmod +x *.py

# CONFIGURANDO O ARQUIVO SETUP.PY  (chave console_scripts)
'{nome_node} = {nome_pacote}.{nome_node}:main',

# PUBLISHER
self.cmd_vel_pub = self.create_publisher(Twist, 'cmd_vel', 10)

# SUBSCRIBER
self.image_sub = self.create_subscription(
            CompressedImage,
            '/camera/image_raw/compressed',
            self.image_callback,
            QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        )

Twist      -> tipo da mensagem
cmd_vel    -> nome do tópico

APS 6: yolo
APS 7: segue linha
APS 8: quadrado com goto



def centralizar(self):
    self.twist = Twist()

    # Verifica se encontrou o objeto
    if self.cx == -1:
        self.twist.angular.z = 0.2
        self.cmd_vel_pub.publish(self.twist)
        return

    # Centro da imagem
    centro_imagem = self.w / 2

    # Erro horizontal
    erro = centro_imagem - self.cx

    # Controle proporcional
    kp = 0.005

    self.twist.angular.z = kp * erro

    # Limita a velocidade angular
    if self.twist.angular.z > 0.5:
        self.twist.angular.z = 0.5
    elif self.twist.angular.z < -0.5:
        self.twist.angular.z = -0.5

    # Tolerância para considerar centralizado
    if abs(erro) < 10:
        self.twist.angular.z = 0.0
        self.robot_state = 'aproximar'  # ou outro estado

    self.cmd_vel_pub.publish(self.twist)


    def yolo_callback(self, msg):

    self.cx = -1

    for yolo in msg.yolos:

        if yolo.classe == 'id':

            x1, y1, x2, y2 = yolo.boxes

            self.cx = (x1 + x2) / 2

            break



    self.cx = -1
    self.w = 640  # largura da imagem