''' 
Tópico:      /cmd_vel

Tipo da mensagem:      geometry_msgs/msg/Twist

* Serve para publicar direto a velocidade do robô
'''

''' ODOMETRIA -> É a estimativa da posição e orientação do robô utilizando dados de sensores. 
Esses atributos são chamados de Pose.

Componentes da Pose:

* Posição: possui coordenadas x,y e z
* Orientação: é descrita através de ângulos de Euler. São os três ângulos que especificam a rotação do 
objeto em torno de XX (row), YY(pitch) e ZZ(yaw).


Tópico:      /odom

Tipo da mensagem:       nav_msgs/msg/Odometry

Componentes da mensagem:

* pose.pose.position: é a posição do robô no espaço.
* pose.pose.orientation: é a orientação do robô no espaço.
* twist.twist.linear: é a velocidade linear do robô no espaço.
* twist.twis.angulas: é a velocidade angular do robô no espaço.

''' 

''' SENSOR LASER -> Utilizado para detectar obstáculos no ambiente.

Tópico:      /scan

Tipo da mensagem:      sensor_msgs/msg/LaserScan 

Componentes da mensagem:

* header: cabeçalho da mensagem, possuiu informações como o tempo de envio da mensagem e o frame de referência;
* angle_min: 0.0: ângulo inicial do sensor. O valor 0.0 corresponde a leitura do sensor diretamente para frente do robô.
* angle_max: 6.38...: ângulo final do sensor. O valor 6.28... equivale a uma volta completa (360 graus).
* angle_increment: 0.017...: incremento angular entre cada leitura do sensor. O valor 0.017... equivale a um ângulo de 1 grau.
* scan_time & time_increment: 0.0: tempo de varredura do sensor e o tempo entre cada leitura. O valor 0.0 indica
que o sensor está configurado para enviar as leituras o mais rápido possível.
* range_min: 0.119...: distância mínima (em metros) que o sensor consegue detectar. 
* range_max: 3.5: distância máxima (em metros) que o sensor consegue detectar.
* ranges: [inf, inf, inf, ...]: vetor com as leituras do sensor. O tamanho do vetor é igual a 360 leituras, que representam
as leituras do sensor a cada 1 grau. O valor inf indica que o sensor não detectou nada naquela direção.
* intensities: [...]: vetor com as intensidade das leituras do sensor. (ignorar)

*** As medições são no sentido ANTI-HORÁRIO.
*** Zero graus é na frente do robô.
'''