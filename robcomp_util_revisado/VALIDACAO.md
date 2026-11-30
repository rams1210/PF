# Validação e limites

## O que foi verificado

- Todos os22 .py originais foram lidos; nenhum apresentou SyntaxError.
- Foram preservados os22 nomes originais na cópia revisada, com cabeçalhos.
- Foram adicionados execucao.py e base_control_2.py: total24 módulos na pasta interna.
- Todos os módulos e setup.py passaram por análise de sintaxe com ast.parse.
- Os16 executáveis em setup.py apontam para funções main existentes.
- package.xml é XML válido; dependências usadas foram declaradas.
- CONSULTA.html não depende de rede; índice e âncoras verificados.
- JavaScript passou por node --check. Busca sem acentos, filtro, realce de
  mudanças e cópia foram exercitados com DOM simulado (32 blocos copiáveis).
  Isso não substitui inspeção em um navegador gráfico real.
- 25 testes de regressão passaram: 14 sobre sensores/mapa + 11 de integração.

## Reproduzir os testes de lógica

Requer Python3 e NumPy; NÃO requer ROS. Execute em processo separado de um
programa ROS: os scripts instalam substitutos dos módulos ROS dentro do processo.

```bash
python3 validacao/test_integracao_sem_ros.py
```

Cenários relevantes:

- Quaternion normalizado/nulo/não finito e odometria ausente/antiga.
- Scan720 amostras, origem angular negativa, setor frontal que cruza360 graus.
- Laser vazio, NaN, infinito e medida fora do alcance não autorizam avanço.
- TF, mapa e odometria recebidos em ordens diferentes; TF de pai errado rejeitado.
- Conversão mapa/imagem com origem rotacionada, centro de célula e limites.
- Contador inicial0, limite do tipo da mensagem e recepção do contador0.
- Texto false/true e transição stop/done do seguidor sem KeyError.
- GoTo sem sensor, sensor antigo, erro angular zero e destino já alcançado.
- Coleta com timer único e fluxo25cm -> avanço5cm -> retorno20cm -> fechar/levantar.
- Perda do alvo/sensor impede avanço; comando de garra inválido não publica.

## O que NÃO foi validado

Não há rclpy nem OpenCV instalados neste ambiente. Não foram executados:

- colcon build ou os testes ROS/ament do pacote;
- rede DDS, compatibilidade real de QoS e serialização de interfaces;
- segmentação de imagem real, bridge/câmera e reconhecimento de AprilTag;
- Cartographer/AMCL/Nav2, Gazebo, robô físico, servos ou captura de objeto.

As definições .msg de robcomp_interfaces não vieram no ZIP. Os testes usam
substitutos para testar a lógica, não confirmam que sua instalação tenha os
mesmos tipos. Confira ros2 interface show no laboratório.

O método frente_livre é conservador: setores com medidas desconhecidas/inf não
são considerados livres. O alcance do braço, HSV, áreas, ganhos, timeouts e
limiares novos continuam dependendo de teste/calibração local.
