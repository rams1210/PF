# 2. Como usar esta pasta na prova

## Comece pela consulta

Abra **CONSULTA.html** no navegador. Ele funciona offline, tem busca, índice por
arquivo, destaque de correções e botão copiar em TODOS os blocos de código.
Também há CODIGOS_COMENTADOS.md com a íntegra dos fontes em blocos Python.
Os .py editáveis estão em robcomp_util/robcomp_util/.

- **[CORRIGIDO]**: mudança de lógica/estrutura em relação ao original.
- **[ADICIONADO]**: helper ou nome novo para facilitar o uso.
- Cabeçalhos: objetivo, atividade correspondente e, quando confirmada, URL.
- "Não encontrado no site": não foi atribuída uma questão específica sem evidência.

Estes arquivos são **ROS 2/rclpy**, não uma biblioteca isolada de simulação.
Alguns também se aplicam ao robô real, dependendo de tópicos/drivers/calibração.
A instalação e os testes aqui não executam movimento: quem executará os nós é você.

## Instalar a cópia revisada

1. Extraia o ZIP. Guarde a cópia antiga fora de colcon_ws/src antes de substituí-la.
2. Mantenha **uma única cópia do pacote robcomp_util** em src, evitando pacote duplicado.
3. A pasta que vai para ~/colcon_ws/src/robcomp_util é a que contém package.xml,
   setup.py e setup.cfg; dentro dela existe outra robcomp_util com os .py.
4. Confirme a distribuição do laboratório, carregue sua base ROS e faça build/source.

```bash
cd ~/colcon_ws
colcon build --symlink-install --packages-up-to robcomp_util
source ~/colcon_ws/install/setup.bash
ros2 pkg prefix robcomp_util
ros2 pkg executables robcomp_util
ros2 run robcomp_util test_odom
# Encerre o teste; em seguida, outro teste sem movimento:
ros2 run robcomp_util test_laser
```

Se faltarem dependências, instalá-las precisa ser feito no ambiente do laboratório.
O package.xml declara dependências: ele não baixa sozinho os pacotes.
ROS, cv_bridge, OpenCV e robcomp_interfaces precisam estar disponíveis.
Não execute dois controladores de cmd_vel ao mesmo tempo.

## Reaproveitar em outro pacote

1. Crie um pacote Python ou use o pacote já solicitado no enunciado.
2. Declare robcomp_util em package.xml; declare também os tipos ROS que você importar.
3. Crie um módulo na pasta INTERNA do novo pacote, com imports absolutos.
4. Chame Node.__init__ uma vez e os mixins explicitamente, como no exemplo abaixo.
5. Aguarde sensores antes de calcular/agir. None e infinito não são prova de leitura válida.
6. Adicione o entry point, faça build/source e reinicie o nó após editar.

```bash
# Apenas se o pacote prova_vivi ainda não existir:
cd ~/colcon_ws/src
ros2 pkg create --build-type ament_python prova_vivi --dependencies rclpy robcomp_util
```

Copie **exemplo_prova.py** para ~/colcon_ws/src/prova_vivi/prova_vivi/exemplo_prova.py:

```python
# Para que serve: reutilizar odometria e laser sem movimentar o robô.
# Exercício relacionado: exemplo novo de integração dos sensores do capítulo 3.
from rclpy.node import Node
from robcomp_util.odom import Odom
from robcomp_util.laser import Laser
from robcomp_util.execucao import executar


class Consulta(Node, Odom, Laser):
    def __init__(self):
        Node.__init__(self, 'consulta_prova')  # Uma única inicialização de Node.
        Odom.__init__(self)  # Cria /odom e atributos; não espera mensagem aqui.
        Laser.__init__(self)  # Cria /scan e os setores.
        self.opening = 10.0  # Meia abertura do setor em graus.
        self.timer = self.create_timer(0.25, self.control)

    def control(self):
        if not self.odom_recente(1.0) or not self.scan_recente(0.5):
            self.get_logger().info('Aguardando sensores recentes...')
            return
        texto = (f'x={self.x:.2f} m; y={self.y:.2f} m; '
                 f'yaw={self.yaw:.2f} rad; '
                 f'frente confirmada livre >0.5 m? {self.frente_livre(0.5)}')
        self.get_logger().info(texto)


def main(args=None):
    executar(Consulta, args=args)


if __name__ == '__main__':
    main()
```

No console_scripts do setup.py do novo pacote, adicione a linha:

```python
'exemplo_prova = prova_vivi.exemplo_prova:main',
```

```bash
cd ~/colcon_ws
colcon build --symlink-install --packages-up-to prova_vivi
source ~/colcon_ws/install/setup.bash
ros2 run prova_vivi exemplo_prova
```

O exemplo só imprime. Para adaptar: opening controla a meia abertura dos setores;
0.5 em frente_livre é um limiar em metros; control é o ponto de decisão do timer.
O timeout indica tempo desde a recepção local; não comprova sincronização de origem.

## Reaproveitar movimento

- `from robcomp_util.andar import Andar`: `reset(distancia=1.0)` estima d por v*t;
  v deve ser positiva, distância não negativa. Não mede deslocamento real.
- `from robcomp_util.goto import GoTo`: `reset(Point(x=..., y=..., z=0.0))` usa
  coordenadas **absolutas no frame odom**. Point(1,0) não significa avançar 1 m desde
  qualquer lugar; se partir em (3,0), esse alvo fica para trás.
- `from robcomp_util.garra import Garra`: inicialize depois de Node; use
  controla_garra('open', aguardar=False) em lógica por estados e prazo.
- `from robcomp_util.base_action import Acao`: molde parado; você implementa o estado acao.
- Os clientes já usam reset uma vez e processam o filho sem uma espera bloqueante.
  Ao criar outro cliente, lembre-se de processar e destruir o nó auxiliar também.

```python
# Exemplo mínimo de main para ir a um ponto, sem criar uma segunda classe:
from geometry_msgs.msg import Point
from robcomp_util.goto import GoTo
from robcomp_util.execucao import executar


def main(args=None):
    executar(GoTo,
             iniciar=lambda no: no.reset(Point(x=1.0, y=0.0, z=0.0)),
             ate_done=True, args=args)


if __name__ == '__main__':
    main()
```

Esse GoTo não planeja caminhos nem desvia de obstáculos; teste no cenário livre do
exercício. Para usá-lo no novo pacote, declare geometry_msgs como dependência.

## Câmera, linha e coleta

```bash
# Câmera raw (padrão):
ros2 run robcomp_util image_subscriber
# Alternativa compressed; escolha outra execução:
ros2 run robcomp_util image_subscriber --ros-args -p comprimida:=true
# Sem janelas gráficas:
ros2 run robcomp_util image_subscriber --ros-args -p mostrar:=false
# Cor/ID abaixo são exemplos, substitua pelo pedido na sua questão:
ros2 run robcomp_util pega_creeper --ros-args -p cor:=green -p id:=150
```

- image_subscriber: altere topico_imagem na inicialização se o driver usar outro nome.
- seguelinha: requer /vision/erro_linha (Float64) produzido por outro nó, **ausente**
  no ZIP. Premissa: erro=(cx_linha-meio)/meio, normalizado [-1,1]. Positivo=direita.
- Para avisar perda da linha, o produtor pode publicar NaN; sem atualização, o timeout para.
- PegaCreeper exige cor/ID; sem isso termina parado. reset(distancia) desse arquivo
  inicia apenas o pequeno avanço final: **não reinicia toda a coleta**.
- Coleta conserva as etapas do anexo, mas a garra é sequenciada sem sleep no controle.
  Filtros de cor/área, associação tag-mancha e distância final precisam de calibração.
- Falta de retorno válido no laser mantém o movimento suspenso; isso é intencional.
- Sequência concluída não é confirmação física de captura; não há sensor disso.

## Arquivos/dependências que NÃO vieram

- Pacote robcomp_interfaces e arquivos .msg de PubSubAPS e TaginfoArray.
- Nó produtor de /vision/erro_linha e o detector que publica /tag_list.
- Pacotes RobComp e entregavel_p usados em imports antigos: substituídos pelos
  módulos locais correspondentes quando havia implementação local disponível.
- Contrato/tópicos do Handler de af24b.py: não há implementação para recuperar.
- Mapas, localizador/SLAM e TF não são iniciados por AMCLNode: precisam de processos externos.

```bash
ros2 interface show robcomp_interfaces/msg/PubSubAPS
ros2 interface show robcomp_interfaces/msg/TaginfoArray
ros2 topic info /scan -v
ros2 topic info /odom -v
```

Não inventei campos dessas mensagens. O site da APS2 apresenta inconsistência:
int8 não comporta o exemplo de contador217, e float32 não mede delay fino com época
Unix. O código confere tipos instalados, inicia contador0 e interrompe novas
publicações antes de overflow; não muda a .msg da disciplina.

## Limites e validação

- Sintaxe dos originais: todos os22 .py puderam ser analisados.
- Sintaxe dos revisados, imports locais/entry points e cabeçalhos: verificados estaticamente.
- Testes de regressão com substitutos de ROS/relógio: detalhes em VALIDACAO.md.
- Não há rclpy nem OpenCV neste ambiente. Não foi executado colcon build, ROS,
  processamento real de imagem, Gazebo, entrega de mensagens, servo ou robô.
- O helper tenta publicar zero no encerramento; não garante parada em falha de rede/energia.
- Alguns enunciados exigem uma estrutura exata de control/main: compare antes de adaptar.
- TODO de licença original foi mantido; confirme com os autores antes de redistribuir.
