# 1. Mapeamento de códigos repetidos ou equivalentes

Foram lidos os **22 arquivos .py** da pasta mais interna, além de setup.py,
setup.cfg e package.xml. Nenhum dos 22 estava ilegível ou tinha SyntaxError.
Não há arquivos completos byte a byte idênticos: existem métodos iguais e
versões parecidas. Publisher/subscriber e utilitário/teste são pares, não duplicatas.
A recomendação abaixo distingue o original mais limpo da cópia revisada.

| Arquivo(s) | Função principal | Versão recomendada / cuidado |
|---|---|---|
| base.py; base-2.py | Modelo de nó com timer | No original, base-2.py evita a espera indevida. Na revisão, use base.py; base-2.py apenas encaminha a ele. |
| base_control-2.py | Máquina de estados de um único nó | Não equivale ao cliente base_control.py. Use a cópia importável base_control_2.py (novo nome com underscore). |
| base_action.py; andar.py; pega_creeper.py (reset/andar) | Ciclo de tarefa e avanço por tempo | Andar é o exemplo completo para tempo; base_action é molde. PegaCreeper repete avanço curto por causa de sua sequência de coleta, não é substituto genérico. |
| base_control.py; controle_andar.py | Cliente que inicia uma ação e aguarda done | ControleAndar é exemplo concreto; base_control é molde. Revisados com flag de início, sem espera longa dentro do timer. |
| goto.py; andar.py | Movimentação, com critérios diferentes | GoTo usa posição de /odom para um destino; Andar estima tempo. Não use Andar para comprovar distância medida. |
| gotocliente.py; base_control.py | Clientes locais de ações | Quadrado em gotocliente chama GoTo para UM ponto (0,1.2); não desenha um quadrado completo. |
| odom.py; test_odom.py | Ler e demonstrar odometria | Importe Odom de odom.py; test_odom só demonstra. São componentes complementares. |
| laser.py; test_laser.py | Ler e demonstrar laser | Importe Laser. A revisão usa os metadados angulares reais; test_laser apenas inspeciona. |
| amcl.py; odom.py | Conversão quaternion/Euler e leitura de pose | Odom é pose em odom; AMCL compõe TF map->odom e odometria. Fórmula quaternion centralizada em odom.quaternion_para_euler. AMCL não implementa partículas. |
| publisher.py; subscriber.py | Enviar e receber PubSubAPS | São um par, não duplicatas. APS 2 Ex.1/Ex.2; exigem robcomp_interfaces externo. |
| image_subscriber.py; pega_creeper.py (image_callback) | Receber imagem e converter com cv_bridge | ImageNode é base simples de visão; PegaCreeper integra câmera compressed, tags, laser e garra. |
| seguelinha.py; pega_creeper.py (centralização) | Controle angular a partir do erro visual | SegueLinha segue erro recebido de outro nó; PegaCreeper detecta cores/ID. Ambos usam P, mas não resolvem a mesma tarefa. |
| garra.py; pega_creeper.py | Comandar e sequenciar a garra | Garra é o mixin reutilizável; PegaCreeper coordena a coleta. Não há sensor de captura. |
| af24b.py | Nota de fluxo com Handler | Não é implementação. Não encontrado no site um enunciado que identifique com segurança essa nota. |
| __init__.py | Marcar o pacote Python | Era vazio; agora contém um cabeçalho explicativo. Não é nó executável. |

## Métodos repetidos no original

- stop: Andar / Acao / GoTo; alguns done apontavam erroneamente para stop.
- done: Andar / BaseControlNode / ControleAndar / Quadrado.
- control: base e base-2; base_control e controle_andar; há outras cópias parciais.
- Quaternion/Euler: Odom e AMCL repetiam as mesmas contas, com entradas diferentes.
- Avanço por tempo: Andar e a etapa curta de PegaCreeper calculavam d/v.

## Acréscimos da revisão

- execucao.py: helper de main, encerramento e limpeza dos clientes; mantenha-o junto do pacote.
- base_control_2.py: versão importável do modelo de controle direto que tinha hífen.
- Os 22 nomes originais foram preservados, incluindo wrappers com hífen. Hífens não
  funcionam no `from ... import ...` usual: importe base ou base_control_2.
