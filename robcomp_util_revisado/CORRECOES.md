# 3. Correções: uma linha por mudança

Os marcadores [CORRIGIDO] estão nos próprios .py. Para comparar cada linha, veja ALTERACOES.diff.

## odom.py

- Remove espera spin_once do construtor.
- Inicializa x, y, yaw com None e flags/instantes de prontidão.
- Normaliza quaternion com escalonamento contra estouro; rejeita orientação nula/não finita; limita argumento de asin.
- Valida posição antes de atualizar atributos; mensagem inválida desativa odom_ready.
- BEST_EFFORT no subscriber para receber publishers BEST_EFFORT ou RELIABLE.
- Adiciona odom_recente(limite) usando relógio monotônico.

## laser.py

- Remove espera spin_once e inicializa listas/flags.
- Calcula ângulo a partir de angle_min e angle_increment, incluindo frente que cruza ±pi.
- Mantém distâncias inválidas como inf, sem interpretar inf como caminho livre.
- Valida ranges, range_min/range_max, metadados e abertura.
- scan_ready confirma estrutura, front_valid exige todas as amostras frontais válidas e validos_frente expõe apenas medidas conhecidas.
- Adiciona ultima_leitura, scan_recente e frente_livre.

## test_odom.py

- Nome do nó específico.
- Checa prontidão/frescor antes de formatar posição.
- Inicializadores explícitos Node e Odom.
- main usa executar(..., args=args).

## test_laser.py

- Distingue scan ausente, obstáculo conhecido e setor com medidas desconhecidas.
- Evita concluir frente livre com min([inf]).
- main usa executar(..., args=args).

## amcl.py

- Mantém mixin AMCL e adiciona wrapper AMCLNode/main de inspeção.
- Remove loop de espera no construtor; composição funciona em todas as seis ordens de chegada de mapa, TF e odometria.
- Valida pai e filho no TF map→odom; assina /tf_static e /tf.
- Usa /map com RELIABLE TRANSIENT_LOCAL para receber mapa retido de map_server compatível.
- Valida dimensões/resolução/origem e quaternions.
- Compõe transformação planar map→odom com odom→base.
- Processa ocupação sem morfologia que apague obstáculos nem padding que altere índices.
- Corrige flip vertical, off-by-one, floor para negativos e rotação da origem do OccupancyGrid.
- Conversão mapa→mundo usa centros das células; pixel é explicitamente linha/coluna.

## __init__.py

- Documenta papel de pacote e exemplo de import sem efeitos colaterais.

## base.py

- Modelo canônico sem spin bloqueante no construtor; atributos antes do timer; main delega ao helper executar com args.

## base-2.py

- Wrapper comentado para robcomp_util.base; explica restrição do hífen em imports.

## base_action.py

- done separado de stop; parada idempotente; timer cancelado/destruído só quando existe; placeholder não movimenta e termina em dois ciclos; classe Acao com nome de nó opcional.

## base_control.py

- Import robcomp_util.base_action em vez de RobComp; acao_iniciada explícita; 10 spins sem espera; não reinicia ação concluída; gerenciador não publica no ciclo que começou como cliente.

## base_control-2.py

- Preservado modelo independente com um nó e estado stop permanente; sem ação auxiliar; root criará base_control_2 canônico e wrapper depois.

## andar.py

- Validação de distância finita >=0, v finita >0 e duração finita; dt=0 antes do primeiro timer; término por >=; distância zero não move; relógio regressivo interrompe; explica v*dt como estimativa; stop/done idempotentes.

## controle_andar.py

- Flag impede reinício; filho processado 10x sem espera; distância estimada disponível desde dt inicial; só publica pelo gerenciador fora de estados clientes.

## goto.py

- Espera Odom pronto, finito e recente até 1s; alvo finito copiado; destino já atingido zera erro sem giro; elimina divisão por zero angular; saturação angular adicionada .6rad/s; recentra acima30graus; stop/done seguros; remove alvo sobrescrito no main.

## gotocliente.py

- Preserva nome Quadrado e destino único (0,1.2,0), sem inventar quadrado; documentação exercício não encontrado; flag explícita e spins não bloqueantes; só um nó publica durante delegação.

## publisher.py

- contador inicia em zero e incrementa após publicar
- tempo Unix time.time_ns()/1e9
- introspecção de campos e dos limites reais de counter
- cancelamento antes de overflow
- aviso explícito sobre precisão de float32
- main delega executar

## subscriber.py

- current_msg is None preserva contador zero
- horário de recepção Unix calculado na callback
- intervalo não cresce artificialmente até o timer
- rejeita horário não finito
- alerta negativo e float32
- main delega executar

## image_subscriber.py

- parser textual true/false/1/0; desconhecido avisa sem mudar estado
- imagem e flag usam BEST_EFFORT depth10
- tipo/tópico/conversão coerentes
- trata CvBridgeError e cv2.error
- limpeza idempotente e segura sem HighGUI
- main delega executar

## seguelinha.py

- estado done definido
- Twist zerado antes de cada despacho
- ausência/inválido/stale>0.5s mantém zero
- reset exige nova recepção
- estado desconhecido finaliza parado
- main delega executar

## af24b.py

- cabeçalho identifica incerteza
- preserva fluxo e comentários history/message
- não inventa interface ou implementação do Handler

## pega_creeper.py / garra.py

- Import inexistente entregavel_p.auxiliar.garra trocado por robcomp_util.garra.
- input bloqueante removido; parâmetros ROS cor/id obrigam seleção explícita, sem alvo default arbitrário.
- Unificado timer e ctrl_timer; stop não cancela o timer antes de pega.
- Uma máscara consistente por cor serve a procura e aproximar; vermelho usa duas faixas de H e verde/azul não se sobrepõem.
- Erro normalizado, controle P com sinal correto e saturação angular; base não avança quando desalinhada.
- Alvo ausente não é interpretado como erro zero: aproximação volta a procurar; dados velhos mantêm zero.
- Scan depende dos metadados/flags do Laser revisado e de time.monotonic; setor frontal precisa ser todo válido, recente e com retorno finito.
- Sem retorno, só infinito, None ou scan atrasado não são tratados como caminho livre.
- Associação tag/mancha mantém API original, limita separação horizontal e rejeita coordenadas não finitas; continua sendo aproximação só pelo eixo x.
- Movimento final limitado a [0,0.05] m e velocidade positiva; cálculo em clamp evita erro de arredondamento acima de 0.05.
- Fluxo nominal consistente: ao parar a ~0.25 m e avançar ~0.05 m, valida retorno contra distancia_final_esperada (~0.20 m) + tolerância de 0.02 m, não contra um impossível 0.15 m.
- Garra recebe comando com aguardar=False; estados usam prazos ROS para acomodação, sem sleep nas callbacks da coleta.
- Twist zero é publicado antes de cada comando da garra; perda de alvo/sensor no avanço final encerra parada.
- pega valida preparo, alvo atual e retorno frontal compatível; não declara captura física confirmada só porque enviou close/up.
- Garra mantém comandos e posições; valida comando e delay; aguardar=True conserva compatibilidade de chamadas antigas.

## execucao.py

- Adicionado helper de execução com tentativa de parada final e destruição dos nós auxiliares.

## base_control_2.py

- Adicionado nome com underscore para permitir import convencional; hífen original virou wrapper.

## setup.py/package.xml

- Registrados os executáveis presentes e declaradas dependências realmente importadas, sem mudar interfaces externas.

