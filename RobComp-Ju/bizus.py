'''
1. Entender a interface da mensagem
 Ver qual é o tipo da mensagem Conversation e quais campos ela tem. 
 Sem isso, você não sabe o que publicar nem o que ler.

 ros2 interface show

2. Mapear o fluxo da conversa
Definir:
início → anda até bifurcação → manda ID → espera resposta → segue o caminho → 
encontra objetivo → manda objeto → espera ordem de retorno → volta → termina.

3. Montar a comunicação ROS2
Criar publisher, subscriber e callback do Handler.
Aqui é onde você garante que o robô consegue “falar” e “ouvir”.

4. Criar a memória do nó
Variáveis tipo self.resposta_handler, self.tem_resposta, self.id_aruco, self.objetivo_encontrado.
Isso é o que impede o robô de agir como um peixinho dourado e esquecer tudo a cada callback.

5. Depois implementar a lógica de navegação
Primeiro andar reto, depois parar nas bifurcações, depois decidir esquerda/direita com base na resposta.

6. Por último integrar tudo na máquina de estados
Cada estado faz uma parte: andar, esperar resposta, seguir ordem, retornar, finalizar.
'''



''' Passo a passo

1. Descubra qual é a mensagem certa
Antes de tudo, você precisa saber qual tipo de mensagem o tópico usa.
Exemplo: robcomp_interfaces.msg.MudaPista.

2. Crie o subscriber ou publisher com esse tipo
Se você quer receber dados do tópico, cria um subscriber.
Se você quer enviar dados para o tópico, cria um publisher.

Exemplo mental:

publisher: “vou mandar uma mensagem”
subscriber: “vou ouvir a mensagem”

3. Use exatamente o mesmo nome do tópico nos dois lados
Se um usa /controle, o outro também tem que usar /controle.
Se um usa controle, o outro também precisa usar o mesmo nome, sem mudar.

4. Faça a mensagem ser do mesmo tipo nos dois lados
Isso é essencial.
Se o publisher manda MudaPista, o subscriber também tem que esperar MudaPista.
Se os tipos forem diferentes, não conversa.

5. No subscriber, crie o callback
O callback é a função que roda quando a mensagem chega.
É ali que você lê os campos da mensagem, tipo:

msg.status
msg.aluno
msg.timestamp

6. No publisher, preencha os campos e publique
Você cria a mensagem, coloca os valores nos campos e chama publish().

7. Não esqueça do spin ou spin_once
Sem isso, o nó não processa callbacks nem timer.
É o que mantém a comunicação viva.

8. Teste no terminal
Use comandos como:

ros2 topic list
ros2 topic info /controle
ros2 topic echo /controle

Esses comandos ajudam a ver:

se o tópico existe,
quem está publicando,
quem está assinando,
e se a mensagem está chegando.
Resumão em uma frase

Para estabelecer comunicação com um tópico, você precisa de mesmo nome de tópico, mesma mensagem, publisher/subscriber corretos, callback funcionando e o nó rodando com spin.

Se quiser, eu posso te transformar isso num “checklist ROS2” de 6 linhas pra você colar no caderno.'''
