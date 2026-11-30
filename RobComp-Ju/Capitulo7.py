# INTRODUÇÃO AO CONTROLE
''' O controle é uma disciplina fundamental da engenharia que lida com a gestão dinâmica dos sistemas para que eles
se comportem de maneira desejada. A essência do controle é monitora e ajustar automaticamente a operação de sistemas.

O princípio básico é regular as variáveis de um sistema mantendo-as próximas a um valor desejado ou um setpoint. Isso
é feito através do calculo do erro entre o valor desejado e o valor medido da variável controlada, e então aplicando 
ações corretivas para minimizar esse erro.
'''

# Tipos de controle

''' Controle em malha aberta: Não há feedback do processo. As ações de controle são baseadas em um conjunto pré definido 
de instruções que não se alteram em resposta ao estado atual do sistema.'''

''' Controle em malha fechada (ou controle com feedback): Usa o feedback do estado atual do sistema para tomar decisões 
de controle. É mais adaptativo e pode corrigir desvios em relação ao setpoint.'''

# CONTROLE PROPORCIONAL

''' Método que ajusta a saída do controlador de forma proporcionao à diferença (erro) entre o valor desejado (setpoint) e
o valor medido da variável controlada. O coeficiente que determina a relação entre o erro e a ação de controle é conhecido
como ganho proporcional (Kp). 

Ação de controle = Kp * erro                         # Ação de controle proporcional ao erro
'''

# Resposta da ação de controle

''' É a reação do sistema à ação de controle. Se a resposta for muito lenta, o sistema pode não atingir o setpoint ou crescer
indefinidamente, levando o sistema a um estado instável.
'''