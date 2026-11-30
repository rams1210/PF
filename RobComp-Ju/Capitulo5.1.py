# REFINAMENTO DE MÁSCARAS DE SEGMENTAÇÃO

# OPERAÇÕES MORFOLÓGICAS

'''
Buracos: são pequenos segmentos de pixels pretos dentro de regiões de pixels brancos
Ilhas: são pequenos segmentos de pixels brancos dentro de regiões de pixels pretos

Buracos e Ilhas representam regiões onde houve falha na segmentação da imagem. Assim, usamos as operações morfológicas para tratar imagens com esses problemas.
Essas operações se baseiam na ideia de um elemento estruturante ou kernel, que podemos pensar em uma pequena janela quadrada, com dimensões de poucos pixels, 
que vasculham a imagem realizando um de duas operações básicas:

EROSÃO:
-> Causa o encolhimento de regiões brancas e o alargamento de regiões pretas. Se qualquer pixel na área do kernel é preto, o pixel central é convertido para 
preto. Na prática, isso remove ilhas e estreita regiões brancas maiores.

Para um pixel continuar branco:
👉 TODOS os pixels do kernel precisam ser brancos

Se qualquer um for preto:
👉 o pixel vira preto

DILATAÇÃO:
-> É o oposto da erosão, expande as regiões brancas e reduz as regiões pretas. Se qualquer pixel na área do kernel é branco, o pixel central é convertido para 
branco. Na prática, isso remove buracos e expande áreas brancas menores.

Para um pixel virar branco:
👉 PELO MENOS um pixel do kernel precisa ser branco

Se todos forem pretos:
👉 o pixel vira preto
'''

# CRIANDO O KERNEL/ELEMENTO ESTRUTURANTE
cv2.getStructuringElement(shape, ksize) 

# shape: é a forma de kernel
cv2.MORPH_RECT                    # kernel retangular
cv2.MORPH_ELLIPSE                 # kernel elíptico
cv2.MORPH_CROSS                   # kernel em cruz

# ksize: é o tamanho do kernel. Deve ser uma tupla com dois valores inteiros positivos.

# APLICANDO OPERAÇÃO MORFOLÓGICA
cv2.morphologyEx(src, op, kernel)

# src: imagem de entrada
# op: tipo de operação morfológica 
cv2.MORPH_OPEN                    # abertura
cv2.MORPH_CLOSE                   # fechamento
cv2.MORPH_ERODE                   # erosão
cv2.MORPH_DILATE                  # dilatação

# kernel: elemento estruturante a ser utilizado

# ABERTURA

'''  São realizadas as operações de erosão e depois de dilatação. A ideia é eliminar pequenas ilhas (erosão) e, depois, restaurar as dimensões dos 
agrupamentos brancos restantes.'''

# Cria uma janela 3x3 como elemento estruturante este elemente tem a forma de um quadrado
kernel = cv2.getStructuringElement(cv2.MORPH_RECT,(3,3))

# realiza a abertura
mask_open = cv2.morphologyEx(mask_violeta, cv2.MORPH_OPEN, kernel)

cv2.imshow("image", img)
cv2.imshow("Original", mask_violeta)
cv2.imshow("Abertura", mask_open)
cv2.waitKey()
cv2.destroyAllWindows()

# FECHAMENTO

''' São realizadas as operações de dilatação e depois de erosão. A ideia é fechar pequenos buracos (dilatação) e, depois, restaurar as dimensões 
dos agrupamentos restantes.'''

# Cria uma janela 3x3 como elemento estruturante este elemente tem a forma de um quadrado
kernel = cv2.getStructuringElement(cv2.MORPH_RECT,(3,3))

# realiza a abertura
mask_close = cv2.morphologyEx(mask_violeta, cv2.MORPH_CLOSE, kernel)

cv2.imshow("image", img)
cv2.imshow("Original", mask_violeta)
cv2.imshow("Fechamento", mask_close)
cv2.waitKey()
cv2.destroyAllWindows()

# IDENTIFICAÇÃO DE OBJETOS


# FAZ UM OR PIXEL A PIXEL ENTRE DUAS IMAGENS - "Tudo que aparece em src OU src2 aparece no resultado"
cv2.bitwise_or(src, src2, **mask)

'''
src e src2: imagens, máscaras ou matriz real
mask: é opcional! A operação apenas irá ser realizada nos elementos especificados pela máscara. '''


# FAZ UM AND PIXEL A PIXEL ENTRE DUAS IMAGENS - "Só dá branco se os dois pixels forem brancos"
cv2.bitwise_and()

# CRIA UMA MÁSCARA BASEADA EM UM INTERVALO DE VALORES
lower = (0, 100, 100)
upper = (10, 255, 255)

mask = cv2.inRange(img_hsv, lower, upper)

'''Para cada pixel:

👉 Se o valor estiver entre lower e upper
→ vira 255 (branco)

👉 Senão
→ vira 0 (preto)'''

# -------------------------///---------------------------