# COMPONENTES CONEXOS

# ENCONTRANDO COMPONENTES CONEXOS
contours, hierarchy = cv2.findContours(mask, cv2.RETR_CCOMP, cv2.CHAIN_APPROX_NONE)

''' 
mask: é a imagem com a máscara binária de entrada
cv2.RETR_CCOMP: indica que queremos organizar os contornos em componentes conexos e buracos dentro deles.
cv2.CHAIN_APPROX_NONE: indica que queremos organizar todos os pontos do contorno.
contours: é uma lista de contornos. Cada contorno é uma lista de pontos (x,y) que formam o polígono que delimita o contorno.
hierarchy: é uma lista indicando a organização dos contornos em termos dos componentes e de seus buracos. '''

# DESENHANDO OS CONTORNOS DE UMA IMAGEM
cv2.drawContours(img, contours, indice, cor, espessura)

'''
img: é a imagem colorida ou tons de cinza onde serão desenhados os contornos
contours: a função espera algo como [contours[i]]
indice: é o índice do contorno a ser desenhado. Se -1, desenha todos os contornos.
cor: é a cor do pixel a ser usada para desenhar o contorno.
espessura: é a espessura do contorno. Se for -1, o contorno é preenchido com a cor. '''


# -------------------------///---------------------------
# MEDIDAS DOS CONTORNOS

# PARA CALCULAR A ÁREA
cv2.contourArea(contour)

# PARA CALCULAR A CAIXA DELIMITADORA - O MENOR RETÂNGULO QUE CONTÉM O CONTORNO
cv2.boundingRect(contour)

''' Utiliza as coordenadas do canto superior esquerdo e sua largura e altura'''
x, y, w, h = cv2.boundingRect(maior)

cv2.rectangle(contornos_img, (x, y), (x+w, y+h), (0, 255, 0), 2)

cv2.imshow("contornos_img", contornos_img)
cv2.waitKey()
cv2.destroyAllWindows()

# PARA ENCONTRAR O MAIOR CONTORNO

import time

## Utilizando laço - Jeito 1 de encontrar o maior contorno
start = time.perf_counter()
maior = None
maior_area = 0
for c in contornos:
    area = cv2.contourArea(c)
    if area > maior_area:
        maior_area = area
        maior = c

print(f"Tempo de execução: {time.perf_counter() - start:.5f}s")

## Utilizando max e key - Jeito 2 de encontrar o maior contorno
start = time.perf_counter()
maior = max(contornos, key=cv2.contourArea)
print(f"Tempo de execução: {time.perf_counter() - start:.5f}s")

# PARA CALCULAR O CENTRO DE MASSA DO CONTORNO 
cv2.moments(contour)

'''
Retorna um dicionário com as seguintes chaves:

m00: área do contono
m10: soma das coordenadas x dos pixels do contorno
m01: soma das coordenadas y dos pixels do contorno

retorna outras chaves também.
'''
def crosshair(img, point, size, color):
    """ Desenha um crosshair centrado no point.
        point deve ser uma tupla (x,y)
        color é uma tupla R,G,B uint8
    """
    x,y = point
    cv2.line(img,(x - size,y),(x + size,y),color,5)
    cv2.line(img,(x,y - size),(x, y + size),color,5)

    return img

""" Retorna uma tupla (cx, cy) que desenha o centro do contorno"""
M = cv2.moments(maior)
cX = int(M["m10"] / M["m00"])
cY = int(M["m01"] / M["m00"])

contornos_img = crosshair(contornos_img, (cX,cY), 10, (255,0,0))

cv2.imshow("contornos_img", contornos_img)
cv2.waitKey()
cv2.destroyAllWindows()

# -------------------------///---------------------------
