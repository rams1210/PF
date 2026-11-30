# DETECÇÃO DE RETAS E CÍRCULOS COM A TRANSFORMADA DE HOUGH
''' A Transformada de Hough detecta formas geométricas a partir de pontos de borda. A ideia central é que cada pixel de borda "vota" nas formas que poderiam 
passar por ele. Ao final, os parâmetros com mais votos correspondem às formas mais prováveis.'''

# DETECÇÃO DE RETAS
''' Verificamos cada ponto de borda e geramos todas as retas possíveis que poderiam passar por ele (em termos de parâmetros ro e teta). Cada combinação (ro, teta) 
recebe um "voto". As retas com mais votos representam alinhamentos reais na imagem.'''

# 1o passo -> Usar Canny 
img = cv2.imread('img/dave.jpg',cv2.IMREAD_GRAYSCALE)
plt.figure(figsize=(8,8))
hough_helper.mostra_imagem(img)

bordas = hough_helper.auto_canny(img)
plt.figure(figsize=(8,8))
hough_helper.mostra_imagem(bordas)

# 2o passo -> Usar a função HoughLines

lines = cv2.HoughLines(image, rho, teta, threshold)
'''
image: imagem de 8 bits contendo pontos de borda na cor branca
rho: resolução da distância em pixels. 1 pixel está ok.
theta: resolução do ângulo em radianos. 1 rad está ok.
threshold: limiar de detecção da reta. São retornadas apenas aquelas retas com número suficiente de votos (> threshold)'''


# Detecta as retas e desenha elas na imagem
bordas = hough_helper.auto_canny(img)
plt.figure(figsize=(8,8))
hough_helper.mostra_imagem(bordas)


# Aplica o non_max_suppression: se uma reta com muitos votos foi escolhida, descartamos outras muito próximas.
lines = cv2.HoughLines(bordas, 1, np.pi/180, 100)
suppressed_lines = hough_helper.non_max_suppression(lines, 40, np.radians(20))
img_retas_ = hough_helper.desenha_retas(img.copy(), suppressed_lines)

plt.figure(figsize=(8,8))
hough_helper.mostra_imagem(img_retas_, "HoughLines + Non-maximum Suppresion")


# Mostra apenas as retas horizontais
print(suppressed_lines)

horizontal_lines = []
for line in suppressed_lines:
    rho, theta = line[0]
        
    if 1.4 < theta < 1.6: 
        horizontal_lines.append([[rho, theta]])

print(horizontal_lines)
img_retas_ = hough_helper.desenha_retas(img.copy(), horizontal_lines)

plt.figure(figsize=(8,8))
hough_helper.mostra_imagem(img_retas_, "HoughLines + Non-maximum Suppresion")


# HoughLinesP
''' Versão probabilística da Hough clássica. Em vez de (ro, teta) retorna diretamente segmentos (x1, y1, x2, y2), ou seja, em vez de retornar 
os parâmetros da reta, retorna uma lista de segmentos de reta identificaod pelos pontos inicial e final. A função é útil para cenas com muitas 
bordas e retas fragmentadas.'''

lines = cv2.HoughLinesP(bordas, 10, np.pi/180.0, threshold=60, minLineLength=60, maxLineGap=10)

a,b,c = lines.shape

hough_img_rgb = cv2.cvtColor(bordas, cv2.COLOR_GRAY2BGR)

for i in range(a):
    # Faz uma linha ligando o ponto inicial ao ponto final, com a cor vermelha (BGR)
    cv2.line(hough_img_rgb, (lines[i][0][0], lines[i][0][1]), (lines[i][0][2], lines[i][0][3]), (0, 0, 255), 5, cv2.LINE_AA)
    
hough_helper.mostra_imagem(hough_img_rgb, "HoughLinesP")


# ENCONTRANDO CIRCUNFERÊNCIAS
''' Cada borda curva "aponta" possíveis centros. Onde muitos apontam, há um círculo. Não é necessário encontrar as bordas da imagem antes. No entanto, 
se usarmos a imagem resultante da magnitude do gradiente, teremos um l=melhor resultado, pois as bordas estarão mais destacadas.

Pré- processamento útil:
* Leve redução do contrates para equilibrar a iluminação na imagem (Equalização, cv2.equalizeHist ou ajuste de iluminação com cv2.createCLAHE)
* Uso do filtro da mediana para atenuação de ruído (Filtro de Mediana)'''

circles = cv2.HoughCircles(image, method, dp, minDist, param1, param2, minRadius, maxRadius)
'''
image: imagem de 8 bits onde as circunferências serão procuradas
method: método usado para encontrar os possíveis centros de cada circunferência. Aqui vamos usar `cv2.HOUGH_GRADIENT`.
dp: resolução usada na procura pelos centros das circunferências
minDist: menor distância permitida entre os centros das circunferências encontradas
param1: limiar empregado na detecção dos pontos de borda
param2: limiar de detecção da circunferência
minRadius: menor raio da circunferência a ser encontradas
maxRadius: maior raio da circunferência a ser encontradas '''

circles = cv2.HoughCircles(img, method=cv2.HOUGH_GRADIENT, dp=1, minDist=12, param1=40, param2=13, minRadius=10, maxRadius=14)

img_circles = hough_helper.desenha_circulos(img, circles)
plt.figure(figsize=(8,8))
hough_helper.mostra_imagem(img_circles, "Círculos encontrados")