# CONVOLUÇÃO E FILTRAGEM DE IMAGENS NO OPENCV

''' É uma operação geral em processamento de imagem, que pode ser usada para vários efeitos; Uma operação linear significa que 
a saída é uma combinação linear dos valores de entrada. Para aplicar um filtro linear, utilizamos um kernel e "deslizá-lo" sobre 
a imagem para produzir uma nova imagem. Essa operação é chamada de convolução.'''

# APLICANDO FILTROS LINEARES
cv2.filter2D() 
aux.plot_filter(img.copy(), kernel)

# FILTRO DE BLUR (ou da média)
''' É um filtro de suavização que substitui o valor de um puxel pela média dos valores dos pixels vizinhos
Uma aplicação comum: reduzir ruído aleatório ou suavizar regiões muito "granuladas".'''

# Kernel de média 3x3:    1  [1  1  1] 
#                        --- [1  1  1] 
#                         9  [1  1  1]

# APLICANDO O BLUR - para cada pixel devolve a média local
cv2.blur

# Kernel de nitidez:        [0   -1   0] 
#                           [-1   5  -1] 
#                           [0   -1   0]

''' Reforça bordas locais. Ele faz isso pegando o pixel central, multiplicando por um peso maior e subtraindo os vizinhos.
Ruído também pode ser amplificado.'''

# Aplicando o filtro na imagem
kernel = np.array([
    [1, 1, 1],
    [1, 1, 1],
    [1, 1, 1]
    ])
kernel = 1 / 9 * kernel

print(kernel)
aux.plot_filter(img_gramada.copy(),kernel)

# FILTRO DE BORDAS (kernel prewitt)

# Kernel prewitt-x:           [-1  0  1] 
# (horizontal)                [-1  0  1] 
#                             [-1  0  1]

# Kernel prewitt-y:          [-1  -1  -1] 
# (vertical)                 [ 0   0   0] 
#                            [ 1   1   1]

# Kernel prewitt-xy:         [ 0   1   1] 
# (diagonal)                 [-1   0   1] 
#                            [-1  -1   0]

''' É um operador de detecção de bordas. É um filtro linear discreto, usado para calcular uma aproximação do gradiente da função de
intensidade da imagem. Assim, o prewitt enfatiza mudanças na intensidade na direção horizontal e outro para detectar mudanças na direção vertical'''

# Aplicando o filtro na imagem
kernel_x = np.array([
    [-1, 0, 1],
    [-1, 0, 1],
    [-1, 0, 1]
    ])

kernel_y = np.array([
    [-1, -1, -1],
    [0, 0, 0],
    [1, 1, 1]
    ])

print('kernel_x:\n', kernel_x)
print('\nkernel_y:\n', kernel_y)

aux.plot_filter_3(img.copy(),kernel_x,kernel_y,'Prewitt-x','Prewitt-y')



# FILTRO DE SOBEL
''' É um operador de detecção de bordas que usa dois kernels 3x3 para calcular aproximações dos gradientes da intensidade de uma imagem em duas direções, 
geralmente vertical e horizontal. É particularmente eficaz para encontrar bordas que são ortogonais à direção do gradiente.'''

# Para a direção horizontal (x):
# delI                [-1   0  +1] 
# ----  = (aprox) I * [-2   0  +2] 
# delx                [-1   0  +1] 


# Para a direção vertical (y):
# delI                [-1  -2  +1] 
# ----  = (aprox) I * [ 0   0   0] 
# dely                [+1  +2  +1] 


# Aplicando o filtro na imagem
kernel_x = np.array([
    [-1, 0, 1],
    [-2, 0, 2],
    [-1, 0, 1]
    ])

kernel_y = np.array([
    [-1, -2, -1],
    [0, 0, 0],
    [1, 2, 1]
    ])

# Visualização rápida dos dois filtros Sobel
aux.plot_filter_3(img.copy(), kernel_x, kernel_y, 'Sobel-x', 'Sobel-y')



# DETECTOR DE LINHAS DE CANNY
''' Combina algumas operações lineares de forma mais sofisticada. Os contornos sofrem um processo de emagrecimento, onde as bordas são reduzidas a uma 
linha de um pixel de largura. Dois limiares(min_contrast e max_contrast) são definidos. Se a magnitude do  gradiente de um pixel for maior que o limiar
alto, o pixel é aceito como borda. Se for menor que o limiar baixo, é descartado. Se estiver entre os dois, é aceito somente se estiver conectado a um 
pixel que esteja acima do limiar alto.'''


# Aplicando o filtro na imagem
min_contrast = 100
max_contrast = 200
linhas = cv2.Canny(img, min_contrast, max_contrast )

plt.imshow(linhas, cmap="gray")
plt.axis('off')
plt.show()

# -------------------------///---------------------------
