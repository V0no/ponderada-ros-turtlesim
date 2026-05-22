# Turtle Draw — Desenhando contornos com TurtleSim

Projeto da atividade ponderada de **Robótica e Visão Computacional** (Inteli, 2026).  
---

## Estrutura do Repositório

```
contorno_turtlesim/
├── contorno.py                  # Pipeline de visão computacional
├── dog.jpg                      # Imagem de entrada
├── contour_points.npy           # Pontos do contorno gerados (saída do contorno.py)
└── turtle_draw_ws/              # Workspace ROS 2
    └── src/
        └── turtle_draw/         # Pacote ROS 2
            ├── package.xml
            ├── setup.py
            ├── setup.cfg
            ├── data/
            │   └── contour_points.npy
            └── turtle_draw/
                ├── __init__.py
                └── turtle_draw_node.py  # Nó ROS 2 de controle
```

---

## Dependências

### Visão Computacional (`contorno.py`)
- Python 3.10+
- `opencv-python` (apenas para leitura da imagem)
- `numpy`

Instale com:
```bash
pip install opencv-python numpy
```

### Pacote ROS 2 (`turtle_draw`)
- ROS 2 Jazzy (ou superior)
- `turtlesim`
- `rclpy`
- `geometry_msgs`
- `ament_index_python`

---

## Passo a Passo de Execução

### 1. Extrair os pontos do contorno

Execute o script de visão computacional para processar a imagem e gerar o arquivo `contour_points.npy`:

```bash
cd /caminho/para/contorno_turtlesim

python3 contorno.py --image dog.jpg --threshold 0.25 --step 3
```

**Parâmetros disponíveis:**

| Parâmetro     | Padrão              | Descrição                                      |
|---------------|---------------------|------------------------------------------------|
| `--image`     | *(obrigatório)*     | Caminho para a imagem de entrada               |
| `--threshold` | `0.25`              | Limiar de borda (0.0–1.0). Menor = mais bordas |
| `--step`      | `3`                 | Simplificação do caminho. Menor = mais pontos  |
| `--output`    | `contour_points.npy`| Arquivo de saída dos pontos                    |

Ao final, será gerado:
- `contour_points.npy` — pontos do contorno para o nó ROS

### 2. Copiar os pontos para o pacote ROS 2

```bash
cp contour_points.npy turtle_draw_ws/src/turtle_draw/data/contour_points.npy
```

### 3. Compilar o pacote ROS 2

```bash
cd turtle_draw_ws

# Source do ROS 2
source /opt/ros/jazzy/setup.bash

# Build
colcon build --packages-select turtle_draw

# Source do workspace
source install/setup.bash
```

### 4. Executar o TurtleSim

Em um terminal separado:

```bash
source /opt/ros/jazzy/setup.bash
ros2 run turtlesim turtlesim_node
```

### 5. Executar o nó de desenho

Em outro terminal:

```bash
cd turtle_draw_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash

ros2 run turtle_draw turtle_draw_node
```

A tartaruga irá:
1. Teleportar para o início do primeiro traço
2. Desenhar cada traço continuamente
3. Levantar a caneta e teleportar para o próximo traço quando necessário
4. Parar ao finalizar todos os traços

---

## Detalhes Técnicos


| Etapa                    | Método                           |
|--------------------------|----------------------------------|
| Carregamento             | `cv2.imread` (permitido)         |
| Conversão para cinza     | Pesos ITU-R BT.601 manuais       |
| Normalização             | Min-max manual                   |
| Suavização               | Kernel Gaussiano manual (5×5)    |
| Detecção de bordas       | Operador de Sobel manual         |
| Limiarização             | Threshold simples manual         |
| Remoção de ruído         | Filtro de vizinhança manual      |
| Ordenação de pontos      | Nearest-Neighbor manual          |
| Simplificação de caminho | Subamostragem com preservação de extremos |

---

## Vídeo explicativo

A explicação do projeto está disponível a partir deste [link](https://drive.google.com/file/d/1W5swr8p1N_T8dR-CRd_g1vk_iN9UL_CN/view?usp=sharing)

**OBS:** o vídeo foi gravado em um computador de um colega meu, o Guilherme Schimidt, foi gravado pois como o meu computador é Fedora Linux, estava com dificuldade na hora de gravar o vídeo, pois sempre dava erro no arquivo, então gravei em um outro computador a explicação. Embora a gravação tenha sido feita em outro computador, todo o material apresentado é de minha autoridade.
Além disso, no víde não há demonstração da tartaruga funcionando, pois iria consumir muito tempo do meu vídeo, e como a duração do vídeo teria que ser curta, apenas mostrei a imagem original vs a imagem contornada.