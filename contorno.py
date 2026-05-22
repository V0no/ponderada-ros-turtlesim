import argparse
import math
import cv2  # Permitido apenas para carregar a imagem
import numpy as np


def load_image(path):
    """
    Carrega a imagem usando OpenCV.
    Regra da atividade: OpenCV será usado apenas para leitura da imagem.
    """
    image_bgr = cv2.imread(path)

    if image_bgr is None:
        raise FileNotFoundError(f"Não foi possível carregar a imagem: {path}")

    return image_bgr


def bgr_to_grayscale(image_bgr):
    """
    Converte uma imagem BGR para escala de cinza manualmente.

    Como o OpenCV lê a imagem em BGR:
    gray = 0.114 * B + 0.587 * G + 0.299 * R

    Esses pesos são usados porque o olho humano percebe mais intensidade
    no verde, depois no vermelho e menos no azul.
    """
    b = image_bgr[:, :, 0].astype(np.float32)
    g = image_bgr[:, :, 1].astype(np.float32)
    r = image_bgr[:, :, 2].astype(np.float32)

    gray = 0.114 * b + 0.587 * g + 0.299 * r

    return gray


def normalize_image(image):
    """
    Normaliza a imagem para o intervalo [0, 1].
    Isso facilita a aplicação dos filtros e limiares.
    """
    min_value = np.min(image)
    max_value = np.max(image)

    if max_value - min_value == 0:
        return np.zeros_like(image)

    return (image - min_value) / (max_value - min_value)


def apply_gamma_correction(image, gamma=1.0):
    """
    Aplica correção gamma na imagem normalizada [0, 1].
    Um gamma menor que 1.0 ajuda a realçar detalhes em áreas escuras
    (como a parte de baixo do cachorro).
    """
    # Evita problemas com valores negativos próximos a zero
    img_safe = np.clip(image, 0, 1)
    return np.power(img_safe, gamma)


def create_gaussian_kernel(size=5, sigma=1.0):
    """
    Cria um kernel Gaussiano manualmente.

    O filtro Gaussiano é usado para suavizar a imagem antes da detecção
    de bordas. Isso reduz ruídos que poderiam virar bordas falsas.
    """
    if size % 2 == 0:
        raise ValueError("O tamanho do kernel precisa ser ímpar.")

    center = size // 2
    kernel = np.zeros((size, size), dtype=np.float32)

    for y in range(size):
        for x in range(size):
            dy = y - center
            dx = x - center
            kernel[y, x] = np.exp(-(dx**2 + dy**2) / (2 * sigma**2))

    kernel = kernel / np.sum(kernel)

    return kernel


def convolve2d(image, kernel):
    """
    Aplica convolução 2D manualmente.

    Essa função substitui filtros prontos de bibliotecas como OpenCV,
    scipy ou scikit-image, que não são permitidos para processamento.
    """
    image_height, image_width = image.shape
    kernel_height, kernel_width = kernel.shape

    pad_y = kernel_height // 2
    pad_x = kernel_width // 2

    padded_image = np.pad(
        image,
        ((pad_y, pad_y), (pad_x, pad_x)),
        mode="edge"
    )

    output = np.zeros_like(image, dtype=np.float32)

    for y in range(image_height):
        for x in range(image_width):
            region = padded_image[y:y + kernel_height, x:x + kernel_width]
            output[y, x] = np.sum(region * kernel)

    return output


def sobel_edges(image):
    """
    Detecta bordas usando operadores de Sobel implementados manualmente.

    O Sobel calcula a variação de intensidade na direção X e Y.
    Regiões com grande variação indicam possíveis bordas.
    """
    sobel_x = np.array([
        [-1, 0, 1],
        [-2, 0, 2],
        [-1, 0, 1]
    ], dtype=np.float32)

    sobel_y = np.array([
        [-1, -2, -1],
        [0, 0, 0],
        [1, 2, 1]
    ], dtype=np.float32)

    gradient_x = convolve2d(image, sobel_x)
    gradient_y = convolve2d(image, sobel_y)

    magnitude = np.sqrt(gradient_x**2 + gradient_y**2)
    direction = np.arctan2(gradient_y, gradient_x)

    magnitude = normalize_image(magnitude)

    return magnitude, direction


def threshold_edges(magnitude, threshold=0.25):
    """
    Aplica limiarização simples para transformar a magnitude do gradiente
    em uma imagem binária de bordas.

    Pixels acima do limiar viram borda.
    Pixels abaixo do limiar são descartados.
    """
    edges = np.zeros_like(magnitude, dtype=np.uint8)
    edges[magnitude >= threshold] = 1

    return edges


def remove_isolated_pixels(edges, min_neighbors=2):
    """
    Remove pixels muito isolados.

    Essa etapa ajuda a reduzir pequenos ruídos que sobraram após a
    limiarização. Um pixel de borda só é mantido se tiver uma quantidade
    mínima de vizinhos também marcados como borda.
    """
    height, width = edges.shape
    cleaned = np.zeros_like(edges, dtype=np.uint8)

    for y in range(1, height - 1):
        for x in range(1, width - 1):
            if edges[y, x] == 1:
                neighborhood = edges[y - 1:y + 2, x - 1:x + 2]
                count = np.sum(neighborhood) - edges[y, x]

                if count >= min_neighbors:
                    cleaned[y, x] = 1

    return cleaned


def extract_edge_points(edges):
    """
    Extrai os pontos da imagem que pertencem ao contorno.

    O retorno é uma lista de pontos no formato:
    [(x1, y1), (x2, y2), ...]
    """
    ys, xs = np.where(edges == 1)

    points = list(zip(xs, ys))

    return points


def sort_points_by_nearest_neighbor(points, max_gap=3.0, min_stroke_length=10):
    """
    Agrupa pontos de contorno em traços contínuos.
    Evita que a tartaruga "pule" de um lado para outro da tela sem motivo,
    criando um caminho muito mais realista e eficiente.
    Separa cada traço com [np.nan, np.nan] para que o nó do ROS saiba
    quando levantar a caneta.
    """
    if len(points) == 0:
        return []

    unvisited_set = set(points)
    strokes = []

    while unvisited_set:
        start_point = unvisited_set.pop()
        current_stroke = [start_point]

        # Traça em uma direção
        current_point = start_point
        while True:
            cx, cy = current_point
            best_neighbor = None
            best_dist = float('inf')

            r = int(math.ceil(max_gap))
            for dx in range(-r, r + 1):
                for dy in range(-r, r + 1):
                    if dx == 0 and dy == 0:
                        continue
                    nx, ny = cx + dx, cy + dy
                    if (nx, ny) in unvisited_set:
                        dist = math.sqrt(dx**2 + dy**2)
                        if dist <= max_gap and dist < best_dist:
                            best_dist = dist
                            best_neighbor = (nx, ny)

            if best_neighbor is not None:
                current_stroke.append(best_neighbor)
                unvisited_set.remove(best_neighbor)
                current_point = best_neighbor
            else:
                break

        # Traça na direção oposta
        current_point = start_point
        while True:
            cx, cy = current_point
            best_neighbor = None
            best_dist = float('inf')

            r = int(math.ceil(max_gap))
            for dx in range(-r, r + 1):
                for dy in range(-r, r + 1):
                    if dx == 0 and dy == 0:
                        continue
                    nx, ny = cx + dx, cy + dy
                    if (nx, ny) in unvisited_set:
                        dist = math.sqrt(dx**2 + dy**2)
                        if dist <= max_gap and dist < best_dist:
                            best_dist = dist
                            best_neighbor = (nx, ny)

            if best_neighbor is not None:
                current_stroke.insert(0, best_neighbor)
                unvisited_set.remove(best_neighbor)
                current_point = best_neighbor
            else:
                break

        if len(current_stroke) >= min_stroke_length:
            strokes.append(current_stroke)

    # Junta todos os traços com um separador nan
    path = []
    for i, stroke in enumerate(strokes):
        path.extend(stroke)
        if i < len(strokes) - 1:
            path.append((np.nan, np.nan))

    return path


def simplify_path(points, step=5):
    """
    Reduz a quantidade de pontos do caminho.

    Considera os separadores [nan, nan] para não quebrá-los e sempre preserva
    o primeiro e último ponto de cada traço para manter as pontas afiadas.
    """
    if step <= 1:
        return points

    simplified = []
    current_stroke = []

    for p in points:
        if np.isnan(p[0]) or np.isnan(p[1]):
            if len(current_stroke) > 0:
                reduced = current_stroke[::step]
                if current_stroke[-1] != reduced[-1]:
                    reduced.append(current_stroke[-1])
                simplified.extend(reduced)
            simplified.append((np.nan, np.nan))
            current_stroke = []
        else:
            current_stroke.append(p)

    if len(current_stroke) > 0:
        reduced = current_stroke[::step]
        if current_stroke[-1] != reduced[-1]:
            reduced.append(current_stroke[-1])
        simplified.extend(reduced)

    return simplified


def save_points(points, output_path):
    """
    Salva os pontos do contorno em um arquivo .npy.
    Esse arquivo pode ser reutilizado depois pelo nó ROS 2.
    """
    points_array = np.array(points, dtype=np.float32)
    np.save(output_path, points_array)


def main():
    parser = argparse.ArgumentParser(
        description="Extração de contornos usando NumPy do zero."
    )

    parser.add_argument(
        "--image",
        required=True,
        help="Caminho da imagem de entrada."
    )

    parser.add_argument(
        "--threshold",
        type=float,
        default=0.25,
        help="Limiar para detecção de bordas. Exemplo: 0.2, 0.25, 0.3."
    )

    parser.add_argument(
        "--output",
        default="contour_points.npy",
        help="Arquivo de saída com os pontos do contorno."
    )

    parser.add_argument(
        "--step",
        type=int,
        default=6,
        help="Intervalo usado para simplificar o caminho."
    )

    parser.add_argument(
        "--gamma",
        type=float,
        default=0.5,
        help="Fator de correção gamma. Valores < 1.0 realçam áreas escuras."
    )

    args = parser.parse_args()

    image_bgr = load_image(args.image)

    gray = bgr_to_grayscale(image_bgr)
    gray = normalize_image(gray)
    
    # Aplica gamma para trazer detalhes das áreas escuras
    gray = apply_gamma_correction(gray, gamma=args.gamma)

    gaussian_kernel = create_gaussian_kernel(size=5, sigma=1.0)
    blurred = convolve2d(gray, gaussian_kernel)

    magnitude, direction = sobel_edges(blurred)

    edges = threshold_edges(magnitude, threshold=args.threshold)
    edges = remove_isolated_pixels(edges, min_neighbors=2)

    edge_points = extract_edge_points(edges)

    ordered_points = sort_points_by_nearest_neighbor(edge_points)

    simplified_points = simplify_path(ordered_points, step=args.step)

    save_points(simplified_points, args.output)

    print(f"Quantidade de pontos de borda encontrados: {len(edge_points)}")
    print(f"Quantidade de pontos no caminho final: {len(simplified_points)}")
    print(f"Pontos salvos em: {args.output}")


if __name__ == "__main__":
    main()