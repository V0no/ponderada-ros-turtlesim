import math
import os
import numpy as np

import rclpy
from rclpy.node import Node

from geometry_msgs.msg import Twist
from turtlesim.msg import Pose
from turtlesim.srv import SetPen, TeleportAbsolute
from ament_index_python.packages import get_package_share_directory


class TurtleDrawNode(Node):
    def __init__(self):
        super().__init__("turtle_draw_node")

        self.cmd_pub = self.create_publisher(
            Twist,
            "/turtle1/cmd_vel",
            10
        )

        self.pose_sub = self.create_subscription(
            Pose,
            "/turtle1/pose",
            self.pose_callback,
            10
        )

        self.set_pen_client = self.create_client(
            SetPen,
            "/turtle1/set_pen"
        )

        self.teleport_client = self.create_client(
            TeleportAbsolute,
            "/turtle1/teleport_absolute"
        )

        self.pose = None

        self.raw_points = self.load_contour_points()
        self.strokes = self.split_points_into_strokes(self.raw_points)
        self.strokes = self.map_strokes_to_turtlesim(self.strokes)
        self.strokes = self.filter_strokes_close_points(self.strokes, min_distance=0.06)

        self.current_stroke_index = 0
        self.current_point_index = 0

        self.started = False
        self.finished = False
        self.waiting_after_teleport = False

        self.distance_tolerance = 0.18
        self.linear_gain = 3.5
        self.angular_gain = 8.0
        self.max_linear_speed = 2.5
        self.max_angular_speed = 5.0

        self.pen_width = 2

        self.timer = self.create_timer(0.02, self.control_loop)

        total_points = sum(len(stroke) for stroke in self.strokes)

        self.get_logger().info("Nó turtle_draw_node iniciado.")
        self.get_logger().info(f"Total de traços carregados: {len(self.strokes)}")
        self.get_logger().info(f"Total de pontos carregados: {total_points}")

    def load_contour_points(self):
        """
        Carrega o arquivo contour_points.npy gerado pelo script de visão.

        O arquivo deve estar em:
        turtle_draw/data/contour_points.npy
        """
        package_share_dir = get_package_share_directory("turtle_draw")

        file_path = os.path.join(
            package_share_dir,
            "data",
            "contour_points.npy"
        )

        if not os.path.exists(file_path):
            raise FileNotFoundError(
                f"Arquivo contour_points.npy não encontrado em: {file_path}"
            )

        points = np.load(file_path)

        if len(points) == 0:
            raise ValueError("O arquivo contour_points.npy está vazio.")

        self.get_logger().info(f"Arquivo de pontos carregado: {file_path}")

        return points.astype(np.float32)

    def split_points_into_strokes(self, points):
        """
        Divide o arquivo de pontos em vários traços.

        O script de visão usa [nan, nan] como separador entre componentes.
        Cada componente será desenhado como um traço separado.
        """
        strokes = []
        current_stroke = []

        for point in points:
            x = point[0]
            y = point[1]

            if np.isnan(x) or np.isnan(y):
                if len(current_stroke) >= 2:
                    strokes.append(np.array(current_stroke, dtype=np.float32))
                current_stroke = []
            else:
                current_stroke.append([x, y])

        if len(current_stroke) >= 2:
            strokes.append(np.array(current_stroke, dtype=np.float32))

        if len(strokes) == 0:
            raise ValueError("Nenhum traço válido foi encontrado no arquivo.")

        return strokes

    def map_strokes_to_turtlesim(self, strokes):
        """
        Mapeia todos os pontos da imagem para o espaço do turtlesim.

        Imagem:
        - x cresce para a direita
        - y cresce para baixo

        Turtlesim:
        - x vai aproximadamente de 0 até 11
        - y vai aproximadamente de 0 até 11
        - y cresce para cima
        """
        all_points = np.vstack(strokes)

        image_x = all_points[:, 0]
        image_y = all_points[:, 1]

        min_x = np.min(image_x)
        max_x = np.max(image_x)
        min_y = np.min(image_y)
        max_y = np.max(image_y)

        if max_x - min_x == 0:
            raise ValueError("Não há variação suficiente no eixo X.")

        if max_y - min_y == 0:
            raise ValueError("Não há variação suficiente no eixo Y.")

        turtle_min = 1.0
        turtle_max = 10.0
        turtle_range = turtle_max - turtle_min

        mapped_strokes = []

        for stroke in strokes:
            x = stroke[:, 0]
            y = stroke[:, 1]

            normalized_x = (x - min_x) / (max_x - min_x)
            normalized_y = (y - min_y) / (max_y - min_y)

            turtle_x = turtle_min + normalized_x * turtle_range
            turtle_y = turtle_max - normalized_y * turtle_range

            mapped = np.column_stack((turtle_x, turtle_y))
            mapped_strokes.append(mapped.astype(np.float32))

        return mapped_strokes

    def filter_strokes_close_points(self, strokes, min_distance=0.035):
        """
        Remove pontos muito próximos dentro de cada traço.

        Distância baixa mantém mais detalhes.
        """
        filtered_strokes = []

        for stroke in strokes:
            if len(stroke) == 0:
                continue

            filtered = [stroke[0]]

            for point in stroke[1:]:
                last_point = filtered[-1]

                distance = math.sqrt(
                    (point[0] - last_point[0]) ** 2 +
                    (point[1] - last_point[1]) ** 2
                )

                if distance >= min_distance:
                    filtered.append(point)

            if len(filtered) >= 2:
                filtered_strokes.append(np.array(filtered, dtype=np.float32))

        if len(filtered_strokes) == 0:
            raise ValueError("Todos os traços foram filtrados. Reduza o min_distance.")

        return filtered_strokes

    def pose_callback(self, msg):
        """
        Atualiza a posição atual da tartaruga.
        """
        self.pose = msg

    def wait_for_services(self):
        """
        Espera os serviços do turtlesim ficarem disponíveis.
        """
        set_pen_ready = self.set_pen_client.wait_for_service(timeout_sec=1.0)
        teleport_ready = self.teleport_client.wait_for_service(timeout_sec=1.0)

        if not set_pen_ready:
            self.get_logger().warn("Serviço /turtle1/set_pen ainda não disponível.")
            return False

        if not teleport_ready:
            self.get_logger().warn("Serviço /turtle1/teleport_absolute ainda não disponível.")
            return False

        return True

    def set_pen(self, r, g, b, width, off):
        """
        Configura a caneta.

        off = 1 desliga.
        off = 0 liga.
        """
        request = SetPen.Request()
        request.r = int(r)
        request.g = int(g)
        request.b = int(b)
        request.width = int(width)
        request.off = int(off)

        self.set_pen_client.call_async(request)

    def teleport(self, x, y, theta=0.0):
        """
        Teleporta a tartaruga para uma posição absoluta.
        """
        request = TeleportAbsolute.Request()
        request.x = float(x)
        request.y = float(y)
        request.theta = float(theta)

        self.teleport_client.call_async(request)

    def prepare_first_stroke(self):
        """
        Prepara a tartaruga para o primeiro traço.
        """
        if not self.wait_for_services():
            return False

        first_stroke = self.strokes[0]
        first_x, first_y = first_stroke[0]

        self.set_pen(0, 0, 0, self.pen_width, 1)
        self.teleport(first_x, first_y, 0.0)
        self.set_pen(255, 255, 255, self.pen_width, 0)

        self.current_stroke_index = 0
        self.current_point_index = 1
        self.started = True

        self.get_logger().info("Tartaruga posicionada no primeiro traço.")
        self.get_logger().info("Iniciando desenho.")

        return True

    def move_to_next_stroke(self):
        """
        Passa para o próximo traço.

        Entre traços:
        - desliga a caneta;
        - teleporta para o início do novo traço;
        - liga a caneta novamente.
        """
        self.current_stroke_index += 1
        self.current_point_index = 0

        if self.current_stroke_index >= len(self.strokes):
            self.stop_turtle()
            self.finished = True
            self.get_logger().info("Desenho finalizado.")
            rclpy.shutdown()
            return

        stroke = self.strokes[self.current_stroke_index]
        first_x, first_y = stroke[0]

        self.set_pen(0, 0, 0, self.pen_width, 1)
        self.teleport(first_x, first_y, 0.0)
        self.set_pen(255, 255, 255, self.pen_width, 0)

        self.current_point_index = 1

        self.get_logger().info(
            f"Iniciando traço {self.current_stroke_index + 1}/{len(self.strokes)}"
        )

    def normalize_angle(self, angle):
        """
        Normaliza um ângulo para o intervalo [-pi, pi].
        """
        while angle > math.pi:
            angle -= 2.0 * math.pi

        while angle < -math.pi:
            angle += 2.0 * math.pi

        return angle

    def control_loop(self):
        """
        Loop principal de controle.

        A tartaruga:
        - gira primeiro para apontar ao próximo ponto;
        - anda apenas quando está alinhada;
        - passa para o próximo ponto ao chegar perto.
        """
        if self.finished:
            return

        if self.pose is None:
            return

        if not self.started:
            self.prepare_first_stroke()
            return

        current_stroke = self.strokes[self.current_stroke_index]

        if self.current_point_index >= len(current_stroke):
            self.move_to_next_stroke()
            return

        target_x, target_y = current_stroke[self.current_point_index]

        dx = target_x - self.pose.x
        dy = target_y - self.pose.y

        distance = math.sqrt(dx ** 2 + dy ** 2)

        if distance < self.distance_tolerance:
            self.current_point_index += 1
            return

        target_angle = math.atan2(dy, dx)
        angle_error = self.normalize_angle(target_angle - self.pose.theta)

        cmd = Twist()

        if abs(angle_error) > 0.45:
            cmd.linear.x = 0.0
            cmd.angular.z = self.angular_gain * angle_error
        else:
            cmd.linear.x = min(
                self.linear_gain * distance,
                self.max_linear_speed
            )
            cmd.angular.z = self.angular_gain * angle_error

        cmd.angular.z = max(
            min(cmd.angular.z, self.max_angular_speed),
            -self.max_angular_speed
        )

        self.cmd_pub.publish(cmd)

    def stop_turtle(self):
        """
        Para a tartaruga.
        """
        cmd = Twist()
        cmd.linear.x = 0.0
        cmd.angular.z = 0.0

        self.cmd_pub.publish(cmd)


def main(args=None):
    rclpy.init(args=args)

    node = TurtleDrawNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.stop_turtle()
    finally:
        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
