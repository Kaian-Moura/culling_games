"""Navegação autônoma com sensores locais, mapa parcial e busca em largura."""

import json
import time
from pathlib import Path

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from cg_interfaces.msg import RobotSensors
from cg_interfaces.srv import GetMap, MoveCmd

from .planner import DIRECTIONS, SENSOR_OFFSETS, Explorer, add


class Navigator(Node):
    def __init__(self):
        super().__init__('maze_navigator')
        self.declare_parameter('map_file', 'mapa_explorado.json')
        self.map_client = self.create_client(GetMap, '/get_map')
        self.move_client = self.create_client(MoveCmd, '/move_command')
        self.create_subscription(RobotSensors, '/culling_games/robot_sensors',
                                 self.on_sensor, qos_profile_sensor_data)
        self.create_timer(0.1, self.tick)
        self.explorer = None
        self.latest_sensor = None
        self.sensor_after = float('inf')
        self.pending = False
        self.done = False
        self.failed = False
        self.get_logger().info('Aguardando serviços e sensores do simulador...')

    def on_sensor(self, msg):
        # Após cada resposta de movimento, ignoramos mensagens por um curto período
        # para não associar uma leitura antiga à nova posição.
        if time.monotonic() >= self.sensor_after:
            self.latest_sensor = {name: getattr(msg, name) for name in SENSOR_OFFSETS}

    def tick(self):
        if self.done or self.pending:
            return
        if self.explorer is None:
            if self.map_client.service_is_ready() and self.move_client.service_is_ready():
                self.pending = True
                future = self.map_client.call_async(GetMap.Request())
                future.add_done_callback(self.on_initial_map)
            return
        if self.latest_sensor is None:
            return
        readings, self.latest_sensor = self.latest_sensor, None
        self.explorer.observe(readings)
        path, reason = self.explorer.plan()
        if path is None:
            self.finish('Sem caminho conhecido ou fronteiras alcançáveis; alvo não encontrado.', True)
        elif not path:
            self.finish('Não foi possível avançar a partir da posição atual.', True)
        else:
            direction = path[0]
            self.get_logger().info(
                f'Posição {self.explorer.position}: próximo passo {direction} '
                f'(planejamento até {reason}; {len(path)} passo(s)).')
            request = MoveCmd.Request()
            request.direction = direction
            self.pending = True
            future = self.move_client.call_async(request)
            future.add_done_callback(lambda result: self.on_move(result, direction))

    def on_initial_map(self, future):
        self.pending = False
        try:
            response = future.result()
            rows, cols = response.occupancy_grid_shape
            grid = response.occupancy_grid_flattened
            if len(grid) != rows * cols or grid.count('r') != 1:
                raise ValueError('Mapa inicial sem exatamente um robô ou com tamanho inválido')
            index = grid.index('r')
            self.explorer = Explorer(rows, cols, (index // cols, index % cols))
        except Exception as exc:
            self.finish(f'Não foi possível obter a posição inicial: {exc}', True)
            return
        self.sensor_after = time.monotonic()
        self.get_logger().info(f'Posição inicial {self.explorer.position}; grade {rows}x{cols}.')

    def on_move(self, future, direction):
        self.pending = False
        try:
            response = future.result()
            actual = tuple(int(value) for value in response.robot_pos)
            expected = add(self.explorer.position, DIRECTIONS[direction])
            if not response.success or actual != expected:
                self.finish(f'Movimento {direction} falhou ou posição inesperada: '
                            f'esperada {expected}, recebida {actual}.', True)
                return
            self.explorer.record_move(actual)
            if actual == tuple(response.target_pos):
                self.finish(f'Alvo alcançado em {actual}, após '
                            f'{len(self.explorer.history) - 1} movimentos.')
                return
            self.latest_sensor = None
            self.sensor_after = time.monotonic() + 0.15
        except Exception as exc:
            self.finish(f'Erro no serviço de movimento: {exc}', True)

    def finish(self, message, failed=False):
        self.failed = failed
        self.done = True
        (self.get_logger().error if failed else self.get_logger().info)(message)
        if self.explorer is None:
            return
        data = {
            'resultado': message,
            'posicao_inicial_linha_coluna': self.explorer.initial_position,
            'posicao_final_linha_coluna': self.explorer.position,
            'alvo_observado_linha_coluna': self.explorer.goal,
            'movimentos': len(self.explorer.history) - 1,
            'trajeto_linha_coluna': self.explorer.history,
            'legenda': {'?': 'desconhecido', 'f': 'livre', 'b': 'parede', 't': 'alvo'},
            'mapa': self.explorer.grid(),
        }
        try:
            path = Path(self.get_parameter('map_file').value).expanduser()
            path.write_text(json.dumps(data, ensure_ascii=False, indent=2) + '\n', encoding='utf-8')
            self.get_logger().info(f'Mapa parcial e trajeto salvos em {path.resolve()}')
        except (OSError, TypeError, ValueError) as exc:
            self.failed = True
            self.get_logger().error(f'Não foi possível salvar o mapa: {exc}')


def main(args=None):
    rclpy.init(args=args)
    node = Navigator()
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.2)
    except KeyboardInterrupt:
        node.finish('Navegação interrompida pelo usuário.', True)
    finally:
        failed = node.failed
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    if failed:
        raise SystemExit(1)
