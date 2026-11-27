"""Duas etapas: rota ótima com mapa e prova usando mapa obtido por sensores."""

import json
import time
from pathlib import Path

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from cg_interfaces.msg import RobotSensors
from cg_interfaces.srv import GetMap, MoveCmd

from .planner import DIRECTIONS, SENSOR_OFFSETS, Explorer, add, frontier_path, shortest_path


class Challenge(Node):
    def __init__(self):
        super().__init__('desafio_navegacao')
        self.declare_parameter('etapa', 'rota')
        self.declare_parameter('rota_file', 'rota_otima.json')
        self.declare_parameter('mapa_file', 'comprovacao_mapa.json')
        self.stage = self.get_parameter('etapa').value
        if self.stage not in ('rota', 'mapeamento'):
            raise ValueError('etapa deve ser rota ou mapeamento')
        self.map_client = self.create_client(GetMap, '/get_map')
        self.move_client = self.create_client(MoveCmd, '/move_command')
        self.create_subscription(RobotSensors, '/culling_games/robot_sensors',
                                 self.on_sensor, qos_profile_sensor_data)
        self.create_timer(0.1, self.tick)
        self.explorer = None
        self.reference = None
        self.expected_goal = None
        self.sensor_after = float('inf')
        self.latest_sensor = None
        self.pending = False
        self.done = False
        self.failed = False
        self.phase = 'inicializacao'
        self.route = []
        self.route_index = 0
        self.replay_start_index = None
        self.get_logger().info(f'Etapa {self.stage}: aguardando o simulador...')

    def on_sensor(self, msg):
        if time.monotonic() >= self.sensor_after:
            self.latest_sensor = {name: getattr(msg, name) for name in SENSOR_OFFSETS}

    def tick(self):
        if self.done or self.pending:
            return
        if self.explorer is None:
            if self.map_client.service_is_ready() and self.move_client.service_is_ready():
                self.pending = True
                future = self.map_client.call_async(GetMap.Request())
                future.add_done_callback(self.initial_map)
            return
        if self.phase == 'rota_otima':
            self.move(self.route[self.route_index])
            return
        if self.latest_sensor is None:
            return
        readings, self.latest_sensor = self.latest_sensor, None
        self.explorer.observe(readings)
        if self.phase == 'exploracao':
            # A referência só serve para comparar a rota reconstruída, nunca
            # escolhe qual fronteira explorar ou fornece células ao mapa.
            reconstructed = shortest_path(self.explorer.cells, self.explorer.initial_position,
                                          self.explorer.goal)
            if (self.explorer.goal == self.expected_goal and reconstructed == self.reference):
                self.route = reconstructed
                self.phase = 'retorno'
                self.get_logger().info('O mapa reproduz a rota ótima. Voltando ao início.')
            else:
                path = frontier_path(self.explorer)
                if not path:
                    self.finish('Fronteiras esgotadas sem reproduzir a rota de referência.', True)
                    return
                self.move(path[0])
                return
        if self.phase == 'retorno':
            path = shortest_path(self.explorer.cells, self.explorer.position,
                                 self.explorer.initial_position, allow_target=False)
            if path is None:
                self.finish('Não foi possível retornar ao início pelo mapa observado.', True)
                return
            if path:
                self.move(path[0])
                return
            self.phase = 'reproducao'
            self.replay_start_index = len(self.explorer.history) - 1
            self.route_index = 0
            self.get_logger().info('No início: reproduzindo a rota calculada pelo mapa observado.')
        if self.phase == 'reproducao':
            if self.route_index >= len(self.route):
                self.finish('Rota terminou sem confirmação de chegada ao alvo.', True)
                return
            self.move(self.route[self.route_index])

    def initial_map(self, future):
        self.pending = False
        try:
            response = future.result()
            rows, cols = (int(n) for n in response.occupancy_grid_shape)
            grid = list(response.occupancy_grid_flattened)
            if len(grid) != rows * cols or grid.count('r') != 1:
                raise ValueError('Grade inválida ou sem exatamente um robô')
            index = grid.index('r')
            start = (index // cols, index % cols)
            self.explorer = Explorer(rows, cols, start)
            if self.stage == 'rota':
                if grid.count('t') != 1:
                    raise ValueError('Grade deve conter exatamente um alvo')
                target_index = grid.index('t')
                self.expected_goal = (target_index // cols, target_index % cols)
                cells = {(r, c): grid[r * cols + c] for r in range(rows) for c in range(cols)}
                cells[start] = 'f'
                self.route = shortest_path(cells, start, self.expected_goal)
                if not self.route:
                    raise ValueError('Não existe rota até o alvo')
                self.explorer.goal = self.expected_goal
                self.phase = 'rota_otima'
                self.get_logger().info(f'Rota ótima: {len(self.route)} passos; início {start}, '
                                       f'alvo {self.expected_goal}.')
            else:
                # Não usamos paredes ou alvo da resposta: o mapa começa desconhecido.
                reference = json.loads(Path(self.get_parameter('rota_file').value).read_text(
                    encoding='utf-8'))
                if tuple(reference['inicio']) != start:
                    raise ValueError('Posição inicial diferente da etapa 1; reinicie o mesmo mapa')
                self.reference = reference['rota']
                self.expected_goal = tuple(reference['alvo'])
                if not isinstance(self.reference, list) or not self.reference:
                    raise ValueError('Rota de referência vazia ou inválida')
                pos = start
                for direction in self.reference:
                    if direction not in DIRECTIONS:
                        raise ValueError('Direção inválida no arquivo de referência')
                    pos = add(pos, DIRECTIONS[direction])
                if pos != self.expected_goal:
                    raise ValueError('Rota de referência não termina no alvo informado')
                self.phase = 'exploracao'
                self.sensor_after = time.monotonic()
                self.get_logger().info(f'Explorando a partir de {start}; grade {rows}x{cols}.')
        except Exception as exc:
            self.finish(f'Falha na inicialização: {exc}', True)

    def move(self, direction):
        self.pending = True
        request = MoveCmd.Request()
        request.direction = direction
        future = self.move_client.call_async(request)
        future.add_done_callback(lambda result: self.on_move(result, direction))

    def on_move(self, future, direction):
        self.pending = False
        try:
            response = future.result()
            actual = tuple(int(n) for n in response.robot_pos)
            expected = add(self.explorer.position, DIRECTIONS[direction])
            if not response.success or actual != expected:
                self.finish(f'Movimento {direction} falhou: esperado {expected}, recebido {actual}.', True)
                return
            self.explorer.record_move(actual)
            if len(self.explorer.history) % 20 == 1:
                self.get_logger().info(f'Fase {self.phase}: posição {actual}; '
                                       f'{len(self.explorer.history) - 1} movimentos no total.')
            if self.phase in ('rota_otima', 'reproducao'):
                self.route_index += 1
            reached = actual == tuple(int(n) for n in response.target_pos)
            if reached:
                if (self.phase not in ('rota_otima', 'reproducao')
                        or actual != self.expected_goal or self.route_index != len(self.route)):
                    self.finish('Alvo alcançado inesperadamente; comprovação incompleta.', True)
                else:
                    self.finish(f'Alvo alcançado em {actual}; rota com {len(self.route)} passos.')
                return
            if self.phase == 'rota_otima' and self.route_index == len(self.route):
                self.finish('A rota terminou sem o simulador confirmar o alvo.', True)
                return
            self.latest_sensor = None
            self.sensor_after = time.monotonic() + 0.15
        except Exception as exc:
            self.finish(f'Erro ao executar movimento: {exc}', True)

    def finish(self, message, failed=False):
        self.done, self.failed = True, failed
        (self.get_logger().error if failed else self.get_logger().info)(message)
        if failed or self.explorer is None:
            return
        if self.stage == 'rota':
            data = {'inicio': self.explorer.initial_position, 'alvo': self.expected_goal,
                    'passos': len(self.route), 'rota': self.route,
                    'trajeto': self.explorer.history}
            filename = self.get_parameter('rota_file').value
        else:
            data = {'inicio': self.explorer.initial_position, 'alvo': self.expected_goal,
                    'rota_parte_1': self.reference, 'rota_calculada_no_mapa': self.route,
                    'rotas_iguais': self.route == self.reference,
                    'passos_rota': len(self.route),
                    'trajeto_total': self.explorer.history,
                    'indice_inicio_reproducao': self.replay_start_index,
                    'trajeto_reproducao': self.explorer.history[self.replay_start_index:],
                    'legenda': {'?': 'desconhecido', 'f': 'livre', 'b': 'parede', 't': 'alvo'},
                    'mapa': self.explorer.grid()}
            filename = self.get_parameter('mapa_file').value
        try:
            output = Path(filename).expanduser()
            output.write_text(json.dumps(data, ensure_ascii=False, indent=2) + '\n', encoding='utf-8')
            self.get_logger().info(f'Resultado salvo em {output.resolve()}')
        except (OSError, TypeError, ValueError) as exc:
            self.failed = True
            self.get_logger().error(f'Não foi possível salvar o resultado: {exc}')


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = Challenge()
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.2)
    except KeyboardInterrupt:
        if node is not None:
            node.finish('Interrompido pelo usuário.', True)
    finally:
        failed = node is None or node.failed
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    if failed:
        raise SystemExit(1)
