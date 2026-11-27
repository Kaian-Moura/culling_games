"""Mapa parcial e busca em largura, independentes do ROS para facilitar testes."""

from collections import deque

# Coordenadas são (linha, coluna); os movimentos são absolutos na grade.
DIRECTIONS = {
    'up': (-1, 0), 'down': (1, 0), 'left': (0, -1), 'right': (0, 1),
}
SENSOR_OFFSETS = {
    **DIRECTIONS,
    'up_left': (-1, -1), 'up_right': (-1, 1),
    'down_left': (1, -1), 'down_right': (1, 1),
}


def add(position, offset):
    return position[0] + offset[0], position[1] + offset[1]


class Explorer:
    """Guarda apenas células observadas e planeja sobre espaços conhecidos."""

    def __init__(self, rows, cols, start):
        if rows <= 0 or cols <= 0 or not (0 <= start[0] < rows and 0 <= start[1] < cols):
            raise ValueError('Dimensões ou posição inicial inválidas')
        self.rows, self.cols = rows, cols
        self.position = start
        self.initial_position = start
        self.cells = {start: 'f'}
        self.goal = None
        self.history = [start]

    def inside(self, pos):
        return 0 <= pos[0] < self.rows and 0 <= pos[1] < self.cols

    def observe(self, readings):
        for name, offset in SENSOR_OFFSETS.items():
            pos = add(self.position, offset)
            value = readings[name]
            if self.inside(pos) and value in ('b', 'f', 't'):
                self.cells[pos] = value
                if value == 't':
                    self.goal = pos

    def record_move(self, pos):
        self.position = pos
        # Preserve o alvo no mapa mesmo depois de o robô ocupar essa célula.
        self.cells[pos] = 't' if pos == self.goal else 'f'
        self.history.append(pos)

    def plan(self):
        """Retorna ações até alvo conhecido ou fronteira conhecida mais próxima.

        None significa que não há alvo alcançável nem fronteiras a explorar.
        Uma fronteira é uma célula livre conhecida adjacente a uma desconhecida.
        """
        queue = deque([self.position])
        previous = {self.position: None}
        frontier = None
        while queue:
            current = queue.popleft()
            if current == self.goal:
                return self._path(previous, current), 'alvo'
            if frontier is None and any(
                self.inside(add(current, offset)) and add(current, offset) not in self.cells
                for offset in DIRECTIONS.values()
            ):
                frontier = current
            for direction, offset in DIRECTIONS.items():
                neighbor = add(current, offset)
                if neighbor not in previous and self.cells.get(neighbor) in ('f', 't'):
                    previous[neighbor] = (current, direction)
                    queue.append(neighbor)
        if frontier is not None:
            return self._path(previous, frontier), 'fronteira'
        return None, 'sem caminho'

    def _path(self, previous, end):
        path = []
        while previous[end] is not None:
            end, direction = previous[end]
            path.append(direction)
        return list(reversed(path))

    def grid(self):
        return [[self.cells.get((row, col), '?') for col in range(self.cols)]
                for row in range(self.rows)]


def shortest_path(cells, start, goal, allow_target=True):
    """Menor rota em passos por células conhecidas; None se não alcançável."""
    if goal is None:
        return None
    allowed = ('f', 't') if allow_target else ('f',)
    if cells.get(start) not in allowed or cells.get(goal) not in allowed:
        return None
    queue = deque([start])
    previous = {start: None}
    while queue:
        current = queue.popleft()
        if current == goal:
            actions = []
            while previous[current] is not None:
                current, direction = previous[current]
                actions.append(direction)
            return list(reversed(actions))
        for direction, offset in DIRECTIONS.items():
            neighbor = add(current, offset)
            if neighbor not in previous and cells.get(neighbor) in allowed:
                previous[neighbor] = (current, direction)
                queue.append(neighbor)
    return None


def frontier_path(explorer):
    """Rota para fronteira mais próxima, sem entrar no alvo e encerrar o jogo."""
    queue = deque([explorer.position])
    previous = {explorer.position: None}
    while queue:
        current = queue.popleft()
        if any(explorer.inside(add(current, offset))
               and add(current, offset) not in explorer.cells
               for offset in DIRECTIONS.values()):
            return explorer._path(previous, current)
        for direction, offset in DIRECTIONS.items():
            neighbor = add(current, offset)
            if neighbor not in previous and explorer.cells.get(neighbor) == 'f':
                previous[neighbor] = (current, direction)
                queue.append(neighbor)
    return None
