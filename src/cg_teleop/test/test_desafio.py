"""A rota do mapa observado deve reproduzir a rota ótima em cada labirinto."""

import csv
import unittest
from pathlib import Path

from cg_teleop.planner import (DIRECTIONS, SENSOR_OFFSETS, Explorer, add,
                               frontier_path, shortest_path)

MAPS = Path(__file__).resolve().parents[2] / 'cg' / 'maps'


def verify_both_stages(grid):
    rows, cols = len(grid), len(grid[0])
    start = next((r, c) for r in range(rows) for c in range(cols) if grid[r][c] == 'r')
    target = next((r, c) for r in range(rows) for c in range(cols) if grid[r][c] == 't')
    full = {(r, c): grid[r][c] for r in range(rows) for c in range(cols)}
    full[start] = 'f'
    reference = shortest_path(full, start, target)
    if reference is None:
        raise AssertionError('alvo inacessível no mapa completo')
    explorer = Explorer(rows, cols, start)
    for _ in range(rows * cols * 30):
        r, c = explorer.position
        readings = {}
        for name, (dr, dc) in SENSOR_OFFSETS.items():
            nr, nc = r + dr, c + dc
            readings[name] = grid[nr][nc] if 0 <= nr < rows and 0 <= nc < cols else 'b'
        explorer.observe(readings)
        recovered = shortest_path(explorer.cells, start, explorer.goal)
        if explorer.goal == target and recovered == reference:
            break
        path = frontier_path(explorer)
        if not path:
            raise AssertionError('fronteiras esgotadas antes de recuperar a rota ótima')
        pos = add(explorer.position, DIRECTIONS[path[0]])
        if grid[pos[0]][pos[1]] in ('b', 't'):
            raise AssertionError('exploração atravessou parede ou entrou cedo no alvo')
        explorer.record_move(pos)
    else:
        raise AssertionError('limite de exploração excedido')
    back = shortest_path(explorer.cells, explorer.position, start, allow_target=False)
    if back is None:
        raise AssertionError('não foi possível retornar à posição inicial')
    for direction in back:
        explorer.record_move(add(explorer.position, DIRECTIONS[direction]))
    for direction in recovered:
        pos = add(explorer.position, DIRECTIONS[direction])
        if grid[pos[0]][pos[1]] == 'b':
            raise AssertionError('rota reconstruída colide com parede')
        explorer.record_move(pos)
    if explorer.position != target:
        raise AssertionError('rota reconstruída não alcança o alvo')
    return reference, recovered


class ChallengeTests(unittest.TestCase):
    def test_all_maps_reproduce_exact_route(self):
        paths = sorted(MAPS.glob('*.csv'))
        self.assertTrue(paths)
        for path in paths:
            with self.subTest(map=path.name), path.open(newline='') as file:
                reference, reconstructed = verify_both_stages(list(csv.reader(file)))
                self.assertEqual(reference, reconstructed)

    def test_no_path_to_target(self):
        cells = {(0, 0): 'f', (0, 1): 'b', (0, 2): 't'}
        self.assertIsNone(shortest_path(cells, (0, 0), (0, 2)))

    def test_shortest_route_and_tie_break(self):
        cells = {(r, c): 'f' for r in range(3) for c in range(3)}
        cells[(1, 1)] = 'b'
        cells[(1, 2)] = 't'
        self.assertEqual(shortest_path(cells, (1, 0), (1, 2)),
                         ['up', 'right', 'right', 'down'])

    def test_frontier_does_not_cross_target(self):
        explorer = Explorer(1, 3, (0, 0))
        explorer.cells[(0, 1)] = 't'
        explorer.goal = (0, 1)
        self.assertIsNone(frontier_path(explorer))


if __name__ == '__main__':
    unittest.main()
