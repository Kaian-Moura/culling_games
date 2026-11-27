"""Testes da exploração usando os labirintos reais, sem depender do ROS."""

import csv
import unittest
from pathlib import Path

from cg_teleop.planner import DIRECTIONS, SENSOR_OFFSETS, Explorer, add


MAPS = Path(__file__).resolve().parents[2] / 'cg' / 'maps'


def simulate(grid):
    rows, cols = len(grid), len(grid[0])
    start = next((r, c) for r in range(rows) for c in range(cols) if grid[r][c] == 'r')
    goal = next((r, c) for r in range(rows) for c in range(cols) if grid[r][c] == 't')
    explorer = Explorer(rows, cols, start)
    for _ in range(rows * cols * 20):
        r, c = explorer.position
        readings = {}
        for name, (dr, dc) in SENSOR_OFFSETS.items():
            nr, nc = r + dr, c + dc
            readings[name] = grid[nr][nc] if 0 <= nr < rows and 0 <= nc < cols else 'b'
        explorer.observe(readings)
        path, _ = explorer.plan()
        if path is None:
            return explorer, False
        if not path:
            raise AssertionError('fronteira sem movimento possível')
        pos = add(explorer.position, DIRECTIONS[path[0]])
        if grid[pos[0]][pos[1]] == 'b':
            raise AssertionError('planejou movimento contra parede')
        explorer.record_move(pos)
        if pos == goal:
            return explorer, True
    raise AssertionError('exploração excedeu limite de passos')


class PlannerTests(unittest.TestCase):
    def test_all_provided_maps(self):
        paths = sorted(MAPS.glob('*.csv'))
        self.assertTrue(paths, 'Nenhum mapa CSV foi encontrado')
        for path in paths:
            with self.subTest(map=path.name), path.open(newline='') as file:
                explorer, reached = simulate(list(csv.reader(file)))
                self.assertTrue(reached, path.name)
                self.assertEqual(explorer.position, explorer.goal)
                self.assertEqual(explorer.cells[explorer.goal], 't')

    def test_unreachable_goal_terminates(self):
        grid = [list(row) for row in ('bbbbb', 'brbtb', 'bfbfb', 'bbbbb')]
        explorer, reached = simulate(grid)
        self.assertFalse(reached)
        self.assertIsNone(explorer.goal)

    def test_reachable_goal_takes_shortest_known_path(self):
        explorer = Explorer(3, 5, (1, 0))
        explorer.cells = {(r, c): 'f' for r in range(3) for c in range(5)}
        explorer.cells[(1, 1)] = 'b'
        explorer.goal = (1, 2)
        explorer.cells[explorer.goal] = 't'
        path, reason = explorer.plan()
        self.assertEqual(reason, 'alvo')
        self.assertEqual(len(path), 4)

    def test_unknown_cells_are_not_used_as_shortcuts(self):
        explorer = Explorer(3, 5, (1, 0))
        explorer.cells.update({(0, c): 'f' for c in range(3)})
        explorer.cells[(1, 2)] = 't'
        explorer.goal = (1, 2)
        path, reason = explorer.plan()
        self.assertEqual(reason, 'alvo')
        self.assertEqual(path, ['up', 'right', 'right', 'down'])


if __name__ == '__main__':
    unittest.main()
