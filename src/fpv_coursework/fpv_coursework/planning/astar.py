"""
A* на сітці вартостей (NFR-8: алгоритм вибирається параметрами в YAML).

    planner.algorithm: astar     heuristic_weight 1.0  -> A* (варіант 31)
                       astar     heuristic_weight > 1  -> Weighted A*
                       dijkstra  (вага 0, без евристики)
    planner.neighbors: 4 | 8,  planner.heuristic: manhattan | diagonal

Вартість кроку = довжина кроку (1 або sqrt(2)) x вартість клітинки, в яку входимо.
"""
import heapq
import math

SQRT2 = math.sqrt(2.0)
MOVES_4 = ((1, 0), (-1, 0), (0, 1), (0, -1))
# --- 8 сусідів (не потрібні для варіанта 31; можна видалити разом із позначеним нижче)
MOVES_8 = MOVES_4 + ((1, 1), (1, -1), (-1, 1), (-1, -1))


def manhattan(dc, dr):
    return abs(dc) + abs(dr)


def diagonal(dc, dr):  # 8 сусідів: октильна відстань
    dc, dr = abs(dc), abs(dr)
    return max(dc, dr) + (SQRT2 - 1.0) * min(dc, dr)


HEURISTICS = {'manhattan': manhattan, 'diagonal': diagonal}


class AStarPlanner:
    def __init__(self, neighbors=4, heuristic='manhattan', weight=1.0):
        if (neighbors not in (4, 8) or heuristic not in HEURISTICS or weight < 0
                or (neighbors == 8 and heuristic == 'manhattan' and weight > 0)):  # 8 сусідів
            # манхеттенська переоцінює діагональні кроки -> шлях не оптимальний
            raise ValueError(f'bad planner parameters: {neighbors}, {heuristic}, {weight}')
        self.moves = MOVES_4 if neighbors == 4 else MOVES_8
        self.heuristic = HEURISTICS[heuristic]
        self.weight = float(weight)
        self.name = (f'A*(n={neighbors}, h={heuristic}, w={weight:g})' if weight > 0
                     else f'Dijkstra(n={neighbors})')

    def search(self, cost, start, goal):
        """Шлях клітинок (col, row) від start до goal або None; кількість розгорнутих."""
        height, width = cost.shape
        cost = cost.tolist()  # списки Python читаються швидше за numpy поелементно

        def h(cell):
            return self.weight * self.heuristic(goal[0] - cell[0], goal[1] - cell[1])

        # Черга (f, h, номер, клітинка): при рівній f першими глибші вузли,
        # номер робить порядок детермінованим
        queue = [(h(start), h(start), 0, start)]
        g = {start: 0.0}
        came_from = {}
        closed = set()
        counter = 0
        while queue:
            current = heapq.heappop(queue)[3]
            if current in closed:
                continue
            closed.add(current)
            if current == goal:
                path = [current]
                while path[-1] in came_from:
                    path.append(came_from[path[-1]])
                return path[::-1], len(closed)
            col, row = current
            g_current = g[current]
            for dc, dr in self.moves:
                ncol, nrow = col + dc, row + dr
                if not (0 <= ncol < width and 0 <= nrow < height):
                    continue
                step = cost[nrow][ncol]
                if step == math.inf:
                    continue
                if dc and dr:  # 8 сусідів: не зрізати кут перешкоди
                    if cost[row][ncol] == math.inf or cost[nrow][col] == math.inf:
                        continue
                    step *= SQRT2
                n = (ncol, nrow)
                new_g = g_current + step
                if new_g < g.get(n, math.inf):
                    g[n] = new_g
                    came_from[n] = current
                    counter += 1
                    hn = h(n)
                    heapq.heappush(queue, (new_g + hn, hn, counter, n))
        return None, len(closed)


def create_planner(algorithm='astar', neighbors=4, heuristic='manhattan', heuristic_weight=1.0):
    """Планувальник за параметрами з YAML."""
    if algorithm == 'astar':
        return AStarPlanner(neighbors, heuristic, heuristic_weight)
    if algorithm == 'dijkstra':
        return AStarPlanner(neighbors, heuristic, 0.0)
    raise ValueError(f'unknown algorithm {algorithm!r}, expected astar or dijkstra')
