"""A* (8.2): f = g + w*h, 4 сусіди, h манхеттенська; w: 1 - A*, > 1 - Weighted A*, 0 - Dijkstra."""
import heapq
import itertools
import math

MOVES = ((1, 0), (-1, 0), (0, 1), (0, -1))


def astar(cost, start, goal, weight=1.0):
    """Шлях клітинок (col, row) від start до goal або None; кількість розгорнутих клітинок."""
    height, width = cost.shape
    cost = cost.tolist()  # списки Python читаються швидше за numpy поелементно
    order = itertools.count()

    def h(cell):
        return weight * (abs(goal[0] - cell[0]) + abs(goal[1] - cell[1]))

    # (f, h, номер, клітинка): при рівній f першими ближчі до цілі, номер - детермінований порядок
    queue = [(h(start), h(start), next(order), start)]
    g = {start: 0.0}
    parent = {}
    closed = set()
    while queue:
        cell = heapq.heappop(queue)[3]
        if cell in closed:
            continue
        closed.add(cell)
        if cell == goal:
            path = [cell]
            while path[-1] in parent:
                path.append(parent[path[-1]])
            return path[::-1], len(closed)
        for dc, dr in MOVES:
            col, row = cell[0] + dc, cell[1] + dr
            if not (0 <= col < width and 0 <= row < height):
                continue
            new_g = g[cell] + cost[row][col]   # inf - непрохідна, умова нижче не виконається
            if new_g < g.get((col, row), math.inf):
                g[(col, row)] = new_g
                parent[(col, row)] = cell
                hn = h((col, row))
                heapq.heappush(queue, (new_g + hn, hn, next(order), (col, row)))
    return None, len(closed)
