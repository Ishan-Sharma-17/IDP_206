"""Node graph of the arena map.

Each red dot is a node. Edges are (start, destination, heading) where heading is
the direction travelled from start to destination:
    0 = North, 1 = East, 2 = South, 3 = West

Naming note: the map labels two different dots "S1" and two "S2" (the start box
corners and the right-hand column junctions for loading areas 3/4). The right-hand
column ones are renamed here to BS1 / BS2 to keep node names unique.
"""

from collections import deque

def create_graph():
    NORTH, EAST, SOUTH, WEST = 0, 1, 2, 3
    OPPOSITE = {NORTH: SOUTH, SOUTH: NORTH, EAST: WEST, WEST: EAST}

    # One direction of each physical line; the reverse is generated automatically.
    _BASE_EDGES = [
        # ---- Left column (top -> bottom) ----
        ("AE", "A6", SOUTH),
        ("A6", "A5", SOUTH),
        ("A5", "A4", SOUTH),
        ("A4", "A3", SOUTH),
        ("A3", "A2", SOUTH),
        ("A2", "A1", SOUTH),
        ("A1", "N2", SOUTH),
        ("N2", "N1", SOUTH),
        ("N1", "AC", SOUTH),

        # ---- Rack A shelves (left column -> rack A loading point) ----
        ("A6", "A6L", EAST),
        ("A5", "A5L", EAST),
        ("A4", "A4L", EAST),
        ("A3", "A3L", EAST),
        ("A2", "A2L", EAST),
        ("A1", "A1L", EAST),

        # ---- Loading areas 1 & 2 ----
        ("N2", "NL2", EAST),
        ("N1", "NL1", EAST),

        # ---- Centre column (top -> bottom) ----
        ("CE", "C6", SOUTH),
        ("C6", "C5", SOUTH),
        ("C5", "C4", SOUTH),
        ("C4", "C3", SOUTH),
        ("C3", "C2", SOUTH),
        ("C2", "C1", SOUTH),
        ("C1", "SC", SOUTH),

        # ---- Centre rows: AxU -> Cx -> BxU ----
        ("A6U", "C6", EAST), ("C6", "B6U", EAST),
        ("A5U", "C5", EAST), ("C5", "B5U", EAST),
        ("A4U", "C4", EAST), ("C4", "B4U", EAST),
        ("A3U", "C3", EAST), ("C3", "B3U", EAST),
        ("A2U", "C2", EAST), ("C2", "B2U", EAST),
        ("A1U", "C1", EAST), ("C1", "B1U", EAST),

        # ---- Rack B shelves (rack B loading point -> right column) ----
        ("B6L", "B6", EAST),
        ("B5L", "B5", EAST),
        ("B4L", "B4", EAST),
        ("B3L", "B3", EAST),
        ("B2L", "B2", EAST),
        ("B1L", "B1", EAST),

        # ---- Right column (top -> bottom) ----
        ("BE", "B6", SOUTH),
        ("B6", "B5", SOUTH),
        ("B5", "B4", SOUTH),
        ("B4", "B3", SOUTH),
        ("B3", "B2", SOUTH),
        ("B2", "B1", SOUTH),
        ("B1", "BS2", SOUTH),
        ("BS2", "BS1", SOUTH),
        ("BS1", "BC", SOUTH),

        # ---- Loading areas 3 & 4 ----
        ("SL2", "BS2", EAST),
        ("SL1", "BS1", EAST),

        # ---- Bottom corridor (left -> right) ----
        ("AC", "SA", EAST),
        ("SA", "S", EAST),
        ("S", "SB", EAST),
        ("SB", "BC", EAST),

        # ---- Start / finish box ----
        ("S2", "SC", EAST),
        ("SC", "S3", EAST),
        ("S2", "SA", SOUTH),
        ("SA", "S1", SOUTH),
        ("S3", "SB", SOUTH),
        ("SB", "S4", SOUTH),
        ("S1", "S4", EAST),
        ("SC", "S", SOUTH),
    ]

    # Full edge list including 'going backwards'
    EDGES = _BASE_EDGES + [(b, a, OPPOSITE[h]) for a, b, h in _BASE_EDGES]

    # Create the actual graph from the edges
    GRAPH: dict[str, list[tuple[str, int]]] = {}
    for _a, _b, _h in EDGES:
        GRAPH.setdefault(_a, []).append((_b, _h))
        GRAPH.setdefault(_b, [])

    # for node in GRAPH:
    #     print("source:", node, "\ndestionations:", GRAPH[node], "\n")

    return GRAPH

def find_path(graph, source, dest):
    if source == dest:
        return [source], []

    parent = {source: None}
    q = deque([source], len(graph))  # MicroPython requires maxlen; the queue never holds more than every node

    while q:
        node = q.popleft()
        for next_node, h in graph[node]:
            if next_node in parent:
                continue
            parent[next_node] = (node, h)
            if next_node == dest:
                nodes, headings = [dest], []
                current = dest
                while parent[current] is not None:
                    prev, prev_heading = parent[current]
                    nodes.append(prev)
                    headings.append(prev_heading)
                    current = prev
                return nodes[::-1], headings[::-1]
            q.append(next_node)

    return None

def main():
    GRAPH = create_graph()
    turn = 0
    right_turn, left_turn = False, False

    while True:
        if (right_turn):
            turn = (turn + 1) % 4
        elif (left_turn):
            turn = (turn - 1) % 4

if __name__ == "__main__":
    main()
