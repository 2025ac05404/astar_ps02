"""
BITS Pilani WILP - MTech AIML - AIMLCZG557 - Assignment 1 - PS02
Warehouse Robot Energy-Efficient Navigation using A* search.

Reads  : inputPS02.txt   (current working directory)
Writes : outputPS02.txt  (current working directory)

Model
-----
Directed weighted graph. State = node, action = move along a directed edge,
step cost = positive integer energy, goal test = (node == GOAL) applied when a
node is SELECTED from the frontier, f(n) = g(n) + h(n) with supplied h(n).
"""

import heapq
import sys

INPUT_FILE = "inputPS02.txt"
OUTPUT_FILE = "outputPS02.txt"


class InputError(Exception):
    """Raised for missing files, malformed records or invalid graph data."""


# --------------------------------------------------------------------------
# Parsing / validation
# --------------------------------------------------------------------------
def _parse_int(token, what, line_no, minimum=None):
    """Convert token to int (no floats) or raise InputError."""
    try:
        value = int(token)
    except (ValueError, TypeError):
        raise InputError("Line %d: %s must be an integer, got '%s'."
                         % (line_no, what, token))
    if minimum is not None and value < minimum:
        raise InputError("Line %d: %s must be >= %d, got %d."
                         % (line_no, what, minimum, value))
    return value


def read_input(path):
    """
    Read and validate the input file.
    Returns (nodes, graph, start, goal, h) where graph maps
    node -> list of (neighbour, cost).
    """
    try:
        with open(path, "r", encoding="utf-8") as fh:
            raw = fh.read().splitlines()
    except UnicodeError as exc:
        raise InputError("Invalid UTF-8 in '%s': %s" % (path, exc))
    except FileNotFoundError:
        raise InputError("Input file '%s' not found." % path)
    except OSError as exc:
        raise InputError("Cannot read '%s': %s" % (path, exc))

    # Keep (line_number, tokens) for non-blank lines only.
    lines = [(i + 1, ln.split()) for i, ln in enumerate(raw) if ln.strip()]
    pos = 0

    def next_line(expected):
        nonlocal pos
        if pos >= len(lines):
            raise InputError("Unexpected end of file while reading %s." % expected)
        item = lines[pos]
        pos += 1
        return item

    # NODES N
    ln, tok = next_line("NODES header")
    if len(tok) != 2 or tok[0] != "NODES":
        raise InputError("Line %d: expected 'NODES N'." % ln)
    n = _parse_int(tok[1], "node count", ln, 1)

    # node identifiers
    ln, tok = next_line("node list")
    if len(tok) != n:
        raise InputError("Line %d: expected %d node identifiers, found %d."
                         % (ln, n, len(tok)))
    if len(set(tok)) != n:
        raise InputError("Line %d: node identifiers must be distinct." % ln)
    nodes = list(tok)
    node_set = set(nodes)

    # EDGES M
    ln, tok = next_line("EDGES header")
    if len(tok) != 2 or tok[0] != "EDGES":
        raise InputError("Line %d: expected 'EDGES M'." % ln)
    m = _parse_int(tok[1], "edge count", ln, 0)

    graph = {v: [] for v in nodes}
    seen = set()
    for _ in range(m):
        ln, tok = next_line("edge record")
        if len(tok) != 3:
            raise InputError("Line %d: edge must be 'node1 node2 cost'." % ln)
        u, v, c = tok
        if u not in node_set or v not in node_set:
            raise InputError("Line %d: edge uses unlisted node ('%s', '%s')."
                             % (ln, u, v))
        if u == v:
            raise InputError("Line %d: self-loop on '%s' is not allowed." % (ln, u))
        cost = _parse_int(c, "edge cost", ln, 1)
        if (u, v) in seen:
            raise InputError("Line %d: duplicate edge %s -> %s." % (ln, u, v))
        seen.add((u, v))
        graph[u].append((v, cost))

    # START / GOAL
    ln, tok = next_line("START record")
    if len(tok) != 2 or tok[0] != "START":
        raise InputError("Line %d: expected 'START node'." % ln)
    start = tok[1]
    if start not in node_set:
        raise InputError("Line %d: START '%s' is not a listed node." % (ln, start))

    ln, tok = next_line("GOAL record")
    if len(tok) != 2 or tok[0] != "GOAL":
        raise InputError("Line %d: expected 'GOAL node'." % ln)
    goal = tok[1]
    if goal not in node_set:
        raise InputError("Line %d: GOAL '%s' is not a listed node." % (ln, goal))

    # HEURISTICS N
    ln, tok = next_line("HEURISTICS header")
    if len(tok) != 2 or tok[0] != "HEURISTICS":
        raise InputError("Line %d: expected 'HEURISTICS N'." % ln)
    hn = _parse_int(tok[1], "heuristic count", ln, 0)
    if hn != n:
        raise InputError("Line %d: heuristic count (%d) must equal node count (%d)."
                         % (ln, hn, n))
    h = {}
    for _ in range(hn):
        ln, tok = next_line("heuristic record")
        if len(tok) != 2:
            raise InputError("Line %d: heuristic must be 'node value'." % ln)
        if tok[0] not in node_set:
            raise InputError("Line %d: heuristic for unlisted node '%s'."
                             % (ln, tok[0]))
        if tok[0] in h:
            raise InputError("Line %d: duplicate heuristic for '%s'." % (ln, tok[0]))
        h[tok[0]] = _parse_int(tok[1], "heuristic value", ln, 0)
    if h[goal] != 0:
        raise InputError("h(GOAL) must be 0, got %d." % h[goal])

    # Consistency is checked only along permitted directed edges.
    for u, neighbours in graph.items():
        for v, cost in neighbours:
            if h[u] > cost + h[v]:
                raise InputError("Inconsistent heuristic on %s -> %s: %d > %d + %d."
                                 % (u, v, h[u], cost, h[v]))

    if pos != len(lines):
        raise InputError("Line %d: unexpected extra input record." % lines[pos][0])

    return nodes, graph, start, goal, h


# --------------------------------------------------------------------------
# A* search
# --------------------------------------------------------------------------
def a_star(graph, start, goal, h):
    """
    A* with f(n) = g(n) + h(n).
    Returns (path_list, total_cost) or (None, -1) if goal unreachable.
    """
    g = {start: 0}                 # best known cost-to-reach
    parent = {start: None}         # predecessor on best known route
    counter = 0                    # insertion order -> consistent tie-breaking
    # heap entries: (f, h, counter, g_at_push, node)
    frontier = [(g[start] + h[start], h[start], counter, 0, start)]

    while frontier:
        _, _, _, g_pushed, node = heapq.heappop(frontier)

        if g_pushed > g[node]:     # stale entry: a cheaper route was found later
            continue

        if node == goal:           # goal test on selection for expansion
            path = []
            cur = node
            while cur is not None:
                path.append(cur)
                cur = parent[cur]
            path.reverse()
            return path, g[node]

        for nbr, cost in graph[node]:
            new_g = g[node] + cost
            if nbr not in g or new_g < g[nbr]:
                g[nbr] = new_g
                parent[nbr] = node
                counter += 1
                heapq.heappush(frontier,
                               (new_g + h[nbr], h[nbr], counter, new_g, nbr))

    return None, -1


# --------------------------------------------------------------------------
# Output
# --------------------------------------------------------------------------
def write_output(path, route, cost):
    """Write the three required fields, nothing else."""
    if route is None:
        content = "STATUS: FAILURE\nPATH: NONE\nTOTAL_COST: -1\n"
    else:
        content = "STATUS: SUCCESS\nPATH: %s\nTOTAL_COST: %d\n" % (
            " -> ".join(route), cost)
    try:
        with open(path, "w", encoding="utf-8", newline="\n") as fh:
            fh.write(content)
    except OSError as exc:
        raise InputError("Cannot write '%s': %s" % (path, exc))


def main():
    try:
        _, graph, start, goal, h = read_input(INPUT_FILE)
        route, cost = a_star(graph, start, goal, h)
        write_output(OUTPUT_FILE, route, cost)
    except InputError as exc:
        print("ERROR: %s" % exc, file=sys.stderr)
        sys.exit(1)


if __name__ == "__main__":
    main()
