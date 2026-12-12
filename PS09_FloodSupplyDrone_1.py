"""
AIMLCZG557 - Assignment 1 - PS09 : Flood supply drone agent
Algorithm : Recursive Best-First Search (RBFS)
Heuristic : h(n) = average total cost over ALL simple paths from n to goal
Single-file implementation (no external libraries).

Usage : python PS09_FloodSupplyDrone.py [inputPS09.txt] [outputPS09.txt]
Input file format (see inputPS09.txt):
    EDGE u v cost | START x | GOAL y | '#' comments
If START / GOAL are missing in the file they are read from the keyboard.
"""
import sys
import time

INF = float("inf")


# --------------------------------------------------------------------------
# Output helper : print to console and to the output file at the same time
# --------------------------------------------------------------------------
class Tee:
    def __init__(self, path):
        self.f = open(path, "w", encoding="utf-8")

    def write(self, text=""):
        print(text)
        self.f.write(text + "\n")

    def close(self):
        self.f.close()


# --------------------------------------------------------------------------
# Input handling with error checking
# --------------------------------------------------------------------------
def read_input(path):
    """Parse the input file. Returns (graph, start, goal); raises ValueError."""
    graph, start, goal = {}, None, None
    try:
        with open(path, "r", encoding="utf-8") as fh:
            lines = fh.readlines()
    except OSError as e:
        raise ValueError(f"Cannot open input file '{path}': {e}")

    for no, raw in enumerate(lines, 1):
        line = raw.split("#", 1)[0].strip()
        if not line:
            continue
        tok = line.split()
        key = tok[0].upper()
        if key == "EDGE":
            if len(tok) != 4:
                raise ValueError(f"Line {no}: EDGE needs 'EDGE u v cost' -> '{raw.strip()}'")
            u, v = tok[1].upper(), tok[2].upper()
            try:
                c = float(tok[3])
            except ValueError:
                raise ValueError(f"Line {no}: cost '{tok[3]}' is not a number")
            if c <= 0:
                raise ValueError(f"Line {no}: edge cost must be positive (got {c})")
            if u == v:
                raise ValueError(f"Line {no}: self loop {u}-{v} not allowed")
            if v in graph.get(u, {}) and graph[u][v] != c:
                raise ValueError(f"Line {no}: conflicting duplicate edge {u}-{v}")
            graph.setdefault(u, {})[v] = c
            graph.setdefault(v, {})[u] = c
        elif key in ("START", "GOAL"):
            if len(tok) != 2:
                raise ValueError(f"Line {no}: '{key}' needs exactly one node")
            if key == "START":
                start = tok[1].upper()
            else:
                goal = tok[1].upper()
        else:
            raise ValueError(f"Line {no}: unknown keyword '{tok[0]}'")
    if not graph:
        raise ValueError("Input file contains no edges (empty / malformed graph)")
    return graph, start, goal


def ask_node(prompt, graph):
    """Prompt user until a valid node name is given."""
    while True:
        try:
            n = input(prompt).strip().upper()
        except EOFError:
            raise ValueError("No input available for " + prompt.strip())
        if n in graph:
            return n
        print(f"  '{n}' is not in the graph. Valid nodes: {sorted(graph)}")


# --------------------------------------------------------------------------
# Heuristic : average cost of all simple paths from every node to the goal
# --------------------------------------------------------------------------
"""Average-path heuristic calculations for the flood-supply drone graph."""

from collections.abc import Mapping


def _average_simple_path_cost(graph, start, goal):
    """Average the costs of all simple routes between two nodes."""
    total_cost = 0.0
    path_count = 0
    visited = {start}

    def explore(node, cost_so_far):
        nonlocal total_cost, path_count

        if node == goal:
            total_cost += cost_so_far
            path_count += 1
            return

        for neighbor, edge_cost in graph.get(node, {}).items():
            if neighbor in visited:
                continue

            visited.add(neighbor)
            explore(neighbor, cost_so_far + edge_cost)
            visited.remove(neighbor)

    explore(start, 0.0)
    if path_count == 0:
        return float("inf")
    return total_cost / path_count


def calculate_heuristics(graph: Mapping, goal: str) -> dict:
    """Calculate an average-path heuristic value for each graph node.

    Each value is the sum of all simple path costs to the goal divided by the
    number of those paths. The goal is 0; unreachable nodes have infinite cost.
    This average can exceed the cheapest route cost, so it is not admissible.
    """
    if goal not in graph:
        raise ValueError(f"Goal node '{goal}' is not in the graph")

    values = {}
    for node in graph:
        if node == goal:
            values[node] = 0.0
        else:
            values[node] = _average_simple_path_cost(graph, node, goal)

    return values

# --------------------------------------------------------------------------
# RBFS
# --------------------------------------------------------------------------
class RBFS:
    def __init__(self, graph, h, goal, out):
        self.g, self.h, self.goal, self.out = graph, h, goal, out
        self.frontier = {}      # path-string -> f-value  (the "open list")
        self.closed = []        # nodes expanded so far, in order
        self.steps = 0
        self.max_open = 0       # space measure : largest open list
        self.max_depth = 0      # recursion depth reached

    def show(self):
        """Print the open and closed list for the current step."""
        self.steps += 1
        op = sorted(self.frontier.items(), key=lambda kv: (kv[1], kv[0]))
        op = [(''.join(p), round(f, 2)) for p, f in op]
        self.max_open = max(self.max_open, len(op))
        self.out.write(f"Step {self.steps}")
        self.out.write(f"Current Open List\n{op}")
        self.out.write(f"Visited (Closed) Nodes until Now\n{self.closed}\n")

    def search(self, start):
        f0 = self.h[start]
        self.frontier = {(start,): f0}
        self.show()
        res, _ = self._rbfs(start, (start,), 0, f0, INF, 1)
        return res

    def _rbfs(self, node, path, g, f_node, f_limit, depth):
        self.max_depth = max(self.max_depth, depth)
        if node == self.goal:
            return (path, g), f_node
        # successors (cycle-free along current path)
        succ = []
        for nb, c in self.g[node].items():
            if nb in path:
                continue
            g2 = g + c
            f2 = max(g2 + self.h[nb], f_node)      # inherit parent's f
            if f2 == INF:
                continue                           # nb cannot reach goal
            succ.append([f2, g2, nb, path + (nb,)])
        # expand `node`: it leaves open, children enter open, node becomes closed
        self.frontier.pop(path, None)
        if node not in self.closed:
            self.closed.append(node)
        if not succ:
            return None, INF
        for f2, _, _, p in succ:
            self.frontier[p] = f2
        self.show()

        while True:
            succ.sort(key=lambda s: (s[0], s[3]))
            best = succ[0]
            if best[0] > f_limit:
                return None, best[0]
            alt = succ[1][0] if len(succ) > 1 else INF
            res, best[0] = self._rbfs(best[2], best[3], best[1], best[0],
                                      min(f_limit, alt), depth + 1)
            # backed-up value : forget subtree of best, remember only its f
            for k in [k for k in self.frontier if k[:len(best[3])] == best[3] and k != best[3]]:
                del self.frontier[k]
            if best[0] != INF:
                self.frontier[best[3]] = best[0]
            else:
                self.frontier.pop(best[3], None)
            if res:
                return res, best[0]
            self.show()

# --------------------------------------------------------------------------
# Hill climbing (used only for the comparative analysis)
# --------------------------------------------------------------------------
def hill_climbing(graph, h, start, goal):
    cur, path, cost, max_b = start, (start,), 0, 0
    while cur != goal:
        nbrs = [(h[n], n) for n in graph[cur] if n not in path]
        max_b = max(max_b, len(nbrs))
        if not nbrs:
            return None, max_b
        hv, nxt = min(nbrs)
        if hv >= h[cur] and nxt != goal:           # local minimum
            return None, max_b
        cost += graph[cur][nxt]
        path, cur = path + (nxt,), nxt
    return (''.join(path), cost), max_b

