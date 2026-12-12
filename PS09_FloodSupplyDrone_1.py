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
