"""Heuristic values for the flood-supply drone graph.

For each node, the heuristic is the average cost of every simple path from
that node to the goal. A simple path never visits the same node twice.
"""

from collections.abc import Mapping


def _average_simple_path_cost(graph, start, goal):
    """Return the mean cost of simple paths from start to goal."""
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
    """Build ``{node: h(node)}`` for an adjacency-dictionary graph.

    The graph format matches ``read_input`` in the starter code, for example:
    ``{"A": {"B": 15.0}, "B": {"A": 15.0}}``.

    The goal has a heuristic of 0. Nodes with no route to the goal get
    infinity. This average-path heuristic is useful for the assignment's
    RBFS exercise, but it can overestimate the remaining cost, so it is not
    guaranteed to make RBFS return an optimal path.

    Path enumeration can take a long time on large, highly connected graphs;
    the assignment graph is small enough for this straightforward approach.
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