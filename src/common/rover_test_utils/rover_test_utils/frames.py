"""Check a frame tree: one parent per frame, no loops, everything reachable from one root."""


def tree_problems(edges, root=None):
    """edges is a list of (parent, child). Returns the problems found, empty for a sound tree."""
    problems = []
    parent = {}
    for p, c in edges:
        if c in parent and parent[c] != p:
            problems.append(f"{c} has two parents: {parent[c]} and {p}")
        parent[c] = p
    frames = {f for e in edges for f in e}
    for start in sorted(frames):
        seen, cur = set(), start
        while cur in parent:
            if cur in seen:
                problems.append(f"loop through {cur}")
                break
            seen.add(cur)
            cur = parent[cur]
    roots = sorted(f for f in frames if f not in parent)
    if root is not None and roots != [root]:
        problems.append(f"expected the single root {root}, found {roots}")
    elif root is None and len(roots) != 1:
        problems.append(f"expected one root, found {roots}")
    return sorted(set(problems))
