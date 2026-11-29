"""Asset-scoped, coverage-preserving set cover over already captured evidence."""

import math
import time


def select_evidence(frames, required, *, asset_id, budget_s=1.0, max_nodes=100000):
    """Pick a small set of accepted frames of one asset that still covers every required component, within a time and node budget."""
    if not math.isfinite(budget_s) or budget_s <= 0 or max_nodes < 1:
        raise ValueError("Positive selection budget required")
    required = set(required)
    candidates = []
    for frame in frames:
        if frame.get("asset_id") != asset_id:
            raise ValueError("Cannot select across assets")
        if not frame.get("quality_accepted"):
            continue
        coverage = set(frame.get("covers", [])) & required
        if coverage:
            candidates.append((frame, coverage))
    candidates.sort(key=lambda c: (c[0]["bytes"], c[0]["image_id"]))
    unique = {}
    for frame, covers in candidates:
        # Identical pixels do not collapse viewpoint/coverage or fault provenance.
        unique.setdefault((frame["sha256"], frozenset(covers)), (frame, covers))
    candidates = list(unique.values())
    attainable = set().union(*(c for _, c in candidates)) if candidates else set()
    missing = required - attainable

    def objective(indices):
        return len(indices), sum(candidates[i][0]["bytes"] for i in indices), tuple(sorted(indices))

    remaining, chosen = set(attainable), []
    while remaining:
        index = min(
            (i for i, (_, covered) in enumerate(candidates) if covered & remaining),
            key=lambda i: (
                -len(candidates[i][1] & remaining),
                candidates[i][0]["bytes"],
                candidates[i][0]["image_id"],
            ),
        )
        chosen.append(index)
        remaining -= candidates[index][1]
    for index in list(reversed(chosen)):
        others = [i for i in chosen if i != index]
        if set().union(*(candidates[i][1] for i in others)) >= attainable:
            chosen.remove(index)
    best = chosen
    started = time.monotonic()
    nodes = 0
    interrupted = False
    seen = {}

    def solve(uncovered, selected):
        nonlocal best, nodes, interrupted
        nodes += 1
        if nodes > max_nodes or time.monotonic() - started >= budget_s:
            interrupted = True
            return
        if not uncovered:
            if objective(selected) < objective(best):
                best = selected
            return
        if len(selected) >= len(best):
            return
        maximum_gain = max(len(c & uncovered) for _, c in candidates)
        if len(selected) + math.ceil(len(uncovered) / maximum_gain) > len(best):
            return
        state = frozenset(uncovered)
        cost = (len(selected), sum(candidates[i][0]["bytes"] for i in selected))
        if state in seen and seen[state] < cost:
            return
        seen[state] = cost
        target = min(uncovered, key=lambda cell: sum(cell in c for _, c in candidates))
        options = [i for i, (_, covers) in enumerate(candidates) if target in covers]
        options.sort(key=lambda i: (-len(candidates[i][1] & uncovered), candidates[i][0]["bytes"], i))
        for index in options:
            solve(uncovered - candidates[index][1], selected + [index])
            if interrupted:
                return

    if attainable:
        solve(attainable, [])
    selected = [candidates[i][0] for i in sorted(best)]
    return {
        "asset_id": asset_id,
        "required": sorted(required),
        "covered": sorted(attainable),
        "missing": sorted(missing),
        "selected": selected,
        "selected_count": len(selected),
        "candidate_count": len(candidates),
        "selected_bytes": sum(f["bytes"] for f in selected),
        "optimality": "bounded_heuristic" if interrupted else "proven_for_captured_candidate_pool",
        "solver_nodes": nodes,
        "elapsed_s": time.monotonic() - started,
        "note": "Measured synthetic evidence coverage, not hidden-surface or safe-use certification.",
    }
