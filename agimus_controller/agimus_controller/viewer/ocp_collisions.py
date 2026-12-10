"""Collision pairs of an OCP definition file, for the collision viewer."""

from __future__ import annotations

import pinocchio as pin


def find_collision_residuals(definition: dict) -> list[dict]:
    """`ResidualDistanceCollision*` residuals of an OCP definition file.

    Args:
        definition: Content of the OCP definition YAML file.

    Returns:
        One dict per residual: model (running / terminal), kind (cost /
        constraint), name, active, lower, upper, weight and pair.
    """
    found = []
    for model_name in ("running_model", "terminal_model"):
        differential = (definition.get(model_name) or {}).get("differential") or {}
        for kind, key in (("cost", "costs"), ("constraint", "constraints")):
            for entry in differential.get(key) or []:
                body = entry.get(kind) or {}
                residual = body.get("residual") or {}
                if not str(residual.get("class", "")).startswith(
                    "ResidualDistanceCollision"
                ):
                    continue
                found.append(
                    {
                        "model": model_name.split("_")[0],
                        "kind": kind,
                        "name": entry.get("name", "?"),
                        "active": entry.get("active", True),
                        "lower": body.get("lower"),
                        "upper": body.get("upper"),
                        "weight": entry.get("weight"),
                        "pair": tuple(residual.get("collision_pair") or []),
                    }
                )
    return found


def describe_residual(r: dict) -> str:
    state = "active" if r["active"] else "**inactive**"
    if r["kind"] == "constraint":
        lower = r["lower"]
        bound = ""
        if lower is not None and str(lower) not in ("inf", "-inf"):
            bound = f", d ≥ {float(lower) * 1e3:.1f} mm"
        return f"{r['model']} constraint `{r['name']}` ({state}{bound})"
    return f"{r['model']} cost `{r['name']}` ({state}, w={r['weight']})"


def annotate_collision_pairs(
    collision_model: pin.GeometryModel,
    param_pairs: dict[str, tuple[str, str]],
    residuals: list[dict],
    other_pairs_label: str = "all pairs (`self_collision: true`, SRDF filtered)",
) -> tuple[list[tuple[str, str]], dict[tuple[str, str], str], list[str]]:
    """Collision pairs of a model and the parameters / residuals using them.

    Args:
        collision_model: Collision model, its collision pairs are listed.
        param_pairs: Named pairs given as parameters (`collision_pairs_names`).
        residuals: Output of `find_collision_residuals`.
        other_pairs_label: Text of the model pairs which are neither in
            `param_pairs` nor in `residuals`.

    Returns:
        Pairs (parameters first, then the other model pairs, then residuals
        only), text per pair, and problems found.
    """
    problems = []
    pairs: list[tuple[str, str]] = []
    info: dict[frozenset, list[str]] = {}

    def add(a: str, b: str, text: str) -> None:
        k = frozenset((a, b))
        if k not in info:
            pairs.append((a, b))
            info[k] = []
        info[k].append(text)

    for name, (a, b) in param_pairs.items():
        add(a, b, f"param `{name}`")
    names = [g.name for g in collision_model.geometryObjects]
    residual_pairs = {frozenset(r["pair"]) for r in residuals if len(r["pair"]) == 2}
    for cp in collision_model.collisionPairs:
        a, b = names[cp.first], names[cp.second]
        k = frozenset((a, b))
        if k not in info and k not in residual_pairs:
            add(a, b, other_pairs_label)
    for r in residuals:
        if len(r["pair"]) != 2:
            problems.append(
                f"OCP residual `{r['name']}` has an invalid collision_pair {r['pair']}."
            )
            continue
        a, b = r["pair"]
        add(a, b, describe_residual(r))
        missing = [n for n in (a, b) if not collision_model.existGeometryName(n)]
        if missing:
            problems.append(
                f"OCP residual `{r['name']}` uses {missing}, not in the collision "
                "model: the OCP cannot be built."
            )

    active = {
        frozenset(r["pair"]) for r in residuals if len(r["pair"]) == 2 and r["active"]
    }
    pair_info = {}
    for a, b in pairs:
        k = frozenset((a, b))
        text = "; ".join(info[k])
        if k not in residual_pairs:
            text += "; *no OCP residual*"
        pair_info[(a, b)] = text
    if residuals and not active:
        problems.append(
            "No collision residual of the OCP definition file is active: "
            "the OCP does not avoid any collision."
        )
    if not residuals:
        problems.append(
            "The OCP definition file has no `ResidualDistanceCollision` residual."
        )
    return pairs, pair_info, problems
