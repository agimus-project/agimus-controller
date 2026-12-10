"""Viser window showing a pinocchio collision model and the distances of a set
of collision pairs, to debug the collision capsules and pairs of an OCP.

Needs the optional `viser` and `trimesh` packages.

The window shows the model in its own frame (the universe of the pinocchio
model). Collision geometries are colored by the smallest distance of the pairs
they belong to:

- red: in collision (distance < 0),
- orange: closer than the warning distance,
- green: farther than the warning distance,
- grey: not part of any pair.

The GUI lists every pair with its distance, the pairs whose geometries are
missing from the model and other problems reported by the owner of the window.

Two sources of configurations are supported, both can be used together:

- `set_configuration(q)`: a live configuration (e.g. the measured state),
- `set_trajectories({label: (N, nq) array})`: trajectories browsed with a
  slider, the pair table then also gives the minimum distance of each pair
  over the trajectory and the node at which it is reached.
"""

from __future__ import annotations

import threading
import time
from dataclasses import dataclass, field
from pathlib import Path

import coal
import numpy as np
import numpy.typing as npt
import pinocchio as pin
import trimesh
import viser

LIVE = "live configuration"

RED = (230, 40, 40)
ORANGE = (255, 150, 0)
GREEN = (60, 190, 80)
GREY = (160, 160, 160)
HIGHLIGHT = (200, 0, 255)

MESH_TYPES = tuple(
    getattr(coal, name)
    for name in ("BVHModelBase", "BVHModelOBB", "BVHModelOBBRSS", "HeightFieldOBBRSS")
    if hasattr(coal, name)
)


@dataclass
class PairResult:
    distance: float = float("nan")
    p1: np.ndarray = field(default_factory=lambda: np.zeros(3))
    p2: np.ndarray = field(default_factory=lambda: np.zeros(3))
    # False when `distance` is only the lower bound given by the bounding
    # spheres (pair farther than the exact distance cutoff).
    exact: bool = True


def _wxyz(rotation: np.ndarray) -> np.ndarray:
    return pin.Quaternion(rotation).coeffs()[[3, 0, 1, 2]]


def _mesh_from_file(path: str, scale: np.ndarray) -> trimesh.Trimesh:
    mesh = trimesh.load(path, force="mesh")
    mesh.apply_scale(np.asarray(scale))
    return mesh


def geometry_to_trimesh(geometry_object: pin.GeometryObject) -> trimesh.Trimesh | None:
    """Mesh of a geometry in its own frame, None if the type is not supported."""
    geom = geometry_object.geometry
    if isinstance(geom, coal.Capsule):
        return trimesh.creation.capsule(
            height=2.0 * geom.halfLength, radius=geom.radius
        )
    if isinstance(geom, coal.Cylinder):
        return trimesh.creation.cylinder(
            radius=geom.radius, height=2.0 * geom.halfLength
        )
    if isinstance(geom, coal.Sphere):
        return trimesh.creation.icosphere(subdivisions=2, radius=geom.radius)
    if isinstance(geom, coal.Box):
        return trimesh.creation.box(extents=2.0 * np.asarray(geom.halfSide))
    if isinstance(geom, coal.Cone):
        return trimesh.creation.cone(radius=geom.radius, height=2.0 * geom.halfLength)
    mesh_path = geometry_object.meshPath
    if mesh_path and Path(mesh_path).is_file():
        return _mesh_from_file(mesh_path, geometry_object.meshScale)
    if isinstance(geom, coal.ConvexBase):
        vertices = np.asarray(geom.points())
        faces = np.array(
            [[geom.polygons(k)[i] for i in range(3)] for k in range(geom.num_polygons)]
        )
        return trimesh.Trimesh(vertices, faces)
    return None


def geometry_description(geometry_object: pin.GeometryObject) -> str:
    geom = geometry_object.geometry
    if isinstance(geom, coal.Capsule):
        return f"capsule r={geom.radius * 1e3:.1f} mm, l={2e3 * geom.halfLength:.1f} mm"
    if isinstance(geom, coal.Cylinder):
        return (
            f"cylinder r={geom.radius * 1e3:.1f} mm, l={2e3 * geom.halfLength:.1f} mm"
        )
    if isinstance(geom, coal.Sphere):
        return f"sphere r={geom.radius * 1e3:.1f} mm"
    if isinstance(geom, coal.Box):
        size = 2e3 * np.asarray(geom.halfSide)
        return "box " + " x ".join(f"{s:.0f}" for s in size) + " mm"
    return type(geom).__name__


class CollisionViser:
    def __init__(
        self,
        title: str,
        model: pin.Model,
        collision_model: pin.GeometryModel,
        pairs: list[tuple[str, str]],
        visual_model: pin.GeometryModel | None = None,
        pair_info: dict[tuple[str, str], str] | None = None,
        description: str = "",
        warning_distance: float = 0.02,
        port: int = 8081,
        host: str = "0.0.0.0",
        rate: float = 20.0,
        follow_placements: bool = False,
        exact_distance_cutoff: float = 0.25,
        logger=None,
    ) -> None:
        """
        Args:
            title: Title of the window.
            model: Model the configurations given to the window belong to.
            collision_model: Collision model of `model`, copied.
            pairs: Collision pairs (geometry names) whose distance is computed.
            visual_model: Optional visual model of `model`, shown for context.
            pair_info: Text shown next to a pair in the table, the key is the
                pair as given in `pairs`.
            follow_placements: Copy the geometry placements of `collision_model`
                before each update, to follow obstacles moved at run time.
            exact_distance_cutoff: Pairs whose bounding spheres are farther
                apart than this distance [m] are not computed exactly, the
                lower bound given by the spheres is shown instead. Mesh / mesh
                distances are expensive, this keeps large models responsive.
                Keep it above the warning distance range (200 mm).
            description: Markdown shown below the title.
            warning_distance: Initial distance under which a pair is orange.
            port: Port of the Viser server.
            rate: Update rate of the scene [Hz].
        """
        self._log = logger
        self._model = model
        self._data = model.createData()
        self._source_collision_model = collision_model if follow_placements else None
        self._collision_model = collision_model.copy()
        self._collision_model.removeAllCollisionPairs()
        self._collision_data = None
        self._visual_model = visual_model
        self._visual_data = None if visual_model is None else visual_model.createData()
        self._pair_info = dict(pair_info or {})
        self._period = 1.0 / rate
        self._lock = threading.Lock()

        self._pairs: list[tuple[str, str]] = []
        self._missing_pairs: list[tuple[str, str]] = []
        self._add_pairs(pairs)
        self._collision_data = self._collision_model.createData()
        self._cutoff = exact_distance_cutoff
        self._sphere_centers = []
        self._sphere_radii = []
        for g in self._collision_model.geometryObjects:
            try:
                g.geometry.computeLocalAABB()
                self._sphere_centers.append(np.array(g.geometry.aabb_center))
                self._sphere_radii.append(float(g.geometry.aabb_radius))
            except Exception:
                # Unbounded geometry (plane, half space): always exact.
                self._sphere_centers.append(np.zeros(3))
                self._sphere_radii.append(np.inf)
        self._req = coal.DistanceRequest()
        self._req.enable_signed_distance = True
        self._req.enable_nearest_points = True

        self._q_live: np.ndarray | None = None
        self._trajectories: dict[str, np.ndarray] = {}
        self._trajectory_stats: dict[str, list[tuple[float, int]]] = {}
        self._trajectory_text = ""
        self._problems: list[str] = []
        self._dirty = True
        self._playing = False

        self._server = viser.ViserServer(host=host, port=port, verbose=False)
        self._server.gui.configure_theme(control_width="large")
        self._server.scene.set_up_direction("+z")
        self._build_gui(title, description, warning_distance)
        self._build_scene()
        self._update_problem_text()

        threading.Thread(target=self._loop, daemon=True).start()
        self._info(f"{title}: Viser window on http://localhost:{port}")

    # -- Public API -----------------------------------------------------------

    @property
    def pairs(self) -> list[tuple[str, str]]:
        return list(self._pairs)

    @property
    def missing_pairs(self) -> list[tuple[str, str]]:
        return list(self._missing_pairs)

    def set_configuration(self, q: npt.ArrayLike) -> None:
        q = np.asarray(q, dtype=float)
        if q.shape != (self._model.nq,):
            raise ValueError(
                f"Configuration of size {q.shape}, expected {self._model.nq}."
            )
        with self._lock:
            self._q_live = q.copy()
            self._dirty = True

    def set_trajectories(
        self, trajectories: dict[str, npt.ArrayLike], text: str = ""
    ) -> None:
        """Replace the trajectories browsed with the slider.

        Args:
            trajectories: Label to (N, nq) array of configurations.
            text: Markdown shown above the slider (e.g. solver status).
        """
        trajectories = {
            label: np.atleast_2d(np.asarray(t, dtype=float))
            for label, t in trajectories.items()
            if t is not None and len(t) > 0
        }
        bad = {
            label: t.shape
            for label, t in trajectories.items()
            if t.shape[1] != self._model.nq
        }
        if bad:
            raise ValueError(
                f"Trajectories {bad} do not have {self._model.nq} columns."
            )
        with self._lock:
            self._trajectories = trajectories
            self._trajectory_stats = {}
            self._trajectory_text = text
            self._dirty = True
        # The minimum distances over long trajectories take a while, the caller
        # (e.g. the planner) must not wait for them.
        threading.Thread(
            target=self._compute_trajectory_stats, args=(trajectories,), daemon=True
        ).start()
        options = [*trajectories.keys()] + ([LIVE] if self._q_live is not None else [])
        if not options:
            options = [LIVE]
        current = self._source.value
        self._source.options = options
        self._source.value = current if current in options else options[0]
        longest = max((len(t) for t in trajectories.values()), default=1)
        self._node.max = max(longest - 1, 1)
        self._node.value = min(self._node.value, self._node.max)

    def set_problems(self, problems: list[str]) -> None:
        """Problems reported by the owner, shown with the missing pairs."""
        self._problems = list(problems)
        self._update_problem_text()

    # -- Model ----------------------------------------------------------------

    def _info(self, msg: str) -> None:
        if self._log is not None:
            self._log.info(msg)
        else:
            print(msg, flush=True)

    def _add_pairs(self, pairs: list[tuple[str, str]]) -> None:
        seen = set()
        for a, b in pairs:
            if (a, b) in seen:
                continue
            seen.add((a, b))
            if not (
                self._collision_model.existGeometryName(a)
                and self._collision_model.existGeometryName(b)
            ):
                self._missing_pairs.append((a, b))
                continue
            ia = self._collision_model.getGeometryId(a)
            ib = self._collision_model.getGeometryId(b)
            if ia == ib:
                self._missing_pairs.append((a, b))
                continue
            self._collision_model.addCollisionPair(pin.CollisionPair(ia, ib))
            self._pairs.append((a, b))
        # addCollisionPair sorts the geometry ids, keep the order of `pairs`.
        self._pair_ids = [
            (
                self._collision_model.getGeometryId(a),
                self._collision_model.getGeometryId(b),
            )
            for a, b in self._pairs
        ]
        self._geoms_in_pairs = {i for ids in self._pair_ids for i in ids}

    def _compute_distances(
        self, q: np.ndarray, data=None, collision_data=None
    ) -> list[PairResult]:
        data = self._data if data is None else data
        collision_data = (
            self._collision_data if collision_data is None else collision_data
        )
        if self._source_collision_model is not None:
            source = self._source_collision_model.geometryObjects
            for i, g in enumerate(self._collision_model.geometryObjects):
                g.placement = source[i].placement
        pin.forwardKinematics(self._model, data, q)
        pin.updateGeometryPlacements(
            self._model, data, self._collision_model, collision_data
        )
        results = []
        objs = self._collision_model.geometryObjects
        for ia, ib in self._pair_ids:
            oMa = collision_data.oMg[ia]
            oMb = collision_data.oMg[ib]
            ca = oMa.act(self._sphere_centers[ia])
            cb = oMb.act(self._sphere_centers[ib])
            lower = (
                np.linalg.norm(ca - cb)
                - self._sphere_radii[ia]
                - self._sphere_radii[ib]
            )
            if lower > self._cutoff:
                results.append(PairResult(lower, ca, cb, exact=False))
                continue
            res = coal.DistanceResult()
            try:
                d = coal.distance(
                    objs[ia].geometry,
                    coal.Transform3s(oMa.rotation, oMa.translation),
                    objs[ib].geometry,
                    coal.Transform3s(oMb.rotation, oMb.translation),
                    self._req,
                    res,
                )
                results.append(
                    PairResult(
                        d,
                        np.array(res.getNearestPoint1()),
                        np.array(res.getNearestPoint2()),
                    )
                )
            except Exception:
                results.append(PairResult())
        return results

    def _trajectory_min_distances(
        self, trajectory: np.ndarray, data, collision_data
    ) -> list[tuple[float, int]]:
        """Minimum distance of each pair over `trajectory` and its node."""
        if not self._pair_ids:
            return []
        results = []
        for q in trajectory:
            results.append(self._compute_distances(q, data, collision_data))
            # Leave the GIL to the threads of the owner (e.g. ROS timers).
            time.sleep(0.001)
        distances = np.array([[r.distance for r in rs] for rs in results])
        exact = np.array([[r.exact for r in rs] for rs in results])
        distances = np.where(np.isnan(distances), np.inf, distances)
        nodes = np.argmin(distances, axis=0)
        constant = (
            np.ptp(np.where(np.isfinite(distances), distances, 0.0), axis=0) < 1e-6
        )
        return [
            (distances[n, i], int(n), bool(exact[n, i]), bool(constant[i]))
            for i, n in enumerate(nodes)
        ]

    def _compute_trajectory_stats(self, trajectories: dict[str, np.ndarray]) -> None:
        data = self._model.createData()
        collision_data = self._collision_model.createData()
        try:
            stats = {
                label: self._trajectory_min_distances(t, data, collision_data)
                for label, t in trajectories.items()
            }
        except Exception as e:
            self._info(f"Collision viewer: trajectory distances failed: {e}")
            return
        with self._lock:
            if self._trajectories is trajectories:
                self._trajectory_stats = stats
                self._dirty = True

    # -- GUI ------------------------------------------------------------------

    def _build_gui(self, title: str, description: str, warning_distance: float) -> None:
        gui = self._server.gui
        gui.add_markdown(f"## {title}\n{description}")

        with gui.add_folder("Configuration"):
            self._source = gui.add_dropdown("Source", [LIVE])
            self._trajectory_md = gui.add_markdown("")
            self._node = gui.add_slider("Node", min=0, max=1, step=1, initial_value=0)
            self._play = gui.add_checkbox("Play", False)
            self._play_rate = gui.add_slider(
                "Play rate [nodes/s]", min=1, max=200, step=1, initial_value=20
            )

        with gui.add_folder("Display"):
            self._show_visual = gui.add_checkbox(
                "Visual meshes", False, disabled=self._visual_model is None
            )
            self._show_collision = gui.add_checkbox("Collision geometries", True)
            self._only_paired = gui.add_checkbox(
                "Only geometries in pairs",
                False,
                hint="Hide the collision geometries that are not part of any pair.",
            )
            self._opacity = gui.add_slider(
                "Collision opacity", min=0.1, max=1.0, step=0.05, initial_value=0.6
            )
            self._show_lines = gui.add_checkbox(
                "Witness segments",
                True,
                hint="Segment between the closest points of each pair.",
            )
            self._lines_below = gui.add_checkbox("Segments only below warning", True)
            self._warning = gui.add_slider(
                "Warning distance [mm]",
                min=0.0,
                max=200.0,
                step=1.0,
                initial_value=round(warning_distance * 1e3),
            )

        with gui.add_folder("Collision pairs"):
            self._highlight = gui.add_dropdown(
                "Highlight pair",
                ["(none)"] + [self._pair_label(p) for p in self._pairs],
            )
            self._filter = gui.add_text(
                "Filter",
                "",
                hint="Only list the pairs whose names or info contain all these words.",
            )
            self._hide_constant = gui.add_checkbox(
                "Hide constant pairs",
                True,
                hint="Trajectories only: hide the pairs whose distance does not change "
                "along the trajectory (e.g. between fixed bodies).",
            )
            self._max_rows = gui.add_slider(
                "Rows", min=5, max=400, step=5, initial_value=40
            )
            self._pair_md = gui.add_markdown("")

        with gui.add_folder("Geometries", expand_by_default=False):
            self._geom_md = gui.add_markdown(self._geometry_table())

        with gui.add_folder("Problems"):
            self._problem_md = gui.add_markdown("")

        for handle in (
            self._source,
            self._node,
            self._show_visual,
            self._show_collision,
            self._only_paired,
            self._opacity,
            self._show_lines,
            self._lines_below,
            self._warning,
            self._highlight,
            self._max_rows,
            self._filter,
            self._hide_constant,
        ):
            handle.on_update(lambda _: self._mark_dirty())

    def _mark_dirty(self) -> None:
        self._dirty = True

    @staticmethod
    def _pair_label(pair: tuple[str, str]) -> str:
        return f"{pair[0]} / {pair[1]}"

    def _geometry_table(self) -> str:
        rows = ["| geometry | parent joint | shape | in pairs |", "|---|---|---|---|"]
        for i, g in enumerate(self._collision_model.geometryObjects):
            joint = self._model.names[g.parentJoint]
            rows.append(
                f"| {g.name} | {joint} | {geometry_description(g)} | "
                f"{'yes' if i in self._geoms_in_pairs else ''} |"
            )
        return "\n".join(rows)

    def _update_problem_text(self) -> None:
        lines = []
        for a, b in self._missing_pairs:
            missing = [
                n for n in (a, b) if not self._collision_model.existGeometryName(n)
            ]
            reason = (
                f"geometry {', '.join(f'`{n}`' for n in missing)} not in the model"
                if missing
                else "same geometry twice"
            )
            lines.append(f"- pair `{a}` / `{b}` ignored: {reason}")
        lines += [f"- {p}" for p in self._problems]
        self._problem_md.content = "\n".join(lines) if lines else "None."

    # -- Scene ----------------------------------------------------------------

    def _build_scene(self) -> None:
        scene = self._server.scene
        scene.add_grid(
            "/grid", width=4.0, height=4.0, cell_size=0.1, position=(0, 0, 0)
        )
        self._collision_handles = []
        for g in self._collision_model.geometryObjects:
            mesh = None
            try:
                mesh = geometry_to_trimesh(g)
            except Exception as e:
                self._info(f"Cannot display collision geometry '{g.name}': {e}")
            if mesh is None:
                self._collision_handles.append(None)
                continue
            self._collision_handles.append(
                scene.add_mesh_simple(
                    f"/collision/{g.name}",
                    mesh.vertices,
                    mesh.faces,
                    color=GREY,
                    opacity=0.6,
                )
            )
        self._collision_styles = [None] * len(self._collision_handles)
        self._visual_handles = []
        if self._visual_model is not None:
            for g in self._visual_model.geometryObjects:
                handle = None
                try:
                    mesh = geometry_to_trimesh(g)
                    if mesh is not None:
                        color = tuple(int(255 * c) for c in g.meshColor[:3])
                        handle = scene.add_mesh_simple(
                            f"/visual/{g.name}",
                            mesh.vertices,
                            mesh.faces,
                            color=color if any(color) else (200, 200, 200),
                            visible=False,
                        )
                except Exception as e:
                    self._info(f"Cannot display visual geometry '{g.name}': {e}")
                self._visual_handles.append(handle)
        self._lines = scene.add_line_segments(
            "/witness", np.zeros((1, 2, 3)), colors=RED, thickness=0.003, visible=False
        )

    def _current_configuration(self) -> tuple[np.ndarray | None, str]:
        source = self._source.value
        if source == LIVE or source not in self._trajectories:
            return self._q_live, LIVE
        trajectory = self._trajectories[source]
        node = int(min(self._node.value, len(trajectory) - 1))
        return trajectory[node], source

    def _color(self, distance: float, warning: float) -> tuple[int, int, int]:
        if not np.isfinite(distance):
            return GREY
        if distance < 0.0:
            return RED
        if distance < warning:
            return ORANGE
        return GREEN

    def _render(self) -> None:
        with self._lock:
            q, source = self._current_configuration()
            stats = self._trajectory_stats.get(source)
            trajectory_text = self._trajectory_text
            self._dirty = False
        if source != LIVE:
            n = len(self._trajectories.get(source, []))
            self._trajectory_md.content = (
                f"{trajectory_text}\n\nNode {int(self._node.value)} / {n - 1}"
            )
        else:
            self._trajectory_md.content = (
                "" if q is not None else "Waiting for a configuration."
            )
        if q is None:
            return

        results = self._compute_distances(q)
        warning = self._warning.value * 1e-3
        highlight = self._highlight.value

        # Smallest distance per geometry.
        geom_distance = {}
        for (ia, ib), r in zip(self._pair_ids, results):
            for i in (ia, ib):
                d = geom_distance.get(i, np.inf)
                if not np.isnan(r.distance):
                    geom_distance[i] = min(d, r.distance)
        highlighted = set()
        if highlight != "(none)":
            for p, ids in zip(self._pairs, self._pair_ids):
                if self._pair_label(p) == highlight:
                    highlighted = set(ids)

        show_collision = self._show_collision.value
        opacity = self._opacity.value
        for i, handle in enumerate(self._collision_handles):
            if handle is None:
                continue
            visible = show_collision and (
                not self._only_paired.value or i in self._geoms_in_pairs
            )
            handle.visible = visible
            if not visible:
                continue
            M = self._collision_data.oMg[i]
            handle.position = M.translation
            handle.wxyz = _wxyz(M.rotation)
            if i in highlighted:
                style = (HIGHLIGHT, 1.0)
            elif i in geom_distance:
                style = (self._color(geom_distance[i], warning), opacity)
            else:
                style = (GREY, opacity)
            if self._collision_styles[i] != style:
                handle.color, handle.opacity = style
                self._collision_styles[i] = style

        show_visual = self._show_visual.value and self._visual_model is not None
        if self._visual_model is not None:
            if show_visual:
                pin.updateGeometryPlacements(
                    self._model, self._data, self._visual_model, self._visual_data
                )
            for i, handle in enumerate(self._visual_handles):
                if handle is None:
                    continue
                handle.visible = show_visual
                if show_visual:
                    M = self._visual_data.oMg[i]
                    handle.position = M.translation
                    handle.wxyz = _wxyz(M.rotation)

        segments, colors = [], []
        if self._show_lines.value:
            for p, r in zip(self._pairs, results):
                if np.isnan(r.distance) or not r.exact:
                    continue
                is_highlighted = self._pair_label(p) == highlight
                if (
                    self._lines_below.value
                    and r.distance >= warning
                    and not is_highlighted
                ):
                    continue
                segments.append([r.p1, r.p2])
                color = (
                    HIGHLIGHT if is_highlighted else self._color(r.distance, warning)
                )
                colors.append([color, color])
        if segments:
            self._lines.points = np.array(segments)
            self._lines.colors = np.array(colors, dtype=np.uint8)
            self._lines.visible = True
        else:
            self._lines.visible = False

        self._pair_md.content = self._pair_table(results, stats, warning)

    def _pair_table(self, results, stats, warning: float) -> str:
        if not self._pairs:
            return "No valid collision pair."
        has_stats = bool(stats)
        header = (
            "| pair | d [mm] |"
            + (" min d [mm] @ node |" if has_stats else "")
            + " info |"
        )
        sep = "|---|---:|" + ("---:|" if has_stats else "") + "---|"

        def sort_key(i: int) -> float:
            d = stats[i][0] if has_stats else results[i].distance
            return np.inf if np.isnan(d) else d

        words = self._filter.value.lower().split()

        def matches(i: int) -> bool:
            a, b = self._pairs[i]
            text = f"{a} {b} {self._pair_info.get((a, b), '')}".lower()
            if has_stats and self._hide_constant.value and stats[i][3]:
                return False
            return all(w in text for w in words)

        order = sorted(filter(matches, range(len(self._pairs))), key=sort_key)
        n_below = sum(
            1 for r in results if not np.isnan(r.distance) and r.distance < warning
        )
        n_col = sum(1 for r in results if not np.isnan(r.distance) and r.distance < 0.0)
        rows = [
            f"{len(self._pairs)} pairs, {n_col} in collision, {n_below} below "
            f"{warning * 1e3:.0f} mm"
            + (f", {len(order)} listed" if words or has_stats else "")
            + (", sorted by minimum over the trajectory." if has_stats else "."),
            "",
            header,
            sep,
        ]
        marks = {RED: "🔴", ORANGE: "🟠", GREEN: "🟢", GREY: "⚪"}
        for i in order[: int(self._max_rows.value)]:
            a, b = self._pairs[i]
            d = results[i].distance
            mark = marks[self._color(d, warning)]
            prefix = "" if results[i].exact else "≥ "
            row = f"| {mark} `{a}` / `{b}` | {prefix}{d * 1e3:.1f} |"
            if has_stats:
                dmin, node, dmin_exact, _ = stats[i]
                row += (
                    f" {marks[self._color(dmin, warning)]} {'' if dmin_exact else '≥ '}"
                    f"{dmin * 1e3:.1f} @ {node} |"
                    if np.isfinite(dmin)
                    else " n/a |"
                )
            row += f" {self._pair_info.get((a, b), '')} |"
            rows.append(row)
        if len(order) > self._max_rows.value:
            rows.append(
                f"\n{len(order) - int(self._max_rows.value)} more pairs not shown."
            )
        return "\n".join(rows)

    def _loop(self) -> None:
        last_step = time.monotonic()
        while True:
            start = time.monotonic()
            if self._play.value and self._source.value in self._trajectories:
                step_period = 1.0 / max(self._play_rate.value, 1)
                if start - last_step >= step_period:
                    last_step = start
                    n = len(self._trajectories[self._source.value])
                    self._node.value = (int(self._node.value) + 1) % max(n, 1)
            if self._dirty or self._source.value == LIVE:
                try:
                    self._render()
                except Exception as e:
                    self._info(f"Collision viewer update failed: {e}")
            time.sleep(max(0.0, self._period - (time.monotonic() - start)))
