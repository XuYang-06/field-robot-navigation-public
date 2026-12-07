# Vendored Smac Hybrid A* core

Source: https://github.com/ros-navigation/navigation2
Commit: `0c9917ffc3cd53175a066b87659ea3920e3a4f20` (`foxy-devel`, smac_planner 0.4.7).
License: Apache-2.0; original per-file copyright notices and LICENSE are retained.

Only the original AStarAlgorithm, NodeSE2, Node2D and their headers are vendored.
This integration uses the upstream REEDS_SHEPP Hybrid A* search (DUBIN remains an
option), OMPL analytic expansion
and collision checker, not a new implementation called Hybrid A*.
The old lifecycle plugin and Ceres CG smoother are not compiled. The wrapper uses
the existing terrain and confirmed raw-obstacle inputs and one inflated costmap.

Minimal upstream correctness patches:

1. Reset the wavefront vector with assign(size, 0), avoiding writes beyond a resized smaller vector.
2. Recompute wavefront neighborhood offsets for every map width.
3. Stop wavefront expansion when its queue is empty; remove the condition that could read an empty queue.
4. Check the neighbor's cost while expanding the wavefront, rather than the current cell's cost.
5. Initialize the angular dimension and include angular-bin changes in motion-table initialization.
6. Analytic expansion uses at least one interval and ceil spacing; avoid unsigned reserve underflow for nearby states.
7. Validate the analytic goal before connecting it, retaining collision semantics at the final endpoint.
8. Convert continuous cell-centre coordinates without implicit integer truncation in the collision checker,
   then bounds-check via worldToMap. The wrapper preserves the actual sub-cell start position and heading.
9. A single backtraced edge is a valid short path; the wrapper supplies its exact starting pose.
10. Validate each returned discrete segment during neighbor/analytic expansion,
    rather than accepting endpoints that can skip a blocked cell. Rejected edges
    remain in search; the final wrapper validation is retained as an independent check.
11. Add optional world-coordinate point/segment collision callbacks to the checker
    and AStar setter. The integration always installs these after createGraph and
    uses exact supercover grid traversal plus analytic point-to-segment distance
    against every nearby original obstacle circle. Thus sub-cell poses and short
    cell crossings cannot exploit a raster/sampling gap. The optional legacy
    checker fallback keeps its original 0.4-cell chord sampling when no callback
    is installed; that fallback is not used by this integration.
12. When requested by SearchInfo, append two differential-drive primitives with
    unchanged XY and a +/- one-bin heading change (5 degrees at 72 bins). They
    participate in the same SE2 search and exact collision checks with positive
    spin cost. An XY lower-bound motion heuristic is used when these primitives
    are enabled, since car-like curvature distance is not their lower bound.
13. Classify reverse and spin actions explicitly. Apply reverse cost to the child
    action rather than the previous action; penalize forward/reverse changes and
    alternating spin directions. A spin is never classified as reverse.
14. Include every OMPL Reeds-Shepp segment boundary in analytic interpolation so
    forward/reverse cusps are retained. Reject connectors which alias a visited
    or repeated SE2 node rather than dropping those points. At identical XY with
    a different heading, leave heading changes to spin primitives instead of a
    car-like analytic loop; the adapter also directly handles a requested pure
    in-place rotation with the shortest sequence of one-bin turns.
15. When the adapter supplies exact collision callbacks, their result is final.
    Inflation-cell cost still affects route preference, but cannot reject a
    continuous pose which passes the observed-ground and original-point checks.

Integration-specific behavior lives outside vendored code: map conversion,
meter/bin conversion, identical-pose handling, positive path ordering, input
contracts, existing-route retention, ROS topics and markers. No additional
permission gate or authorization topic is introduced.

The test executable covers repeated planning with shrinking/differently shaped
maps, identical or adjacent poses, blocking walls, detours, yaw wrapping and one
30cm inflation pass. It also covers original-point circle collisions, an actual
0.283877 m failing segment captured from the vehicle, a tiny grid crossing missed
by fixed-spacing samples, search finding a valid alternative, and a 0.634 m wall
gap using the actual forward Dubins search. Raw obstacle metadata is retained in
the adapter's copyable CollisionCostmap; it is not part of the vendored core.
The path adapter preserves body yaw while reversing, equal-XY spin poses, and
provides a motion-aware pathCost so rotation and reverse motion are not free in
candidate comparison. Tests also cover backing out of a pose whose forward
actions are all blocked, spinning before exiting such a pose, and pure rotation.
Real motion quality still requires the vehicle trial.
