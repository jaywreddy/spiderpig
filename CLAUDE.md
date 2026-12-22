# CLAUDE.md — pointers for future agents

Non-obvious things to know before diving into the code. Keep it terse: a pointer file.
Where the rest lives:

- how it works: `docs/ARCHITECTURE.md`, and each module's docstring
- the design numbers (layers, heights, parts, costs): `docs/agentlib/DESIGNS.md`, generated
  from the gate's snapshot; never quote them here
- why each hardware choice was made, dated: `docs/agentlib/DECISIONS.md`
- testing: `docs/agentlib/TESTING.md`; the plan and what's left: `docs/agentlib/ROADMAP.md`

## How to run things

Tasks live in `mise.toml` (AGENTS.md: use them, not raw `uv` / `npm`):

```bash
mise run view       # FastAPI + Vite (HMR); URL printed in startup banner (npm install: network)
mise run bake       # bake <store>/bakes/<design>.glb (the project store, .spiderpig/)
mise run guide      # ASSEMBLY.pdf + ASSEMBLY.md -> build/ (cached: an unchanged design ~5 s)
mise run build      # STEP/STL/DXF/BOM -> build/ (-- --profile: stage timings; a current
                    # --out is skipped, -- --force rebuilds)
mise run test-<module>  # one module's fast tier, seconds: linkage, planner, construction,
                        # hardware, strength, api, sim, server. Iterate with these
mise run test-viewer    # the viewer's tsc + vitest
mise run test-cradle    # the decanting cradles' fast tests (~15 s); the slow ones in chunks
mise run easel          # Sickle Easel checks. Also easel-cut, easel-cad and test-easel
mise run easel-plates   # pictures, via easel-data (scene) and easel-page (offline viewer)
mise run test-quick # the quick tier: -m 'not slow and not e2e', xdist -n 4
mise run test-fixtures  # rewrite the recorded fixtures (after an engine edit: they warn stale)
mise run test       # pytest, serial (runs viewer-build first; -m e2e for browser tests)
mise run gate -- compare ~/.cache/spiderpig/gate/merge-03123ee   # parts/plans/BOM/DXF identity
mise run gate -- doc ~/.cache/spiderpig/gate/<baseline>        # regenerate DESIGNS.md
mise run remote-test               # the full suite on the remote runner (may be down: AGENTS.md)
mise run remote-audit              # the Strider's modules audited at once there
mise run remote -- uv run python -m spiderpig.cli sim   # sims/bakes/anything there
mise run scorecard  # every ROADMAP number -> build/scorecard.json (~10 min; --gate/--full/
                    # --audit opt-in; -- --compare A B); docs/agentlib/scorecard-baseline.json
mise run doc-check -- --strict   # the docs' backticked names vs the code (CI blocks on it)
mise run lint       # ruff check, then lint-imports (the layers: pyproject.toml [tool.importlinter])
mise run pyright    # basic mode ([tool.pyright]); CI holds its error count
mise run audit      # do the parts fit and hold? (spiderpig/tools/audit.py; 75-120 s)
mise run explain    # each pipeline stage's verdict on a design
mise run precision -- --linkage palletizer --compare   # an output's error budget
mise run tune       # search crank phases for a smoother walk
mise run sim        # MuJoCo
mise run report     # compare every linkage -> build/linkages.json
mise run kill       # stop dev servers spawned from THIS worktree
mise run kill-port -- --port 5173   # force-stop whoever is on a port (orphan recovery)
mise run clean
```

`build`, `bake`, `guide`, `audit`, `explain`, `tune`, `sim`, `export`, `report`, `mcp`, `view`,
`precision`, `control` (driving a robot: an arm's kinematics, homing and Klipper config, a walker's or a mechanism's bus servos and `servos.json`; `api.export` writes the same files), `candidates` (a task's linkages, `api.candidates`) and `cad` are the subcommands of the `spiderpig` console script (`spiderpig/cli.py`; `spiderpig <command>
--help`; from a checkout `uv run python -m spiderpig.cli <command>`, or `mise run <command>
-- <options>`; `spiderpig mcp --store PATH` for an agent). E.g. `spiderpig bake --module
single --side`, `spiderpig bake --linkage
jansen --module double`. What every tool builds is a `spiderpig.config.BuildConfig`, which
validates itself; the build options are shared (`config.add_design_args` /
`add_build_args` / `config_from_args`), the server takes `linkage=`, `module=`, `phases=`,
`p.NAME=` (`config.design_from_query`). `--module` defaults to the linkage's own
(`config.default_module` / `default_robot`: a walker's `quad` or its `default_module`, the
robot; a mechanism's `single`, one side).

## Defaults today

- `BuildConfig()` is `linkage.DEFAULT` (Strider) in its `default_module`, the double robot,
  on the STS3215 servo.
- Constructions: `--pin chicago --pillar standoff --crank bolt` for a walker (their columns
  stock tubes cut to length and DIN 988 shims, nothing printed: a construction's `spacers`,
  `construction.pivots.common.Stock`); an arm's
  pivots are the approved arm's `--pin ball_pair --pillar ball_pair_pillar`, each bearing
  paired in a hub beside its link on ground shafts, preloaded (`construction/pivots/pair.py`),
  on 6.6 mm links (`config.DEFAULT_PIVOTS`, `KIND_FIT`; their McMaster models: `spiderpig
  cad`); the single bearings `--pin ball` / `--pillar ball_pillar` stay selectable. The `bolt` crank is single
  aluminium web plates on steel hex-standoff crankpins (`construction/crank/`); `bolt_round`
  is the round friction-clamped standoff. Nothing else exists (`config.REMOVED_CONSTRUCTIONS`,
  `config.REMOVED_PARAMS`: a removed key fails with its replacement), but a decanting
  cradle's own (the `hand` crank, its `rod516` pins and the rest of `config.PRODUCT_PINS`,
  its printed rings kept, `construction.axle.full_rings`: products, `Linkage.product`,
  `config.PRODUCT_*`; no motor, `controllers.motors_of`; the design record
  `docs/agentlib/DECANTER.md`).
- Sheets: links, rings and deck acrylic 3 mm (`BuildConfig.sheet`); frame 0.080 in 5052
  (`frame_sheet`); crank 0.100 in 6061-T6 (`crank_sheet`, `materials.thinnest_sheet`);
  centre plates by `chassis.centre_sheet`; aluminium links per `materials.LINK_SHEETS`.
- Sheets go to SendCutSend (the acrylic too since 2026-10-08, `--sheet acrylic_3mm_ponoko`
  for Ponoko); a service's sheet is a cutting line (`bom.CutRow`, `bom.cut_estimate`), in
  the BOM's and ORDER.md's totals.
- Per-linkage overrides are data in `spiderpig/config.py`: `LINKAGE_CRANKS` (TrotBot's heel
  and toe on `bolt_round`), `MODULE_CRANKS` (empty), `LINKAGE_CRANK_SHEETS`
  (`hoecken_pantograph` on 0.080 in 6061), `LINKAGE_TORQUE_LIMITS`; Klann variants' quads at
  `linkage.KLANN_QUAD`. `config.default_crank` / `default_crank_sheet` read them. A
  linkage's own pivots and roles: `LINKAGE_PIVOTS` (empty), `LINKAGE_ROLES`
  (`roles.default_key`), its links' sheets `materials.LINK_SHEETS`: `palletizer_reach` is the
  user's approved arm (the `mt4_compact` turret, stall homing and the camera; its links'
  sheets the plain `palletizer`'s too, `materials.PALLETIZER_LINKS`). The
  Chicago barrels a linkage stocks on a crank: `chicago.BARRELS` (the Strider's bolt crank),
  beside `MAX_BARREL`.
- Heads: `StackSpec.heads` "best": both placements searched, sunk first on a tie
  (`stack.plan_z.HEADS_ORDER`); a single-plate crank plans "gap_sink".
- Controllers (the role `controller`): what drives the design, then its servo's protocol
  (`controllers.BUS_DEFAULTS`): an STS3215 walker the deck's ESP32 kit, an XL330 / XL430
  walker `u2d2_dynamixel`, an arm `skr_pico_pi_zero`; a mechanism `none` unless named (a
  task's candidate names the board that speaks its servo: `api.tasks`), a hand-cranked
  cradle none. An arm's `servo` and `crank_sheet` stay at their defaults, any other refused
  (`config.ROLE_FIELDS`).
- Numbers (layers, height, parts, cost, audit verdict): `docs/agentlib/DESIGNS.md`.

## Environment

- `SPIDERPIG_STORE`: the project store (default `./.spiderpig`).
- `SPIDERPIG_PLAN_SECONDS`: the planner's CPU deadline, a job's, a head placement's jobs
  1.5 times it together (60; outside `engine_version`'s hash; a stored plan records the one
  its search had, `PlanReport.budget_s`; CI and the gate pin 3600).
- `SPIDERPIG_WORKERS=0`: no worker processes (`spiderpig/workers.py`; the planner's too).
- `SPIDERPIG_PLAN_WORKERS`: the planner's forked workers (`stack.drive.workers_for`; unset: up
  to `stack.drive.MAX_WORKERS`; one under xdist). The plan is the same with any number.
- `SPIDERPIG_FAB_CACHE=off`: no product fabrication cache (`spiderpig/fabcache.py`,
  `<store>/fab/`, keyed by `spiderpig/keys.py`'s code closure, the plan and the servo model).
- `SPIDERPIG_OCCT_THREADS`: OCCT's pool per process (`workers.occt_threads`; unset: every
  core). Reported numbers are tie-stable across it (`spiderpig.rounding`).
- `SPIDERPIG_OFFLINE=1` / `SPIDERPIG_SERVO_CAD=0` / `SPIDERPIG_CAD_CACHE`: servo CAD downloads;
  `SPIDERPIG_PART_CAD=0`: bought parts drawn from the catalog, not their vendor models
  (in the CAD cache's unpinned folder, filled by `spiderpig cad`); `SPIDERPIG_MCMASTER_STATE`: the
  saved McMaster session (`spiderpig cad login`); `SPIDERPIG_CAD_STRICT=1`: a wanted vendor
  model that can't be drawn raises `hardware.cad.CadError`, no parametric fallback (off by
  default, as the gate and audit run; `spiderpig cad check` tries every model so).
- `SPIDERPIG_VIEWER_DIST`: the built viewer the server mounts.
- `SPIDERPIG_DEV_ORIGIN_PORT`: set by `mise run view` for the API (the Vite port whose
  loopback pages may open its WebSockets).
- `SPIDERPIG_DIGEST_CACHE`: where `engine_version()` and `spiderpig/keys.py` keep their
  digests and each source's index (`off` recomputes).
- Tests: `SPIDERPIG_TEST_CACHE` (`~/.cache/spiderpig/test-cache/`; `off` builds afresh),
  `SPIDERPIG_TEST_CACHE_DAYS`, `SPIDERPIG_TIER_WORKERS` (a tier's `-n`),
  `SPIDERPIG_TEST_OCCT_THREADS`, `SPIDERPIG_SLOW_WARN_S`, `SPIDERPIG_REGEN`,
  `SPIDERPIG_REQUIRE_VIEWER_TESTS=1` (the walk-model parity test fails, not skips, without
  Node), `SPIDERPIG_SHOTS` (e2e screenshots).
- Remote: `SPIDERPIG_REMOTE`, `SPIDERPIG_REMOTE_DIR`, `SPIDERPIG_REMOTE_WORKERS`.
- Dev servers: `VITE_PORT`, `API_PORT`, `VITE_ALLOWED_HOSTS`, `SPIDERPIG_NO_BROWSER`.

Nothing in the environment changes a design's parts: a design's id holds everything that
shapes it. (The vendor-CAD switches, `SPIDERPIG_PART_CAD`, `SPIDERPIG_OFFLINE` and the CAD
cache's contents, change how bought parts are drawn, not what is bought or cut; the fab
cache and the build skip key on them.) In a sandbox, set TMPDIR to a roomy disk (pytest, OCCT and the gate write there).

## Ports and the viewer

The viewer is a Vite + TypeScript app under `viewer/src/`. In dev, Vite serves on a port
derived from a CRC32 hash of the worktree path (5500-5999) and proxies `/api` + `/ws` to
FastAPI on a similarly derived port (8500-8999), so parallel worktrees get stable ports
with no config: `mise run view` in each, bookmark the banner's URL. Override in
`mise.local.toml` (gitignored) when the auto-picked port collides:

```toml
[env]
VITE_PORT = "5173"   # pin the main checkout to the canonical port
API_PORT  = "8000"
VITE_ALLOWED_HOSTS = ".ts.net"   # extra Host names Vite and the API answer (`tailscale serve`)
```

The server refuses any other Host header with a 400 and a WebSocket from a foreign origin
(`spiderpig/server/app.py`). For single-port runs (e2e, prod-like) `mise run viewer-build`
first: its `outDir` is `spiderpig/viewer/dist` (package data, what a wheel ships; without
it `/` answers 503 and the API still works). `spiderpig view <design> [--store] [--port]
[--open]` serves that app with no Node on the machine (`docs/agentlib/API.md`, "View"; the
build options instead of an id go through `view.resolve_args`). Routes:
`/api/glb/{mode}?linkage=&module=&phases=&p.NAME=` bakes on demand into the store's
`bakes/` (`strider_double_robot-<bake key>.glb`: `server.app.bake_key`, the code, libraries
and CAD state as the fab cache keys them, so nothing stale is served; a design with no plan, e.g. TrotBot's heel at
`p.unit=7`, answers 422), `/api/pose/{mode}?...&j.q2=` (an arm's baked model posed at joint
angles, the viewer's joint sliders), `/api/walk`, `/api/linkages`, `/api/modes`, `/api/design/{id}`,
and `/ws/sim?linkage=&module=` (the design live in MuJoCo, `spiderpig/sim/live.py`).
`/decant.html` is the decanting cradles' page (`viewer/src/decant/`: a design picker, the 3D
cradle, its mechanism in SVG, the wine and a vessel, the flat pack), on `/api/cradles`,
`/api/cradle/{key}` (`cradle_report.motion`) and its `/room` and `/pack`
(`cradle_report.room`, `cradle_pack.flat_pack`).

## Baking the glTF — performance profiler

`spiderpig/bake.py` has a stage profiler, **on by default** (`--profile / --no-profile`;
`--log-level LEVEL`, `DEBUG` for per-class chatter), printing a summary through
`logging.getLogger("bake_gltf")` (a function-level profile: `python -m cProfile`). Stage keys: `1_reference_build` (template at `t=0`, the side design and plan,
every part fabricated), `2_mesh_share` (one mesh per congruence group, mass properties as
they are measured), `2_tessellate_total` + `2_tessellate.<kind>` (`mesh.mesh_part` per
shape, then `mesh.read_meshes` reads them all), `3_gltf_pack_geometry`,
`4_animation_sample_total` (`4.1_template_build`, `4.2_template_sample`: batched pose
propagation over the whole `ts` array, `4.3_trs_batch`: planar rigid fit per body;
hardware copies its host's motion, `Body.rigid_with`), `5_gltf_nodes_channels`,
`6_foot_path_extra`, `6b_drive_extra` (the drive data on the root node `walker`),
`7_serialize` (`pygltflib.GLTF2.save_binary`), and `bake_total`. Metrics: `n_frames`,
`n_legs`, `n_bodies`, `verts.*` / `tris.*`, `blob_bytes`, `gltf_bytes`,
`animation_channels`, `accessors`, `n_meshes`, `peak_rss_mb`; counters
`body_extract.calls`, `body_extract.static`, `mesh_shared`.

**Where the time goes** (measured 2026-10-08 at 8bfc039, `spiderpig bake --profile` of the
default Strider double robot, 3 runs, 20-core box at load ~4-6): `bake_total` 18.3-20.8 s;
`1_reference_build` 55-62 % (OCCT parts), `2_tessellate_total` 28-33 %, `2_mesh_share` ~9 %;
the frame loop (`4_*`) under 1 %. 391 bodies share 246 meshes. Re-measure before quoting.

The straight-line program of each linkage (`spiderpig/linkage/engine.py`) is compiled once
per process; a leg's phase is a time shift (before `19e020e` the symbolic solve ran per leg
per frame). Don't reintroduce per-leg or per-frame solves.
One profiler class, `spiderpig/tools/profiler.py`'s `Profiler` (outside the engine's hash):
the bake's (`bake._profiler`, logger `bake_gltf`) and `spiderpig build --profile`'s
(`build_profile.STAGES`). Add a bracket with `prof.timed("label")`, `prof.bump(...)`,
`prof.set_metric(...)`.

## Repository map

Everything Python is the `spiderpig` package (`pyproject.toml`, hatchling; `uv sync`
installs it editable). Engine layers, enforced by `lint-imports` (no exceptions): kinematics
→ linkage → stack → construction → fabricate → (sim | stages | urdf) → (bake | build | strength |
precision | guide | control) → (api | pose) → (mcp | server | cli); `spec` and `task`
sit under the pipeline, as the part registries do (`actuators`, `roles`, `fabmethods`).

| path | role |
|---|---|
| `spiderpig/linkage/` | symbolic core: `engine.py` (`Linkage`, compiled once; registry `get`; `LegSolution`), `checks.py`, `assembly.py` (leg template, `build_module_template`) |
| `spiderpig/linkages/` | one module per linkage family, auto-registered; `mechanisms.py` the one-sided mechanisms; `palletizer.py` the first arm (kind `arm`: ranged inputs, no crank, a tour) |
| `spiderpig/mechanism.py` | `Body` / `Joint` / `Mechanism`; `MechanismTemplate` for batched sampling. Planar: z = 0 |
| `spiderpig/stack/` | the layer planner: `geometry.py`, `topology.py`, `plan.py` (`StackSpec`, `StackPlan`), `search.py` (`StackProblem`), `plan_z.py` (`finalize`), `verify.py` |
| `spiderpig/stack_pool.py`, `stack_symmetry.py` | the planner's opt-in workers and mirrored-leg symmetry |
| `spiderpig/construction/` | one group per functional part (`base.py` the contract): `axle.py`, `crank/` (`BoltCrank`: `bolt.py`, `hex.py`, `web.py`, `capacity.py`, `plates.py`), `route.py` (the crank's router), `pivots/` (`standoff.py`, `chicago.py`, `ball.py`, `pair.py`), `transmissions/` (an arm's drives: `belt.py`), `rotary/` (an arm's turntable: the `mt4_compact` preset, `turret.py` its plan, `base_pair.py` its parts), `tools.py` (an arm's tool), `plates.py`, `chassis.py`, `deck.py`, `robot.py` (`LAYOUTS`: a walker's two sides, an arm's turret), `assembly.py` (`ROBOT_ORDER`, the hooks' records), `underside.py`, `wobble.py`, `contract.py`, `envelope.py`, `joints.py` (`ErrorTerms`) |
| `spiderpig/servos/` | `ServoSpec`, the drive group (`mount.py`), models and CAD cache |
| `spiderpig/easel/`, `viewer/src/easel/` | Sickle Easel folding pourer, checks, order files and viewer. See [design and build](docs/agentlib/pourer/easel/README.md) |
| `spiderpig/linkages/decanters.py`, `construction/cradle.py`, `construction/handcrank.py`, `cradle_report.py`, `cradle_structure.py`, `hardware/cradle_catalog.py` | the decanting cradles (a product: `docs/agentlib/DECANTER.md`): the linkages, the cradle box, stand and base plate, the hand-cranked worm drive, the report (swing, loads, stand, strength), the structure from the statics' force vectors (links chord by chord, posts on the box, frame members), the bought parts |
| `spiderpig/actuators/` | stepper motors for an arm's inputs (`StepperSpec`: holding stiffness, microsteps); `controllers.py` (the role `controller`: a robot's electronics, matched to its motors); `sensors.py` (`SENSORS`: every joint's homing sensor, the turntable's included) |
| `spiderpig/hardware/` | catalog, sources, the one screw table (`fasteners.py`), mass and material constants (`mass.py`), BOM (`bom.py`, `shims.py`), `order.py` (`ORDER.md`), vendor CAD (`cad.py`) |
| `spiderpig/config.py` | `BuildConfig`, defaults per linkage, removed keys, CLI args, query parsing |
| `spiderpig/roles.py`, `fabmethods.py` | the construction roles (`BuildConfig.roles`: every later kind of part) and the fab methods, as registries |
| `spiderpig/materials.py` | sheets, thinnest sheet per role, gap options |
| `spiderpig/manufacture.py` | the cut rules (SendCutSend / Ponoko) |
| `spiderpig/fabricate.py` | `design_side()`, `fabricate_side()`, `fabricate()` |
| `spiderpig/fabcache.py`, `keys.py`, `uptodate.py` | the fabrication cache, incremental cache keys, the build skip |
| `spiderpig/shapes.py`, `rounding.py` | build123d primitives; tie-stable reported numbers |
| `spiderpig/mesh.py` | `mesh_part` + `read_meshes` (the bake), `tessellate` / `tessellate_many` (the MJCF's hulls), `export_stl` |
| `spiderpig/layout.py` | DXF sheets and per-part DXFs, kerf per sheet, `fidelity` |
| `spiderpig/workers.py` | `submit`: package functions in fresh processes (OCP holds the GIL) |
| `spiderpig/strength.py` | joint and link safety factors at the sim's loads |
| `spiderpig/precision.py` | the error budget at the output: pin play through the constraints, levers, tolerances, heat, a turret's yaw and tilt |
| `spiderpig/control/` | driving a robot (`spiderpig control`; `files.py`: the files `api.export`'s `control` format writes): an arm's IK/FK (`ArmModel`), steps (`Axis`), homing, calibration, Klipper config, a Moonraker host; a crank-driven design's bus servos (`servos.py`: IDs, phases, forward sense, each crank's zero, `servos.json`), a walker's too |
| `spiderpig/kinematics/`, `urdf.py` | spatial joints over the side (`RobotTree`: the bake and the URDF read it); an arm's URDF |
| `spiderpig/walk.py` | quasi-static walk model (`viewer/src/drive/model.ts` is its twin) |
| `spiderpig/sim/` | MuJoCo: `mjcf.py` (every kind's model), `run.py` (a walk; `hold`: a design that doesn't walk held at its pose; `turn`: a crank driven one turn), `live.py` (`/ws/sim`), `loads.py` |
| `spiderpig/bake.py`, `build.py` | the `.glb` bake; STEP/STL/DXF/BOM/ORDER.md |
| `spiderpig/guide/`, `labels.py` | the assembly guide (`docs/agentlib/GUIDE.md`); the part labels (SP8-0.7, LK75x27, M3-BH-8) the print and cut files share |
| `spiderpig/explain.py`, `recommend.py` | stage verdicts; fixes checked by re-running the stage |
| `spiderpig/spec.py`, `task.py`, `api/`, `failure.py`, `verify.py`, `design.py`, `store.py` | the agent surface (`docs/agentlib/API.md`): a `Task` (walk, place, trace) before any linkage, its candidates ranked (`api/tasks.py`); the output's error budget as a stage (`api/accuracy.py`) |
| `spiderpig/stages/` | under bake/build and the API (which re-exports them): `resolve.py` (`resolve`, `spec_of`), `records.py`, `reports.py`, `planning.py` (`check`, `plan`, `plan_config`) |
| `spiderpig/mcp/` | the MCP server over the API (`jobs.py`, `outputs.py`, `guide.md`) |
| `spiderpig/server/app.py`, `view.py` | the viewer's FastAPI app; `spiderpig view` |
| `spiderpig/cli.py`, `tools/` | the console script; audit, tune, sim, export, report, dev, remote, cad, candidates |
| `viewer/` | the Vite + TypeScript three.js client (`src/drive/`: drive mode) |
| `tests/` | `conftest.py` (factories), `cache.py`, `_ctx.py` (seams), `tiers.py`, `gate/`, `doc_check.py`, `scorecard.py` |

## Pipeline contract

1. **Symbolic**: a `Linkage`'s steps (`spiderpig/linkages/*.py`), sympy over earlier points,
   `t` and the params (a crank's angle, or a ranged linkage's tour over its inputs' box);
   `O` the crank centre or a drive's pivot, y up, a walker's feet lowest.
2. **Compiled**: `Linkage.compiled` once; `LegSolution(orientation, phase).evaluate(ts)`.
3. **Template**: `MechanismTemplate`, one *side* (a leg module: single, double, decker, quad).
4. **Rationalized**: `fabricate.design_side(tmpl, config)`: groups in dependency order
   (drive, crank, axles, links, frame), their claims, the layer plan.
5. **Fabricated**: `fabricate(tmpl, config, t)`: each group builds inside its claims;
   plates are cut last; the robot mirrors the side and adds the chassis.
6. **Serialized**: `spiderpig/build.py` or `spiderpig/bake.py`.

Every stage says what fails (`spiderpig explain` prints them): `AssemblyError`,
`OutputError`, `ConstructionError`, `ClearanceError` (`NoCrankPoint`), `PlanError` with
blockers, and `recommendations` (`stack.Recommendation`) only once re-running passes. A new
construction or claim raises with a reason (`Unbuildable`) and declares its keep-outs.
Correct by construction: claims of different groups never meet over the cycle, and
`construction.contract` checks each part lies inside its own claims.

To add: a **construction**, `dims(ctx)` (validation, its claims' radii) and
`realize(group, build)`, registered in `spiderpig/construction/__init__.py`, then the
contract tests; a **group**, a `construction.base.Group` subclass (`claims`, `realize`,
`keepouts` / `interface`, `cuts`) appended to `construction.GROUP_FACTORIES` in dependency
order; a **leg module**, a `linkage.Module` in `linkage.MODULES` or a linkage's `modules`;
a **linkage**, a module in `spiderpig/linkages/` (`tests/test_linkage.py` checks it).

## The planner

`stack.StackProblem.solve()` finds the best plan under `StackProblem.key`: the lowest stack in
mm, then the crank route's cost, the stock parts' cost, the parts printed (a walker's
objective is "layers": fewest layers, then the route, ties to the lower plan found; an arm's,
with no crank, "layers_height": fewest layers, then the lowest in them, proven, then the
shortest axle spans; `config.plan_objective`, `stack.plan.OBJECTIVES`).
Static facts first (keep-outs, the crank's facts); then jobs (`stack/drive.py`), one stack size
and one head placement each (both placements, side by side), in forked workers
(`stack_pool.py`) or here with the same answer: a short job per size until one plans, then the
proof, a full job for every size the objective needs (on the height, each whose least height,
`StackProblem.size_lb`, isn't over the best). A job is `_Search`: forward checking, the router
as a sub-check, backjumping, learned nogoods, branch and bound (`_Search.lb_height`). The
search's z is a bound of every plan (`stack.bound_layout`): a claim refuses a search's layout
only on a bound valid for every completion (`Layout.t_hi`, `span_hi`). Then the exact route
(`CrankRouter.route`, `JointRules`), the plan's z (`finalize`: its gaps as low as it builds,
not under what a standoff holds it at, `Claim.hold`) and `verify_plan`. Budgets
(`StackSpec.quick_nodes`, `max_nodes`, `max_total_nodes`, `max_seconds`) bound effort,
never validity: a plan found unproven says so (`StackPlan.optimal`, `proof`). Sizes up to
`StackSpec.max_top`. `tests/brute.py` is the independent brute force (`brute.lowest`).
Details: `docs/ARCHITECTURE.md` §5, `spiderpig/stack/drive.py`, `spiderpig/stack/search.py`.

Physical rules the claims encode: a crank crosses a rider's layer only along its crankpin
(a built-up crankshaft, webs either side of each rider); layers 0 and `top` hold only the
frame plates and what sits in their holes; every link on an axle is held in its layer on
both sides.

## House rules

- Don't add `print` statements to the bake path — use the `bake_gltf` logger. Keep the
  profiler's stage keys stable (scripts parse them).
- Don't put Z into joint poses. Z is the stack plan's job.
- How a part goes on is its construction's `assembly` hook (`construction/assembly.py`);
  a new construction adds one or gets generic steps. The hooks stay out of the fab key.
- A group builds only inside its own claims; keep `check_side` at `[]`.
- A change that alters parts: run the identity gate before and after (baseline
  `merge-03123ee`, `docs/agentlib/TESTING.md`), list each intended diff, leave `mise run
  audit` green, and regenerate `docs/agentlib/DESIGNS.md` with a new baseline.
- Docs: no layer counts or heights outside DESIGNS.md; a dated decision goes to
  DECISIONS.md, not here; `mise run doc-check -- --strict` must pass.
- One density table, one OCCT mass query: `spiderpig/hardware/mass.py`. One screw table:
  `spiderpig/hardware/fasteners.py`. One shim loop: `bom.stack`.
- Caches are keyed, never trusted blindly: the fabrication cache and the test cache follow
  `spiderpig/keys.py`; a plan from the store is re-made and `verify_plan`ed. Never key a
  cache on less than what shapes its output.
- Tests: read the session factories (`design` / `side` / `robot` in `tests/conftest.py`),
  never mutate them. Unit tests go through seams (`tests/_ctx.py`); a test marked
  `no_fabricate` fails if it fabricates. Every test over ~5 s is `slow`; a heavy
  parametrized check keeps one cheap case quick (`tests/tiers.py` `quick()`). xdist-safe:
  write under `tmp_path`, free ports only.
- Iterate with the module tiers; before handing back run the gate on product edits and the
  full suite (`mise run remote-test`, or locally `pytest -m 'not e2e' -n 12`).
- An agent's step stays under 5 min (a longer one outlives the prompt cache): no
  foreground wait loops; a longer job runs in the background in chunks of a few minutes
  (the slow cradle tests by `docs/agentlib/TESTING.md`'s Chunks, never the whole file; the
  gate per design, `--designs`); a step that goes over is reported and its cause found.
  A helper agent runs in the background (`run_in_background: true`) while its caller
  works on (a foreground helper blocks its caller for its whole run), and its brief
  carries these rules: no sleep-waits, steps under 5 min.
