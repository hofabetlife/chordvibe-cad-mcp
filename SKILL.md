---
name: mcp-cad
description: >-
  Operational guide for AI agents using the MCP-CAD Engine server (69 tools):
  parametric 3D CAD (FeatureTree DAG, extrude_sketch, linear/circular/mirror
  patterns, fillet_edges/chamfer_edges/shell_part, manifold-rust CSG), assembly
  mating (mate_parts), mesh topology verification, named faces, single- &
  multi-part static FEA (TET4/TET10), rigid-body kinematics/dynamics (f64 DAE),
  coupled nonlinear dynamics (HHT-alpha, plasticity, contact, fracture), organic
  sculpting (Z-Sculpt & Dyntopo), offscreen rendering (multiview_2x2,
  clip_plane), STEP/3MF/GLB/STL/project I/O, and --tool-profile filtering.
---

# MCP-CAD Agent Guide

> **CRITICAL**: **Do NOT read Rust source code in `crates/**/*.rs`.** All tool contracts, coordinate conventions, and rules are defined here and in MCP `tools/list` (consult [`docs/MCP_API_REFERENCE.md`](docs/MCP_API_REFERENCE.md) only if an edge-case schema detail is needed).

---

## 1. Core Rules (Read First)

1. **Units — millimeters (`mm`) by default**:
   - Linear dimensions, radii, coordinates, gear modules, pitches, tolerances, and bounds use `mm` (override globally via `set_units` or per call via `"length_unit": "mm" | "m"`).
   - **STL files (`export_stl`, `import_stl`)**: both default to `stl_unit: "mm"` (`"mm" | "m"` on `export_stl`; `"mm" | "m" | "auto"` on `import_stl`, where `"auto"` uses `"mm"` if `max_extent > 10.0` else `"m"`). Always pass `"stl_unit": "m"` when working with legacy meter-encoded STLs.
   - **Other exports**: `export_step` and `export_3mf` export in `mm`; `export_glb` supports `glb_unit: "m" | "mm"`.
   - Physical units are **invariant** to `length_unit`: force `N`, torque/moment `N·m`, stress/pressure `MPa`, Young's modulus `GPa`, FEA displacement `mm`, mass `kg`, density `kg/m³`, CAD/joint angles `deg` (or `rad` via `limits_unit`), motor angular velocity `rad/s`, linear velocity `m/s`, gravity `m/s²`, time `s` / `ms`.
2. **Coordinates — right-handed, Z-up, centered at `[0, 0, 0]`**:
   - **`box` axis trap**: `width` is along **X**, `height` is along **Y**, `depth` is along **Z** (`Z in [-depth/2, +depth/2]`). Axial primitives (`cylinder`, `cone`, `polygon_prism`, `helix`, `coil_spring`) use `height` along **Z** (`Z in [-height/2, +height/2]`).
   - **Z-up gravity**: `PhysicsWorld` / `run_physics_simulation` defaults to `[0.0, 0.0, -9.81] m/s²` (`-Z`), controllable per run via `gravity: [gx, gy, gz]`.
3. **FeatureTree DAG semantics & fast iteration**:
   - First `add_feature_primitive` (or `extrude_sketch`) creates the base solid; every subsequent `add_feature_primitive` or `extrude_sketch` on the same `part_id` **auto-unions (`csg_union`)** rather than overwriting.
   - `cut_hole` and `cut_helical_groove` **auto-subtract (`csg_difference`)**.
   - Across two distinct parts, use `boolean_union`, `boolean_difference`, or `boolean_intersection` (mutates `target_part_id` in place unless `new_part_id` is given; `keep_tool` defaults to `true`).
   - Fix mistakes in 1 call instead of rebuilding: `manage_feature` (`delete` | `suppress` | `unsuppress`), `modify_feature`, `update_part` (swap `material`, `name`, `is_fixed`, `color`), `clone_part`, `manage_joint` (`delete` | `modify`), `reset_physics_state`, `clear_scene`.
4. **Use named faces, not raw coordinates**:
   - Call `query_part_geometry` before FEA, mating, or edge finishing to get `faces` (`"left"`, `"right"`, `"cap_top"`, `"cap_bottom"`, `"side"`, `"hole_wall:feat_N"`, `face_id`), then bind constraints, loads, `mate_parts`, `fillet_edges`/`chamfer_edges`, or `shell_part` by name or `where` filter.
5. **Mesh quality gate**:
   - Always call `validate_mesh` after booleans, `cut_hole`, `cut_helical_groove`, `fillet_edges`, `chamfer_edges`, `shell_part`, or `sculpt_stroke`. Run `run_fea_analysis` and `export_stl` only when `status == "PASS"` (`is_valid_solid: true`, `fea_ready: true`).
6. **FEA defaults & staleness (`STALE`)**:
   - `run_fea_analysis` defaults to `accuracy_mode: "standard"` + `element_order: 2` (**TET10**). Passing `element_order: 1` (or `accuracy_mode: "fast"`, linear **TET4**) emits warning `TET4_SHEAR_LOCKING_RISK`. Supports single-part (`part_id`) and multi-part assembly FEA (`part_ids` + optional `tied_contacts`).
   - Any geometry or material edit (`add_feature_primitive`, `extrude_sketch`, `cut_hole`, `modify_feature`, `manage_feature`, `update_part` on `material`, `transform_part`, `mate_parts`, `fillet_edges`, `chamfer_edges`, `shell_part`, `boolean_*`, `sculpt_stroke`, `subdivide_mesh`) increments `part.revision` and marks prior FEA results `STALE`—re-run FEA. `tessellate_part` and cosmetic `update_part` (`color`, `name`) updates do **not** invalidate `revision` or FEA.
7. **Tool profiles & Error recovery (`isError: true`)**:
   - Server supports `--tool-profile <full|engineering|cad_basic>` (`full`: all 69 tools; `engineering`: 66 tools excluding `sculpt_stroke`/`subdivide_mesh`/`remesh_mesh`; `cad_basic`: 40 core modeling, assembly, validation, export, and project tools).
   - On `isError: true`, `result.content[0].text` contains `{"error": {"code", "message", "param", "hint", "retryable", "details"}}`. Fix `error.param` using `error.hint` and `error.details` instead of retrying blindly.

---

## 2. Task Routing

| Goal | Recommended Call Sequence |
|---|---|
| Inspect existing scene / reset | `get_scene_summary` (compact overview) or `list_parts`; `clear_scene` for a clean slate |
| Standard component/assembly | **`apply_recipe`** (`flanged_bushing` \| `stepped_shaft` \| `gear_transmission` \| `coil_spring`) |
| Internal ring gears & splines | `add_feature_primitive` (`primitive_type: "internal_gear"` / `"ring_gear"` with automatic zero-phase meshing on `+X`, or `"spline"` for DIN 5480 involute / DIN 5462 straight shafts & sleeves) |
| ISO metric threads with 45° chamfer | `cut_helical_groove` (`thread_spec: "M16x2.0"`, `height`, `start_z`, `is_internal`, `lead_in_chamfer: true`, `lead_out_chamfer`) |
| 2D profile with holes & corner fillets | `extrude_sketch` (`profile`, `holes`, `depth`, `plane`, `corner_fillet_radius`) |
| Helical coil spring / wire spiral | `add_feature_primitive` (`primitive_type: "helix"` / `"coil_spring"`) or `apply_recipe("coil_spring")` — never invert `cut_helical_groove` |
| Bolt circles, grids, symmetry | `linear_pattern`, `circular_pattern`, `mirror_part`, `clone_part` |
| Edge fillets, chamfers, hollowing | `fillet_edges`, `chamfer_edges`, `shell_part` → `validate_mesh` |
| Assembly alignment & clearance | `mate_parts` (`coincident` \| `concentric`) → `measure_distance` / `check_interference` |
| Build a part atomically | `batch_cad_operations` (`create_part` → `set_requirements` → `add_feature_primitive` / `extrude_sketch` → `cut_hole`) |
| Axisymmetric part (shaft, flange, bowl) | `add_feature_primitive` with `primitive_type: "revolve"` (cleaner than stacking cylinders) |
| Undo / swap material / paint / fix DAG | `manage_feature` (`delete` \| `suppress` \| `unsuppress`), `modify_feature`, `update_part` (`material`, `color`, `name`, `is_fixed`) |
| Paint individual parts | `create_part` / `update_part` / `clone_part` with `color` (`"#RRGGBB"`, `"#RRGGBBAA"`, `"red"`, `[r,g,b]`; `null`/`"default"` resets) |
| Check mesh & simplify long DAG | `validate_mesh` → `optimize_feature_tree` (`apply: true`) → `validate_mesh` |
| Static structural FEA (single or assembly) | `validate_mesh` → `query_part_geometry` → `run_fea_analysis` (`part_id` or `part_ids` + `tied_contacts`) → `get_fea_heatmap_image` |
| Analytical spur gear tooth strength | `check_gear_strength` (via `part_id` or `module`, `teeth`, `face_width`, `torque`) |
| Mechanism kinematics & dynamics | `create_part` (`is_fixed: true` frame) → `create_joint` (`manage_joint` to edit) → `analyze_mechanism` → `check_interference` / `sweep_joint` → `set_joint_motor` → `run_physics_simulation` (`reset_physics_state` to re-run from $t=0$) |
| FEA under dynamic simulation loads | `run_physics_simulation` → `get_part_load_cases` → `run_fea_from_simulation` |
| Impact, plasticity, contact, fracture | `bake_coupled_simulation` → `query_simulation_frame` |
| Organic sculpting (Z-Sculpt & Dyntopo) | `add_feature_primitive` (`sculpt_clay_sphere` \| `sculpt_bust_blank`) → `subdivide_mesh` → `sculpt_stroke` → `validate_mesh` |
| Visual inspection (headless) | `capture_viewport` / `get_fea_heatmap_image` (`layout: "multiview_2x2"`, `clip_plane`, `camera_orbit`, `show_annotations`) |
| Interactive desktop 3D window | `open_preview_window` |
| Persist / load / manufacture | `save_project` / `load_project` / `export_step` / `export_3mf` / `export_glb` / `export_stl` / `import_stl` |

---

## 3. Playbooks

### A. Parametric Part, Sketching, Finishing & Static FEA
Flow: `get_scene_summary` → `batch_cad_operations` (or `extrude_sketch` + `linear_pattern` / `circular_pattern` / `fillet_edges` / `chamfer_edges` / `shell_part`) → `validate_mesh` → `query_part_geometry` → `run_fea_analysis` → `check_requirements` → (on `FAIL`: `modify_feature` / `manage_feature` / `update_part` → repeat) → `get_fea_heatmap_image` → `export_step` / `export_3mf` / `export_stl` / `save_project`.

1. **Atomic pipeline with `$ref`, `vars`, `response_mode`, and `post_check` (`batch_cad_operations`)** (no nested batches; rolls back fully on error):
   - Bind step outputs with `"as": "alias"` and reference them via `$alias.field`, `$prev.field`, `$0.field`, `$vars.k` / `$k`, array filters `$g.faces[role=left].name` (or `.id`), wildcard projections `$g.faces[kind=plane]*.name`, or string interpolation `"${p.part_id}_v2"`.
   - Use `"response_mode": "summary" | "last_only"` to shrink reply size, and `"post_check": { "validate_mesh": true, "query_geometry": true, "check_requirements": true, "scene_summary": true, "capture_viewport": true }` to verify and render in the same call.
```json
{
  "vars": { "w": 100.0, "hole_r": 5.0 },
  "operations": [
    { "as": "p", "tool": "create_part", "params": { "part_id": "bracket", "name": "Support Bracket", "material": "aluminum_6061_t6" } },
    { "tool": "set_requirements", "params": {
        "part_id": "$p.part_id", "auto_check": true,
        "requirements": [
          { "id": "req_bbox", "type": "bbox_max", "dims": [120.0, 40.0, 30.0] },
          { "id": "req_mass", "type": "mass_max", "kg": 0.35 },
          { "id": "req_mesh", "type": "mesh_valid", "expected_genus": 1 },
          { "id": "req_fos",  "type": "min_safety_factor", "value": 2.0, "fea_case": "tip_load" }
        ]
    }},
    { "tool": "add_feature_primitive", "params": { "part_id": "$p.part_id", "primitive_type": "box", "params": { "width": "$w", "height": 20.0, "depth": 20.0 } } },
    { "tool": "cut_hole", "params": { "part_id": "$p.part_id", "position": [30.0, 0.0, 0.0], "normal": [0.0, 0.0, 1.0], "radius": "$hole_r", "through": true } }
  ],
  "response_mode": "summary",
  "post_check": { "validate_mesh": true, "query_geometry": { "where": { "kind": "plane" } } }
}
```

2. **2D sketch extrusion, patterns & edge finishing**:
   - **`extrude_sketch`**: Extrudes a closed 2D `profile` with optional `holes`, `corner_fillet_radius` (eliminates sharp internal corners in L-brackets/slots before FEA), `centered`, and `plane` (`"xy" | "xz" | "yz"`), tagging faces `cap_top`, `cap_bottom`, `side_*`, `inner_wall_*`:
     ```json
     {
       "part_id": "l_bracket",
       "profile": [[0, 0], [80, 0], [80, 12], [12, 12], [12, 60], [0, 60]],
       "holes": [[[25, 4], [45, 4], [45, 8], [25, 8]]],
       "depth": 30.0, "plane": "xy", "corner_fillet_radius": 3.0, "centered": true
     }
     ```
   - **`linear_pattern` / `circular_pattern` / `mirror_part`**: Replicate a `feature_id` (e.g. a bolt hole) or the whole part along 1D/2D `direction`/`count`/`spacing`, around `axis_origin`/`axis_direction` with `count`/`total_angle_deg`, or across `"xy"|"xz"|"yz"` / `{origin, normal}`.
   - **`fillet_edges` / `chamfer_edges` / `shell_part`**: Round/bevel edges (optionally scoped by `face_a`, `face_b`) or hollow a solid leaving `wall_thickness` with `open_faces` removed. Always follow with `validate_mesh`.

3. **Validate mesh & inspect planar faces** (`validate_mesh`, then `query_part_geometry`):
```json
{ "part_id": "bracket", "expected_genus": 1 }
```
```json
{ "part_id": "bracket", "where": { "kind": "plane" } }
```

4. **Run static FEA (`run_fea_analysis`)**:
   - Defaults to `"accuracy_mode": "standard"` and `"element_order": 2` (**TET10**). Passing `"element_order": 1` or `"accuracy_mode": "fast"` emits warning `TET4_SHEAR_LOCKING_RISK`. Add `"convergence_study": true` for Coarse→Medium→Fine Richardson extrapolation.
   - Supports **multi-part assembly FEA** via `"part_ids": ["bracket", "plate"]` and optional `"tied_contacts": [{ "part_a": "bracket", "face_a": "bottom", "part_b": "plate", "face_b": "top", "tolerance": 0.5 }]` (auto-detected if omitted).
```json
{
  "part_id": "bracket",
  "fea_case": "tip_load",
  "mesh_density": "medium",
  "element_order": 2,
  "accuracy_mode": "standard",
  "fixed": [{ "face": "left" }],
  "loads": [{ "face": "right", "force": [0.0, -500.0, 0.0] }]
}
```
> `loads[]` supports `"force": [Fx, Fy, Fz]` (`N`, area-distributed), `"pressure": P` (`MPa`, positive pushes inward along `-normal`), and `"moment": [Mx, My, Mz]` (`N·m` about face centroid).

5. **Check requirements, inspect & iterate** (`check_requirements`, `get_fea_heatmap_image`, `capture_viewport`):
   - Both `capture_viewport` and `get_fea_heatmap_image` support all 6 views (`"isometric"|"front"|"back"|"left"|"right"|"top"|"bottom"`), `camera_orbit: {azimuth_deg, elevation_deg, zoom?}`, `camera_eye`/`camera_target`, `layout: "single" | "multiview_2x2"` (4-up iso/front/top/right in 1 PNG), `clip_plane: "mid_x"|"mid_y"|"mid_z"|{origin, normal}`, and `show_annotations: true`.
```json
{ "part_id": "bracket", "layout": "multiview_2x2", "show_annotations": true, "width": 800, "height": 600 }
```
If `min_safety_factor` fails: either upgrade material in 1 call via `update_part`, or fetch `feature_id` via `get_feature_tree`, adjust dimensions with `modify_feature` (or delete/suppress with `manage_feature`), and re-run `validate_mesh` → `run_fea_analysis` → `check_requirements`.

### B. Assembly Mating, Mechanism Kinematics & Simulation-Driven FEA
1. Create a fixed frame (`create_part` with `"is_fixed": true`) or reference built-in `"ground"` / `"world"` (**never** name a user part `"ground"` or `"world"`).
2. Create moving links (`is_fixed: false`) or duplicate hardware with `clone_part`, then align face-to-face or axis-to-axis using **`mate_parts`** (`mate_type: "coincident"` with `flush`/`offset`, or `"concentric"` with `axial_offset`) and verify clearances with **`measure_distance`** (exact surface/centroid distance, normal angle, coaxiality). Manual positioning via `transform_part` is also available.
3. Connect with `create_joint` (`revolute`, `prismatic`, `spherical`, `fixed`, `gear`): `anchor_a`/`anchor_b` are local `[x, y, z]` in `length_unit`; `limits` are `deg` (`revolute`, or `rad` via `limits_unit`) or `length_unit` (`prismatic`); `gear` requires `axis_a`, `axis_b`, and `ratio` or `teeth_a` + `teeth_b`. Pass `"contacts_enabled": true` (optionally with `"contact_exclusion_radius"` around the hinge anchor so pin/clevis clearance doesn't jam the joint) on joints where physical self-collision/hard-stops between adjacent links should be enforced. Edit or remove joints via `manage_joint` (`"modify"` | `"delete"` | `"enable"` | `"disable"`).
4. Verify mobility and clashes **before** running motors:
   - `analyze_mechanism`: `{}` (checks Grübler + Jacobian SVD `dof_numeric`, `redundant_joint_ids`, `joints_at_limits`, `floating_parts`)
   - `check_interference`: `{ "ignore_joint_types": ["gear"], "penetration_tolerance": 0.1 }` (**avoid blunt `"ignore_adjacent": true`** — it hides structural overlaps between `revolute`/`prismatic`/`fixed` links like `upper_arm ↔ forearm`; prefer `"ignore_joint_types": ["gear"]` + optional `"ignore_pairs"` / `"penetration_tolerance"`, and always check `skipped_adjacent_interferences` & `warnings` if `"ignore_adjacent": true` is ever used)
   - `sweep_joint`: `{ "joint_id": "j_crank", "from": 0.0, "to": 180.0, "steps": 36, "ignore_joint_types": ["gear"] }` (non-mutating sweep; reports `first_collision_value`, `lockup_value`, `safe_travel_range`, `min_clearance`, `skipped_adjacent_interferences`, `warnings`)
5. Actuate & simulate (`set_joint_motor` works **only** on `revolute` [`rad/s`, `N·m`] or `prismatic` [`m/s`, `N`]; **always pass the full multi-frame `duration_seconds` in a single `run_physics_simulation` call — never step 1 frame at a time in a loop**; Z-up `gravity` defaults to `[0.0, 0.0, -9.81] m/s²`; dynamic concave/hollow parts like internal ring gears and stepped carriers automatically use exact dual-BVH `trimesh` colliders under `collider_type: "auto"`, overridable per-part via `create_part`/`update_part` or globally via `collider_mode`, with optional `contacts_enabled`, `contact_ignore_pairs`, `joint_contacts_mode` (`"per_joint"|"non_gear"|"all"|"none"`), `joint_contact_exclusion_radius`, and `adjacent_penetration_tolerance`; always inspect BOTH `collisions` AND `adjacent_penetrations`/`warnings` in the response — `adjacent_penetrations` flags non-gear jointed links that penetrated while their solver contacts were disabled; call `reset_physics_state` between parameter sweeps to reset poses/velocities/clock to $t=0$):
```json
{ "joint_id": "j_crank", "target_velocity": 6.283, "max_force": 50.0 }
```
```json
{ "duration_seconds": 1.0, "step_size_ms": 10.0, "gravity": [0.0, 0.0, -9.81] }
```
6. Transfer peak joint reactions and inertial loads to FEA (`get_part_load_cases` optional; `run_fea_from_simulation` applies 3-2-1 inertial relief):
```json
{ "part_id": "crank_arm", "select": "peak_force", "mesh_density": "medium", "element_order": 2 }
```

### C. Coupled Nonlinear Dynamics (Impact, Plasticity, Contact, Fracture)
Use `bake_coupled_simulation` + `query_simulation_frame` for transient deformable dynamics (implicit `HHT-alpha`, J2 plasticity, continuum damage/erosion with fragments, Coulomb contact). With `"use_physics_joints": true` (default), active `PhysicsWorld` joints/motors are coupled automatically.
- **Simulate all frames in ONE call**: Configure `duration_s` and `dt_ms` (or `output_fps` / `max_frames`) so the solver generates the entire multi-frame timeline (e.g., 15–50+ frames) in a single run. **Never** run 1-frame simulations in a loop.
- **Always use `"accuracy_level": "standard"` by default**: Especially on multi-body contact or gear assemblies, `"high"` (medium TET4) and `"ultra"` (curved TET10) can take 30–90+ seconds just for the first Newton-Raphson contact step.
- **Do not cancel while `frames_cached: 1, step_count: 0`**: At $t = 0$, the server immediately caches Frame 0 (`frames_cached: 1`) and then solves step 1. Wait for completion using `"wait_timeout_ms": 30000` (up to `120000` ms); both `action: "bake"` and `action: "status"` wait until the **entire simulation finishes** (or the timeout expires) rather than waking up after 1 frame.
```json
{
  "action": "bake",
  "accuracy_level": "standard",
  "part_ids": ["beam_1"],
  "duration_s": 0.02,
  "dt_ms": 1.0,
  "enable_plasticity": true,
  "enable_fracture": true,
  "enable_contact": true,
  "fixed_faces": [{ "part_id": "beam_1", "face": "min_x" }],
  "loads": [{ "part_id": "beam_1", "face": "max_x", "force": [0.0, -5000.0, 0.0] }],
  "wait_timeout_ms": 30000
}
```
> If `"status": "running"` is returned after `wait_timeout_ms`, call `{"action": "status", "job_id": "...", "wait_timeout_ms": 30000}` to wait for full completion (or abort with `{"action": "cancel", "job_id": "..."}`).

Query frames with `query_simulation_frame` (use `"include_mesh_fields": false` for compact scalar/energy/fragment summaries):
```json
{ "frame_index": 10, "include_mesh_fields": false }
```

### D. Engineering Recipes (`apply_recipe`)
Atomically creates verified watertight parts and coupled joints with rollback on error:
- `flanged_bushing`: `sleeve_outer_diameter`, `sleeve_length`, `bore_diameter`, `flange_diameter`, `flange_thickness`, `flange_position` (`"bottom"|"top"|"center"`), `pcd_diameter`, `bolt_holes_count`, `bolt_hole_diameter`
- `stepped_shaft`: `steps: [{diameter, length}, ...]`, `keyway_step_index`, `keyway_width`, `keyway_depth`, `keyway_length`
- `gear_transmission`: fixed frame + pinion + driven gear + 2 `revolute` + 1 `gear` joint + optional motor (`module`, `teeth_pinion`, `teeth_gear`, `face_width`, `pressure_angle_deg`, `frame_thickness`, `frame_clearance`, `motor_velocity_rad_s`, `motor_max_torque_nm`)
- `coil_spring`: round-wire helical spring with engineering metrics (`C`, `Kw`, stiffness `k` in N/mm, solid height `Ls`, wire length `Lw`): `helix_radius` / `mean_diameter`, `wire_radius` / `wire_diameter`, `pitch`, `active_coils` / `free_length`, `is_right_hand`

### E. Organic Sculpting (Z-Sculpt & Dyntopo)
Flow: `create_part` → `add_feature_primitive` (`sculpt_clay_sphere` | `sculpt_bust_blank` | `curve_tube` / `hair_strand`) → (optional) `subdivide_mesh` / `remesh_mesh` → `raycast_surface` → `sculpt_stroke` (repeat as needed; use `manage_feature` to delete/suppress an errant stroke) → `validate_mesh` → `capture_viewport` (`layout: "multiview_2x2"`, optional `output_path`) → `export_stl` / `export_3mf` / `export_glb`.
1. **Create clay blank**: `sculpt_clay_sphere` (`radius`, `subdivisions: 1..=6`, default 4), `sculpt_bust_blank` (`scale`, `subdivisions: 1..=6`, `include_shoulders` default `true`, Z-up face `-Y`), or `curve_tube` / `hair_strand` (`points`, `radius`/`radii`, `radius_end`, `profile_flatten`).
2. **Global refinement & Voxel Remesh**: `subdivide_mesh` (1-to-4 edge-midpoint watertight subdivision, `iterations: 1..=3`, `smooth_factor`), `remesh_mesh` (Surface-Nets Voxel Remesher, `voxel_size`, `smooth_iterations`, `reproject_strength` — merges overlapping parts and eliminates slivers).
3. **Surface query & Sculpt strokes (`raycast_surface`, `sculpt_stroke`)**:
   - Query surface coordinates/normals before sculpting with `raycast_surface` (world `origin`/`direction`/`rays`, `closest_points`, or viewport `screen_points`/`pixels` with `camera_preset`/`camera_orbit`), or pass `project_to_surface: true` / `ray_direction: [dx,dy,dz]` directly to `sculpt_stroke`.
   - Brushes: `"standard"`, `"clay_buildup"`, `"inflate"`, `"smooth"`, `"flatten"`, `"crease"`, `"pinch"`, `"move"` (`"grab"`), `"snake_hook"`; `invert: true` carves (`ZSub`); `falloff: "smooth"|"linear"|"sharp"|"plateau"`; `masks: [{type:"sphere"|"box", center|min|max, radius?, feather?, invert?}]`.
   - Symmetry: `symmetry_x`, `symmetry_y`, `symmetry_z`, `radial_count` (`1..=32`).
   - Dyntopo: `dyntopo_enabled: true` (default), `dyntopo_mode: "relative"|"constant"`, `dyntopo_detail_ratio` (default `0.22`) or `dyntopo_constant_detail` (`mm`, default `1.8`), `points: [{position, normal?, delta?}]`.
```json
{
  "part_id": "clay_1",
  "brush": "clay_buildup",
  "radius": 12.0,
  "strength": 0.6,
  "symmetry_x": true,
  "dyntopo_enabled": true,
  "points": [{ "position": [16.0, 0.0, 31.0], "normal": [0.46, 0.0, 0.88], "delta": [1.5, 0.0, 3.0] }]
}
```
> Sculpting / organic mesh parts cannot be exported as analytical B-Rep via `export_step`; use `export_stl`, `export_3mf`, or `export_glb`.

---

## 4. 3D Primitives & Coordinate Bounds (`add_feature_primitive`)

All 17 `primitive_type` options center at `[0, 0, 0]`. Pass `"position": [x, y, z]` (`mm`) and `"rotation_deg": [rx, ry, rz]` (Euler RPY `deg`) inside `params` (or top level).

| `primitive_type` | `Z` Range | `XY` Cross-Section / Form | Required `params` | Optional `params` & Notes |
|---|---|---|---|---|
| `box` | `[-depth/2, +depth/2]` | `X in [-width/2, +width/2]`, `Y in [-height/2, +height/2]` | `width`, `height`, `depth` | **Note**: `depth` is Z, `height` is Y. |
| `cylinder` | `[-height/2, +height/2]` | `x² + y² <= radius²` | `radius`, `height` | `segments` (default 32). `cap_bottom` at `-height/2`, `cap_top` at `+height/2`. |
| `cone` | `[-height/2, +height/2]` | Linear taper `radius_bottom` → `radius_top` | `radius_bottom`, `height` | `radius_top` (`0.0` for sharp tip), `segments`. Base at `-height/2`, top at `+height/2`. |
| `sphere` | `[-radius, +radius]` | `x² + y² + z² <= radius²` | `radius` | `sectors` (default 32), `stacks` (default 16). |
| `polygon_prism` | `[-height/2, +height/2]` | Regular N-gon | `height` + (`radius` \| `outer_radius` \| `width_across_flats`) | `sides` (default 6, DIN 934 hex), `chamfer` / `chamfer_radius` (30° end bevel). |
| `spur_gear` | `[-face_width/2, +face_width/2]` | Involute teeth (DIN 867 / ISO 53) | `module`, `teeth`, `face_width` | `pressure_angle_deg` (20°), `is_internal` (`true` creates internal ring gear), `bore_radius`/`bore_diameter`, `keyway_width`/`keyway_depth` (DIN 6885), `hub_diameter`, `hub_length`. |
| `internal_gear` / `ring_gear` | `[-face_width/2, +face_width/2]` | Internal involute ring gear (ISO 53 / DIN 3960, tooth space 0 on `+X` for zero-phase meshing) | `module`, `teeth`, `face_width` | `outer_diameter`/`outer_radius`/`rim_thickness`, `pressure_angle_deg` (20°), `backlash`/`clearance`, `profile_shift`, `phase_angle_deg`. |
| `spline` | `[-length/2, +length/2]` | External shaft or internal sleeve spline (DIN 5480 involute or DIN 5462 straight) | `teeth`/`splines`, `length`/`face_width` + (`module` or `major_diameter`+`minor_diameter`) | `is_internal` (`false` shaft / `true` sleeve), `profile` (`"involute"` \| `"straight"`), `pressure_angle_deg` (30°), `tooth_width`, `outer_diameter`, `bore_diameter`, `clearance`/`backlash`, `phase_angle_deg`. |
| `revolve` | From `z` in `profile` | 2D contour `[[r, z], ...]` rotated around `Z` (`r >= 0`) | `profile` | `angle_deg` (360°; `< 360°` caps ends), `segments`, `inner_radius` (auto-closes 2-pt outer line into ring). |
| `wheel_rim` | `[-rim_width/2, +rim_width/2]` | Stepped rim, spokes, hub, PCD | `rim_diameter`, `rim_width` | `flange_diameter`, `hub_diameter`, `hub_bore_diameter`, `pcd_diameter`, `bolt_holes_count` (5), `bolt_hole_diameter` (14), `spokes_count` (5), `spoke_width`, `spoke_thickness`, `offset_et` (35). Use full-scale (`rim_diameter >= 150 mm`). |
| `helix` | `[-height/2, +height/2]` | Circular wire (`wire_radius`) swept along `helix_radius` | `helix_radius` + `wire_radius` + any 2 of `pitch`, `height`, `turns` | `starts` (1), `is_right_hand` (`true`). Invariants: `wire_radius < helix_radius`, `pitch / starts > 2 * wire_radius`. Faces: `cap_bottom`, `cap_top`, `side`. |
| `coil_spring` | `[-height/2, +height/2]` | Ergonomic alias for `helix` | Same as `helix` (`mean_diameter`/`wire_diameter`/`active_coils`/`free_length` aliases accepted) | Prefer `coil_spring` / `helix` or `apply_recipe("coil_spring")` instead of `cut_helical_groove`. |
| `sculpt_clay_sphere` | `[-radius, +radius]` | Isotropic icosphere clay blank for sculpting | *(none; defaults `radius: 36 mm`, `subdivisions: 4`)* | `radius` / `diameter`, `subdivisions` (`1..=6`). |
| `sculpt_bust_blank` | Z-up (`+Z` crown, `-Y` face) | Watertight Z-up head/bust clay blank for sculpting | *(none; defaults `scale: 36 mm`, `subdivisions: 4`, `include_shoulders: true`)* | `scale` / `radius`, `subdivisions` (`1..=6`), `include_shoulders` (`true` for neck+shoulders, `false` for head-only). |
| `curve_tube` / `hair_strand` | Along spline `points` | Watertight Catmull-Rom swept tube / ribbon hair strand | `points` (`[[x,y,z], ...]`, `>=2`) | `radius` / `radii`, `radius_end`, `profile_flatten` (`0.15..=2.0`), `segments` (`6..=48`). |

---

## 5. Named Faces & Selectors

`query_part_geometry` returns `faces[]` with `id`, `name`, `aliases`, `role`, `kind` (`plane` \| `cylinder` \| `cone` \| `sphere` \| `torus` \| `helical` \| `other`), `area`, `centroid`, `sample_point`, `normal_or_axis`, `radius`.

- **`box`**: `top` (`+Z`, aliases `cap_top`, `max_z`), `bottom` (`-Z`, `cap_bottom`, `min_z`), `right` (`+X`, `max_x`), `left` (`-X`, `min_x`), `back` (`+Y`, `max_y`), `front` (`-Y`, `min_y`).
- **`cylinder` / `cone` / `polygon_prism` / `helix` / `coil_spring`**: `cap_top` (`+Z`), `cap_bottom` (`-Z`), `side` (or `side_0..side_{n-1}` on prism).
- **`extrude_sketch`**: `cap_top`, `cap_bottom`, `side_*`, `inner_wall_*`.
- **`cut_hole`**: cylindrical wall has role `hole_wall` (`hole_wall:feat_N`, supports `"hole_wall:*"`); blind bottom is `hole_bottom`; keyway walls are `keyway_wall`.
- **`boolean_difference`**: cut surfaces get `cut:` prefix.

**Selector formats** (in `query_part_geometry`, `run_fea_analysis`, `transform_part`, `mate_parts`, `measure_distance`):
- Name/alias/wildcard: `{"face": "cap_bottom"}` or `{"face": "hole_wall:*"}`
- Numeric ID: `{"face_id": 3}`
- Multiple names: `{"faces": ["left", "bottom"]}`
- Filter `where`: `{"where": {"kind": "cylinder", "radius": 5.0, "tolerance": 0.2}}` — supported keys: `kind`, `role`, `origin_feature`, `normal`, `axis`, `radius`, `tolerance`, `near`, `closest`, `min_area`, `max_area`.
- On `AMBIGUOUS_FACE_SELECTOR`, qualify with `feat_N:<role>` or `face_id` from `error.details.available_faces`.

---

## 6. Materials & Part Colors (`create_part`, `update_part`, `clone_part`, `define_material`)

Built-in presets (10):

| Canonical ID | Aliases | E (GPa) | Yield `σ_y` (MPa) | Density `ρ` (kg/m³) |
|---|---|---:|---:|---:|
| `aluminum_6061_t6` | `alu_6061`, `Al6061-T6`, `aluminum_6061` | 68.9 | 276 | 2700 |
| `steel_structural_aisi1020` | `steel_1020`, `steel`, `structural_steel` | 205.0 | 250 | 7850 |
| `steel_carbon_aisi1045` | `steel_1045`, `1045`, `carbon_steel_1045` | 205.0 | 350 | 7850 |
| `steel_high_strength_4140` | `steel_4140`, `AISI 4140`, `4140` | 210.0 | 655 | 7850 |
| `titanium_grade5_ti6al4v` | `ti_6al_4v`, `Ti-6Al-4V`, `titanium_ti6al4v` | 114.0 | 880 | 4430 |
| `brass_c360` | `brass_c36000`, `brass` | 100.0 | 310 | 8500 |
| `pla_filament_3dprint` | `pla_3d`, `pla_plastic`, `pla` | 3.5 | 60 | 1240 |
| `petg_filament_3dprint` | `petg_3d`, `petg_plastic`, `petg` | 2.1 | 50 | 1270 |
| `nylon_pa12` | `nylon_pa6`, `nylon` | 1.8 | 45 | 1010 |
| `borosilicate_glass` | `pyrex`, `glass`, `borosilicate` | 64.0 | 120 (brittle) | 2500 |

Custom materials via `define_material`: required `id`, `young_modulus_gpa`, `poisson_ratio` in `(0, 0.5)`, `yield_strength_mpa`, `density_kg_m3`; optional nonlinear `ultimate_strength_mpa`, `hardening_modulus_gpa`, `fracture_strain`, `fracture_energy_j_m2`, `friction_coeff`, `failure_mode` (`"ductile"|"brittle"`).

**Per-part colors (`color` parameter in `create_part`, `update_part`, `clone_part`)**:
- Each part can be painted independently without changing its physical material or invalidating FEA (`revision` stays unchanged):
  - **Hex**: `"#FF5733"`, `"#F00"`, `"#11223380"` (`#RRGGBBAA` with alpha).
  - **Named colors**: `"red"`, `"crimson"`, `"coral"`, `"orange"`, `"amber"`, `"yellow"`, `"gold"`, `"lime"`, `"green"`, `"emerald"`, `"teal"`, `"cyan"`, `"sky"`, `"blue"`, `"navy"`, `"indigo"`, `"purple"`, `"magenta"`, `"pink"`, `"brown"`, `"bronze"`, `"copper"`, `"white"`, `"silver"`, `"gray"`, `"charcoal"`, `"black"`.
  - **Normalized array**: `[r, g, b]` or `[r, g, b, a]` in `[0.0, 1.0]`.
  - **Reset to material color**: pass `"color": null`, `""`, `"default"`, `"none"`, or `"reset"` in `update_part` / `clone_part`.
- Rendered in `capture_viewport`, `open_preview_window`, Web Studio Live Sync, and exported in `export_3mf` / `export_glb` (plus persisted in `save_project` / `load_project`).

---

## 7. Complete 69-Tool Index (Full Schemas in `tools/list`; filter via `--tool-profile`)

- **Scene, Units & Projects (6)**: `get_scene_summary` (compact state/FEA/joints/requirements overview), `set_units` (`"mm"|"m"`), `clear_scene` (`clear_custom_materials`, `reset_units`), `save_project` (`schema_version: "1.0.0"`), `load_project` (transactional), `get_simulation_metrics_json` (full telemetry).
- **Parts & Materials (6)**: `create_part` (`"ground"`/`"world"` forbidden; optional `color`, `collider_type`: `"auto"|"trimesh"|"convex_hull"|...`), `list_parts`, `update_part` (swap `name`, `material`, `is_fixed`, `color`, `collider_type` in 1 call), `clone_part` (deep copy + optional `translation`/`rotation_deg`/`color`/`copy_requirements`), `delete_part`, `define_material`.
- **Parametric Modeling, Sketching, Patterns & Finishing (23)**: `add_feature_primitive` (1st=base, next=auto `csg_union`; 17 primitive types including `internal_gear`/`ring_gear` and `spline`; all primitives support `operation: "add"|"cut"|"intersect"`; `curve_tube` supports `cap_style: "hemisphere"|"flat"`), `extrude_sketch` (2D `profile` or `segments` `line|arc|cubic_bezier|spline|circle|slot|naca_airfoil`, `holes`/`hole_segments`, `vertex_fillets`, `draft_angle_deg`, `twist_deg`, `through_all`, `operation: "add"|"cut"|"intersect"`, on principal/`datum_ref`/`face_ref` plane), `define_datum` (named datum plane/axis), `loft_profiles` (multi-section 3D loft with spline interpolation, guide curves, seam alignment, `wall_thickness`; `sections[]` accepts `plane` (`xy|xz|yz` or `{base, offset}`/`{origin, normal}`/`{datum}`/`{face}`) or shorthands (`origin`+`normal`, `center`+`normal`, `z_offset`/`offset`, `position`)), `sweep_profile` (arbitrary 2D profile along `path: {kind: "polyline"|"spline"|"helix", ...}` with RMF/Frenet/`fixed_up`, twist, taper & variable `scale_points: [[s, scale], ...]`), `modify_body_shape` (`draft`, `rib`, `thicken`, `split_body`), `cut_hole` (`through: true` or `depth`; optional DIN 6885 `keyway_width`/`keyway_depth`), `cut_helical_groove` (custom flutes via `profile_type: "circular"|"metric_60"` OR native ISO 68-1 metric threads via `thread_spec` e.g. `"M16x2.0"` / `nominal_diameter`, `is_internal`, `clearance`, `lead_in_chamfer`, `lead_out_chamfer` with coplanar-safe radial runout), `modify_feature` (bumps `revision`), `manage_feature` (`delete|suppress|unsuppress`), `get_feature_tree`, `linear_pattern` (1D/2D feature or part array), `circular_pattern` (polar feature or part array), `mirror_part` (`xy|xz|yz` or `{origin, normal}`), `fillet_edges` (constant or variable radius `radius_start`/`radius_end`/`radius_points`, curvilinear `face_a`/`face_b` chains), `chamfer_edges` (edge bevels with optional `face_a`/`face_b`), `shell_part` (hollow solid with `wall_thickness` and `open_faces`), `transform_part` (`translation`, `rotation_deg`, `scale`, `pivot_face`, `align_face`), `boolean_difference`, `boolean_union`, `boolean_intersection` (`keep_tool`, optional `new_part_id`), `batch_cad_operations` (atomic), `apply_recipe` (`flanged_bushing` | `stepped_shaft` | `gear_transmission` | `coil_spring`).
- **Assembly, Topology, Tessellation & Optimization (6)**: `mate_parts` (`coincident|concentric`, `flush`, `offset`, `axial_offset`), `measure_distance` (exact surface/centroid distance, normal angle, coaxiality), `validate_mesh` (`strict_slivers: false` default reports flute/thread micro-slivers as warnings with `PASS`; reports `components` (`triangles_count`, `signed_volume`, `min`/`max`) when `connected_components > 1` and `self_intersection_details` (`overall_min`/`overall_max`, sample pairs) when self-intersections are detected), `query_part_geometry` (AABB, volume, CoM, `faces`), `tessellate_part` (`coarse|medium|fine` or tolerances; keeps `revision`), `optimize_feature_tree` (CBO rules R1–R5, dead-op culling, coaxial revolve merge, `<= 1%` volume guard).
- **Requirements Layer (2)**: `set_requirements` (`bbox_max`, `bbox_min`, `mass_max`, `mesh_valid`, `min_safety_factor`, `no_interference`, `mechanism_dof`; `auto_check: true`), `check_requirements` (`PASS|FAIL|STALE|NOT_AVAILABLE`).
- **Kinematics & Dynamics (10)**: `create_joint` (`revolute|prismatic|spherical|fixed|gear`, `contacts_enabled`, `contact_exclusion_radius`), `manage_joint` (`delete|modify|enable|disable`), `set_joint_motor` (`revolute`: `rad/s`, `N·m`; `prismatic`: `m/s`, `N`), `run_physics_simulation` (`duration_seconds`, `step_size_ms`, `gravity` Z-up default `[0,0,-9.81]`, `contacts_enabled`, `contact_ignore_pairs`, `joint_contacts_mode`, `joint_contact_exclusion_radius`, `adjacent_penetration_tolerance`, `collider_mode`; reports `collisions`, `adjacent_penetrations`, `warnings`), `reset_physics_state` (resets poses/velocities/clock to $t=0$), `analyze_mechanism` (Grübler + Jacobian SVD `dof_numeric`), `check_interference` (parallel BVH-accelerated; `ignore_joint_types`, `ignore_pairs`, `penetration_tolerance`, `skipped_adjacent_interferences`), `sweep_joint` (non-mutating loop solver; `ignore_joint_types`, `ignore_pairs`, `penetration_tolerance`), `check_gear_strength` (Lewis + Barth `Kv`, Hertz/AGMA/ISO 6336), `get_part_load_cases`.
- **FEA & Coupled Dynamics (4)**: `run_fea_analysis` (`accuracy_mode: "standard"` + `element_order: 2` TET10 default; `1`/TET4 warns `TET4_SHEAR_LOCKING_RISK`; supports `part_ids` + `tied_contacts`, `convergence_study`), `run_fea_from_simulation` (3-2-1 inertial relief, default `element_order: 2`), `bake_coupled_simulation` (`action: "bake"|"status"|"cancel"`, `accuracy_level: "standard"|"high"|"ultra"`), `query_simulation_frame` (`include_mesh_fields`, `include_fragment_meshes`).
- **Organic Sculpting (4)**: `sculpt_stroke` (`standard|clay_buildup|inflate|smooth|flatten|crease|pinch|move|grab|snake_hook`, symmetry XYZ/radial, `dyntopo_enabled`, `project_to_surface`, `ray_direction`, `masks`), `subdivide_mesh` (1-to-4 watertight subdivision + Taubin smoothing), `remesh_mesh` (Surface-Nets Voxel Remesher), `raycast_surface` (world rays, closest points, viewport screen UV/pixel hits).
- **Visualization & CAD/Mesh I/O (8)**: `capture_viewport` (`camera_preset` 6 views + `isometric`, `camera_orbit`, `camera_eye`/`camera_target`, `layout: "single"|"multiview_2x2"`, `clip_plane`, `show_annotations`, `debug_mode`; `output_path` is restricted to the workspace root or `MCP_CAD_ALLOWED_OUTPUT_DIRS`, omit `output_path` for inline Base64 PNG), `get_fea_heatmap_image` (same camera/layout/clip options + von Mises stress scale), `open_preview_window`, `export_stl` (single `part_id`+`filepath` OR parallel batch `output_dir`+optional `part_ids`; `quality: "current"|"coarse"|"medium"|"fine"`, `stl_unit: "mm"|"m"`, default `"mm"`, blocked if invalid mesh), `import_stl` (`stl_unit: "mm"|"m"|"auto"`, default `"mm"`), `export_step` (ISO 10303-21 AP214 B-Rep in `mm`; exact analytical B-Rep for primitives, `extrude_sketch`, `cut_hole`, `linear_pattern`/`circular_pattern`, `transform_part`; pass `allow_faceted_fallback: true` for twisted/lofted/swept/mesh parts when exact analytical B-Rep is unavailable), `export_3mf` (3MF container in `mm` with part names & material colors), `export_glb` (binary glTF 2.0 with PBR materials, `glb_unit: "m"|"mm"`).

---

## 8. Common Pitfalls & Error Recovery

### Pitfalls
- **Repeated `add_feature_primitive`**: Does not replace dimensions; call `get_feature_tree` + `modify_feature` (or `manage_feature` with `"delete"`/`"suppress"`).
- **Legacy meter-scale STL imports**: `import_stl` and `export_stl` now default to `"stl_unit": "mm"`. If importing an external STL saved in meters (e.g., `0.016 m`), pass `"stl_unit": "m"` (or `"auto"`); if a meter-encoded file is imported with `"mm"`, it will be `1000×` too small.
- **Gravity axis**: `PhysicsWorld` is **Z-up** (`[0.0, 0.0, -9.81] m/s²`), matching CAD coordinates. Pass `gravity` to `run_physics_simulation` only when intentionally overriding it.
- **TET4 shear locking**: Leave `element_order` at its default (`2` / TET10) and `accuracy_mode: "standard"` for bending/thin parts; setting `element_order: 1` triggers `TET4_SHEAR_LOCKING_RISK`.
- **FEA visualization**: `capture_viewport` has no stress mode; always use `get_fea_heatmap_image`.
- **Workspace output paths (`output_path`, `filepath`)**: File outputs are confined to the workspace root (`MCP_CAD_WORKSPACE_ROOT` / project root) unless extra directories are explicitly opted in via `MCP_CAD_ALLOWED_OUTPUT_DIRS`. For `capture_viewport`, omit `output_path` to receive inline Base64 PNG instead of writing to disk.
- **`export_step` analytical B-Rep scope & faceted fallback**: `export_step` evaluates exact analytical B-Rep for primitives, `extrude_sketch`, `cut_hole`, patterns, and transforms. Prefer unified `extrude_sketch` profiles for complex 2D contours with tangent arcs; for non-analytical parts (twisted, lofted, swept, `curve_tube`, filleted, or boolean-mesh ops), pass `"allow_faceted_fallback": true` to fall back to faceted planar B-Rep STEP (or use `export_3mf` / `export_stl`).
- **Primitive boolean ops, `loft_profiles` planes & `sweep_profile` paths**: `add_feature_primitive` supports `operation: "add"|"cut"|"intersect"` across all primitives (and `cap_style: "hemisphere"|"flat"` on `curve_tube`). `loft_profiles` `sections[]` accepts `plane` (`xy|xz|yz` or `{base, offset}` / `{origin, normal}` / `{datum}` / `{face}`) or shorthands (`origin`+`normal`, `center`+`normal`, `z_offset`/`offset`, `position`). `sweep_profile` takes `path` (`{kind: "polyline"|"spline"|"helix", ...}`) and optional variable `scale_points: [[s, scale], ...]`.
- **Diagnosing mesh failures (`validate_mesh`)**: When `connected_components > 1`, inspect `components` (`triangles_count`, `signed_volume`, `min`/`max`) to locate detached bodies; when self-intersections occur, inspect `self_intersection_details` (`overall_min`/`overall_max`, sample pairs) to pinpoint overlapping sweeps, lofts, or booleans.
- **1-frame simulations or premature cancellation in `bake_coupled_simulation`**: Never run simulations 1 frame at a time in a loop; always set the full multi-frame `duration_s` / `duration_seconds` in one call. For `bake_coupled_simulation`, start with `"accuracy_level": "standard"` and `"wait_timeout_ms": 30000` (do not cancel when `frames_cached: 1, step_count: 0` — Frame 0 is the initial $t=0$ state while step 1 solves).

### Error Codes (`result.isError: true`)
| `error.code` | Cause | Action |
|---|---|---|
| `PART_NOT_FOUND` | Unknown `part_id` | Read `error.details.available_parts` or call `list_parts`. |
| `UNKNOWN_MATERIAL` | Unregistered material | Pick from §6 (`error.details.builtin_materials`) or call `define_material`. |
| `FACE_NOT_FOUND` / `AMBIGUOUS_FACE_SELECTOR` | Bad or non-unique face selector | Call `query_part_geometry` or use `name`/`face_id` from `error.details.available_faces`. |
| `MESH_INVALID` | Topology/manifold failure | Call `validate_mesh` (check `components` / `self_intersection_details`), fix overlaps/thin walls, or simplify via `revolve` / `optimize_feature_tree`. |
| `BREP_BOOLEAN_ERROR` | B-Rep boolean failed during `export_step` | Inspect `error.details.feature_id`/`feature_type`; rebuild contour with `extrude_sketch`, ensure overlap, pass `allow_faceted_fallback: true` if non-analytical, or use `export_3mf`/`export_stl`. |
| `FEA_UNCONSTRAINED` / `FEA_NO_LOADS` / `FEA_NO_BOUNDARY_NODES` | Missing BCs/loads or empty node match | Bind `fixed`/`loads` to faces from `query_part_geometry`; raise `mesh_density` to `"medium"`/`"fine"` on thin parts. |
| `CSG_BOOLEAN_ERROR` | Degenerate coplanar boolean contact | Offset tool `0.5–1 mm` past surface (use `cut_hole` with `"through": true` for bores). |
| `INVALID_JOINT_CONFIGURATION` | Zero axis, `min > max`, or motor on non-1-DOF joint | Supply non-zero `axis`; attach `set_joint_motor` only to `revolute` or `prismatic`. |
| `SIMULATION_NOT_FOUND` | Frame queried before bake | Run `bake_coupled_simulation` first. |
