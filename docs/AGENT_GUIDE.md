# Руководство для ИИ-агента по работе с MCP-CAD (`AGENT_GUIDE`)

Руководство определяет правила параметрического 3D-моделирования, скульптинга, топологической верификации, сборки и расчётов (МКЭ и динамики) для **69 инструментов** MCP-CAD Engine. Схемы: [`docs/MCP_API_REFERENCE.md`](MCP_API_REFERENCE.md) (`--dump-api-docs`), единицы: [`docs/UNITS.md`](UNITS.md).

> **ДИРЕКТИВА АГЕНТУ**: **НЕ ЧИТАЙТЕ `crates/**/*.rs`!** Все системы координат, привязки примитивов, семантика DAG и контракты инструментов зафиксированы здесь и в [`SKILL.md`](../SKILL.md).

## 1. Координаты, примитивы, эскизы, DAG и вьюпорт

### 1.1. Все 17 примитивов (`add_feature_primitive`, Z-up, центр `[0,0,0]`)
При `"position": [x,y,z]` (`mm`) и `"rotation_deg": [rx,ry,rz]` (`deg`) деталь сначала поворачивается, затем переносится:
- `box`: `width` по **X** (`[-w/2,+w/2]`), `height` по **Y** (`[-h/2,+h/2]`), `depth` по **Z** (`[-d/2,+d/2]`).
- `cylinder`: $Z \in [-h/2, +h/2]$, `cap_bottom` ($-h/2$), `cap_top` ($+h/2$); `cone`: `radius_bottom` ($-h/2$) .. `radius_top` ($+h/2$; `0.0` для острого).
- `sphere`: центр `[0,0,0]`, `radius`; `polygon_prism`: $N$-гранная колонка/гайка (`radius`/`outer_radius`/`width_across_flats`, `chamfer_radius`), $Z \in [-h/2, +h/2]$.
- `spur_gear`: DIN 867 / ISO 53 (`module`, `teeth`, `face_width` по $Z \in [-b/2,+b/2]$, `pressure_angle_deg`, `is_internal`, `bore_radius`, `hub_diameter`/`hub_length`, `keyway_width`/`keyway_depth`).
- `internal_gear` / `ring_gear`: внутренний эвольвентный венец ISO 53 / DIN 3960 (`module`, `teeth`, `face_width`, `outer_diameter`/`rim_thickness`, `backlash`/`clearance`, `profile_shift`, `phase_angle_deg`; впадина 0 на `+X` для авто-фазирования с `spur_gear`).
- `spline`: шлицевой вал или внутренняя муфта (`teeth`/`splines`, `length`/`face_width`, `is_internal`, `profile: "involute"|"straight"`, `module` или `major_diameter`+`minor_diameter`, `pressure_angle_deg`, `tooth_width`, `outer_diameter`, `bore_diameter`, `clearance`).
- `revolve`: профиль `[[r,z], ...]` вокруг $Z$ (`r >= 0`, `angle_deg`, `segments`, `inner_radius`); `wheel_rim`: диск (`rim_diameter >= 150 mm`, `rim_width`, PCD, ET).
- `helix` / `coil_spring`: витая круглая пружина (`helix_radius`/`mean_diameter`, `wire_radius`/`wire_diameter`, 2 из `pitch`/`height`/`turns`, `starts`).
- `sculpt_clay_sphere` (`radius: 36 mm`, `subdivisions: 1..=6`), `sculpt_bust_blank` (`scale: 36 mm`, `subdivisions: 1..=6`, `include_shoulders: true`), `curve_tube` / `hair_strand` (`points`, `radius`/`radii`, `radius_end`, `profile_flatten`).

### 1.2. Эскизы, массивы, чистовые операции, сборка и CRUD
- `extrude_sketch`: замкнутый 2D `profile`, `holes`, 2D-скругление `corner_fillet_radius`, `plane: "xy"|"xz"|"yz"`, `centered`; грани `cap_top`, `cap_bottom`, `side_*`, `inner_wall_*`.
- `linear_pattern` (`direction`, `count`, `spacing` + `*_2`), `circular_pattern` (`axis_origin`, `axis_direction`, `count`, `total_angle_deg`), `mirror_part` (`plane`: `"xy"|"xz"|"yz"` или `{origin,normal}`).
- `fillet_edges`, `chamfer_edges` (опц. `face_a`/`face_b`), `shell_part` (`wall_thickness`, `open_faces`) → проверяйте сетку `validate_mesh`.
- `mate_parts` (`coincident`: `flush`/`offset`; `concentric`: `axial_offset`) и `measure_distance` (мин. зазор, центроиды, угол нормалей).
- DAG: 1-й `add_feature_primitive`/`extrude_sketch` — база, следующие — авто-`csg_union`; `cut_hole`/`cut_helical_groove` (в т.ч. нативная ISO 68-1 метрическая резьба через `thread_spec: "M16x2.0"`, `is_internal`, `lead_in_chamfer`, `lead_out_chamfer`) — авто-`csg_difference`. Для отдельных деталей — `boolean_union`/`boolean_difference`/`boolean_intersection` (`keep_tool`).
- CRUD: `manage_feature` (`delete|suppress|unsuppress`), `modify_feature`, `update_part` (`name`, `material`, `is_fixed`, `color`, `collider_type`), `clone_part`, `manage_joint` (`delete|modify`), `reset_physics_state` ($t=0$), `clear_scene`.
- Пакетный экспорт STL: `export_stl` поддерживает `output_dir` (+ опц. `part_ids`) для параллельного экспорта и `quality: "current"` без повторной тесселяции.
- Физические коллайдеры: `collider_type: "auto"` автоматически выбирает точный dual-BVH `trimesh` для вогнутых/полых подвижных деталей (венцы, ступенчатые водила) и `convex_hull` для выпуклых; в `run_physics_simulation` доступны `contacts_enabled`, `contact_ignore_pairs`, `collider_mode`.

### 1.3. Вьюпорт и GUI (`capture_viewport`, `get_fea_heatmap_image`, `open_preview_window`)
- Виды: `camera_preset` (`isometric|front|back|left|right|top|bottom`), `camera_orbit` (`azimuth_deg`, `elevation_deg`, `zoom`), `camera_eye`/`camera_target`.
- Режимы: `layout: "single" | "multiview_2x2"`, `clip_plane` (`"mid_x"|"mid_y"|"mid_z"|{origin,normal}`), `show_annotations: true`. Авто-фолбэк на CPU без GPU. `open_preview_window` запускает `--stl` в фоне из `stdio`.

## 2. Инженерные принципы

1. **Единицы (`[DECISION-UNITS-1]`)**: вход/выход MCP по умолчанию в **`mm`** (`length_unit = "mm"`, `set_units`). `export_stl` и `import_stl` по умолчанию используют **`stl_unit: "mm"`** (`import_stl` поддерживает `"mm"|"m"|"auto"`). `export_step` (ISO 10303-21 AP214) и `export_3mf` всегда в **`mm`**; `export_glb` поддерживает `glb_unit: "m"|"mm"`. Физика: `N`, `N·m`, `MPa`, `GPa`, `kg`, `kg/m³`, `deg` (шарниры `limits_unit: "deg"|"rad"`), `rad/s`, `m/s`, `s`/`ms`.
2. **Гравитация Z-up**: `PhysicsWorld` и `run_physics_simulation` по умолчанию используют **`[0.0, 0.0, -9.81] m/s²`** (`-Z`); переопределяется параметром `gravity`. Между прогонами вызывайте `reset_physics_state`.
3. **Контекст и ТЗ**: начинайте с `get_scene_summary`; задавайте ограничения (`set_requirements` с `auto_check: true`), используйте `batch_cad_operations` (поддерживает `as`, `$alias.field`/`$prev`/`$g.faces[role=top].name`, `vars`, `response_mode: "summary"|"last_only"`, `post_check`) и `apply_recipe` (`flanged_bushing|stepped_shaft|gear_transmission|coil_spring`).
4. **МКЭ (`run_fea_analysis`) и `STALE`**: после `boolean_*`/`cut_*`/`fillet_edges`/`sculpt_stroke` вызывайте `validate_mesh` (`status == "PASS"`). По умолчанию `run_fea_analysis` использует **`accuracy_mode: "standard"`** и **`element_order: 2` (`TET10`)** (`order=1` даёт предупреждение `TET4_SHEAR_LOCKING_RISK`). Поддерживаются сборки `part_ids` + `tied_contacts` и грани из `query_part_geometry`. Изменение модели/материала ставит `STALE`; `tessellate_part` сохраняет актуальность МКЭ.
5. **Симуляции**: никогда не шагайте в цикле по 1 шагу — задавайте полную длительность (`duration_seconds` / `duration_s`). В `bake_coupled_simulation` используйте `"accuracy_level": "standard"`, `"wait_timeout_ms": 30000` (не отменяйте при `frames_cached: 1, step_count: 0`).
6. **Профили и ошибки**: `--tool-profile <full|engineering|cad_basic>` (`69` / `66` / `40` инструментов). Ошибка (`isError: true`) возвращает JSON `{code, param, hint, retryable, details}`.

## 3. Типовой цикл: «Построить → Проверить → Посчитать → Итерация»
1. `get_scene_summary` → `create_part` → `set_requirements(auto_check:true)`.
2. `add_feature_primitive` / `extrude_sketch` / `cut_hole` / `*pattern` / `fillet_edges` (или `batch_cad_operations`).
3. `validate_mesh` (`PASS`) → `query_part_geometry` (именованные грани).
4. `run_fea_analysis` (`TET10`, деталь или `part_ids`) и/или `mate_parts` → `create_joint` → `analyze_mechanism` → `check_interference` → `run_physics_simulation` / `bake_coupled_simulation`.
5. `capture_viewport` / `get_fea_heatmap_image` (`multiview_2x2`, `clip_plane`) → `check_requirements` → `export_step` / `export_3mf` / `export_stl` / `save_project`.

## 4. Органический скульптинг (`Z-Sculpt & Dyntopo`)
`create_part` → `add_feature_primitive` (`sculpt_clay_sphere` | `sculpt_bust_blank` | `curve_tube` / `hair_strand`) → `subdivide_mesh` / `remesh_mesh` → `raycast_surface` → `sculpt_stroke` (`brush`: `standard|clay_buildup|inflate|smooth|flatten|crease|pinch|move|grab|snake_hook`, `project_to_surface`, `ray_direction`, `masks`, `invert`, `falloff`: `smooth|linear|sharp|plateau`, `symmetry_x|y|z`, `radial_count: 1..=32`, `dyntopo_enabled`, `dyntopo_mode`: `relative|constant`) → `validate_mesh` → `export_stl` / `export_3mf` / `export_glb` (не `export_step`).

```json
{ "name": "sculpt_stroke", "arguments": { "part_id": "clay_1", "brush": "clay_buildup", "radius": 12.0, "strength": 0.6, "symmetry_x": true, "dyntopo_enabled": true, "points": [{ "position": [16.0, 0.0, 31.0], "normal": [0.46, 0.0, 0.88], "delta": [1.5, 0.0, 3.0] }] } }
```

## 5. Примеры вызовов (`tools/call`)
```json
{ "name": "batch_cad_operations", "arguments": { "operations": [
  { "tool": "create_part", "params": { "part_id": "bracket", "name": "Support Bracket", "material": "aluminum_6061_t6" } },
  { "tool": "set_requirements", "params": { "part_id": "bracket", "auto_check": true, "requirements": [{ "id": "req_fos", "type": "min_safety_factor", "value": 2.0, "fea_case": "tip_load" }] } },
  { "tool": "extrude_sketch", "params": { "part_id": "bracket", "profile": [[0,0],[80,0],[80,12],[12,12],[12,60],[0,60]], "holes": [[[25,4],[45,4],[45,8],[25,8]]], "depth": 30.0, "corner_fillet_radius": 3.0 } },
  { "tool": "cut_hole", "params": { "part_id": "bracket", "position": [60.0, 6.0, 0.0], "normal": [0.0, 0.0, 1.0], "radius": 3.5, "through": true } }
] } }
```
```json
{ "name": "run_fea_analysis", "arguments": { "part_id": "bracket", "fea_case": "tip_load", "accuracy_mode": "standard", "element_order": 2, "fixed": [{ "face": "cap_bottom" }], "loads": [{ "face": "side_1", "force": [0.0, 0.0, -500.0] }] } }
```
```json
{ "name": "check_gear_strength", "arguments": { "module": 3.0, "teeth": 20, "face_width": 30.0, "torque": 100.0, "material": "steel_structural_aisi1020", "speed_rpm": 1500.0, "mating_teeth": 40 } }
```
```json
{ "name": "mate_parts", "arguments": { "moving_part_id": "shaft_1", "target_part_id": "bushing_1", "moving_face": "side", "target_face": "hole_wall:feat_2", "mate_type": "concentric", "axial_offset": 0.0 } }
```
