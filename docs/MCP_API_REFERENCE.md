# MCP-CAD Server: Справочник инструментов API

> Автогенерировано из `mcp-cad-server --dump-api-docs`. Всего инструментов: **69**.

### 1. `create_part`

Creates empty part. Materials: aluminum_6061_t6 (alu_6061, Al6061-T6), steel_structural_aisi1020 (steel_1020), steel_carbon_aisi1045 (steel_1045), steel_high_strength_4140 (steel_4140), stainless_steel_304, titanium_ti6al4v (titanium_grade5_ti6al4v, ti_6al_4v), copper_c11000, brass_c36000 (brass_c360), abs_plastic (pla_filament_3dprint, petg_filament_3dprint), nylon_pa6 (nylon_pa12), borosilicate_glass (pyrex, glass). Units: kg/m3, GPa, MPa. Common errors: UNKNOWN_MATERIAL. Next step: add_feature_primitive. Example: {}.

#### Входные параметры

| Параметр | Тип | Обязателен | Описание |
|---|---|---|---|
| `collider_type` | `any` | Нет | (enum: auto, convex_hull, trimesh, compound, cube, sphere, cylinder) |
| `color` | `any` | Нет |  |
| `is_fixed` | `boolean` | Нет |  |
| `material` | `string` | Да | Identifier of material from registry or common alias (e.g. aluminum_6061_t6, alu_6061, Al6061-T6, steel_structural_aisi1020, steel_1020, steel_carbon_aisi1045, steel_1045, steel_high_strength_4140, steel_4140, titanium_grade5_ti6al4v, ti_6al_4v, brass_c360, pla_filament_3dprint, petg_filament_3dprint, nylon_pa12, borosilicate_glass, pyrex, glass) |
| `name` | `string` | Да |  |
| `part_id` | `string` | Нет |  |

#### Пример запроса

```json
{"name": "create_part", "arguments": {}}
```

---

### 2. `list_parts`

Lists all exi.... Units:mm.Common errors:-.Next step:-.Example:{}.

#### Входные параметры

| Параметр | Тип | Обязателен | Описание |
|---|---|---|---|
| `length_unit` | `string` | Нет | (enum: mm, m) |

#### Пример запроса

```json
{"name": "list_parts", "arguments": {}}
```

---

### 3. `delete_part`

Deletes a par.... Units:mm.Common errors:-.Next step:-.Example:{}.

#### Входные параметры

| Параметр | Тип | Обязателен | Описание |
|---|---|---|---|
| `part_id` | `string` | Да |  |

#### Пример запроса

```json
{"name": "delete_part", "arguments": {}}
```

---

### 4. `add_feature_primitive`

Adds centered [-height/2, +height/2] primitive (auto csg_union; cone supports radius_bottom). Units: mm|m, deg. Common errors: PART_NOT_FOUND. Next step: validate_mesh. Example: {}.

#### Входные параметры

| Параметр | Тип | Обязателен | Описание |
|---|---|---|---|
| `length_unit` | `string` | Нет | (enum: mm, m) |
| `params` | `object` | Да |  |
| `params.angle_deg` | `number` | Нет | deg |
| `params.bolt_hole_diameter` | `number` | Нет | mm |
| `params.bolt_holes_count` | `integer` | Нет | dimensionless |
| `params.bore_diameter` | `number` | Нет | mm |
| `params.bore_radius` | `number` | Нет | mm |
| `params.cap_style` | `string` | Нет | (enum: hemisphere, flat) |
| `params.chamfer` | `number` | Нет | deg |
| `params.depth` | `number` | Нет | mm |
| `params.face_width` | `number` | Нет | mm |
| `params.flange_diameter` | `number` | Нет | mm |
| `params.height` | `number` | Нет | mm |
| `params.helix_radius` | `number` | Нет | mm |
| `params.hub_bore_diameter` | `number` | Нет | mm |
| `params.hub_diameter` | `number` | Нет | mm |
| `params.hub_length` | `number` | Нет | mm |
| `params.include_shoulders` | `boolean` | Нет |  |
| `params.inner_radius` | `number` | Нет | mm |
| `params.is_right_hand` | `boolean` | Нет |  |
| `params.keyway_depth` | `number` | Нет | mm |
| `params.keyway_width` | `number` | Нет | mm |
| `params.module` | `number` | Нет | length_unit |
| `params.offset_et` | `number` | Нет | mm |
| `params.operation` | `string` | Нет | (enum: add, cut, intersect) |
| `params.pcd_diameter` | `number` | Нет | mm |
| `params.pitch` | `number` | Нет | mm |
| `params.points` | `array` | Нет | mm |
| `params.position` | `array` | Нет | mm |
| `params.pressure_angle_deg` | `number` | Нет | deg |
| `params.profile` | `array` | Нет | mm |
| `params.profile_flatten` | `number` | Нет | mm |
| `params.radii` | `array` | Нет | mm |
| `params.radius` | `number` | Нет | mm |
| `params.radius_bottom` | `number` | Нет | mm |
| `params.radius_end` | `number` | Нет | mm |
| `params.radius_top` | `number` | Нет | mm |
| `params.rim_diameter` | `number` | Нет | mm |
| `params.rim_width` | `number` | Нет | mm |
| `params.rotation_deg` | `array` | Нет | deg |
| `params.scale` | `number` | Нет | mm |
| `params.sectors` | `integer` | Нет | dimensionless |
| `params.segments` | `integer` | Нет | dimensionless |
| `params.sides` | `integer` | Нет | mm |
| `params.spoke_thickness` | `number` | Нет | mm |
| `params.spoke_width` | `number` | Нет | mm |
| `params.spokes_count` | `integer` | Нет | dimensionless |
| `params.stacks` | `integer` | Нет | dimensionless |
| `params.starts` | `integer` | Нет | mm |
| `params.subdivisions` | `integer` | Нет | mm |
| `params.teeth` | `integer` | Нет | dimensionless |
| `params.turns` | `number` | Нет | dimensionless |
| `params.width` | `number` | Нет | mm |
| `params.width_across_flats` | `number` | Нет | mm |
| `params.wire_diameter` | `number` | Нет | mm |
| `params.wire_radius` | `number` | Нет | mm |
| `part_id` | `string` | Да |  |
| `primitive_type` | `string` | Да | (enum: box, cylinder, sphere, cone, polygon_prism, spur_gear, internal_gear, ring_gear, spline, revolve, wheel_rim, helix, coil_spring, sculpt_clay_sphere, sculpt_bust_blank, curve_tube, hair_strand) |

#### Пример запроса

```json
{"name": "add_feature_primitive", "arguments": {}}
```

---

### 5. `cut_hole`

Cuts a cylind.... Units:mm.Common errors:-.Next step:-.Example:{}.

#### Входные параметры

| Параметр | Тип | Обязателен | Описание |
|---|---|---|---|
| `depth` | `number` | Нет | mm |
| `diameter` | `number` | Нет | mm |
| `keyway_depth` | `number` | Нет | mm |
| `keyway_width` | `number` | Нет | mm |
| `length_unit` | `string` | Нет | (enum: mm, m) |
| `normal` | `array` | Нет | dimensionless |
| `part_id` | `string` | Да |  |
| `position` | `array` | Да | mm |
| `radius` | `number` | Нет | mm |
| `through` | `boolean` | Нет |  |

#### Пример запроса

```json
{"name": "cut_hole", "arguments": {}}
```

---

### 6. `modify_feature`

Edits paramet.... Units:mm.Common errors:-.Next step:-.Example:{}.

#### Входные параметры

| Параметр | Тип | Обязателен | Описание |
|---|---|---|---|
| `feature_id` | `string` | Да |  |
| `length_unit` | `string` | Нет | (enum: mm, m) |
| `params` | `object` | Да |  |
| `part_id` | `string` | Да |  |

#### Пример запроса

```json
{"name": "modify_feature", "arguments": {}}
```

---

### 7. `get_feature_tree`

Retrieves the.... Units:mm.Common errors:-.Next step:-.Example:{}.

#### Входные параметры

| Параметр | Тип | Обязателен | Описание |
|---|---|---|---|
| `length_unit` | `string` | Нет | (enum: mm, m) |
| `part_id` | `string` | Да |  |

#### Пример запроса

```json
{"name": "get_feature_tree", "arguments": {}}
```

---

### 8. `cut_helical_groove`

Cuts helical .... Units:mm.Common errors:-.Next step:-.Example:{}.

#### Входные параметры

| Параметр | Тип | Обязателен | Описание |
|---|---|---|---|
| `clearance` | `number` | Нет | mm |
| `groove_radius` | `number` | Нет | mm |
| `height` | `number` | Да | mm |
| `helix_radius` | `number` | Нет | mm |
| `is_internal` | `boolean` | Нет |  |
| `is_right_hand` | `boolean` | Нет |  |
| `lead_in_chamfer` | `any` | Нет |  |
| `lead_out_chamfer` | `any` | Нет |  |
| `length_unit` | `string` | Нет | (enum: mm, m) |
| `nominal_diameter` | `number` | Нет | mm |
| `part_id` | `string` | Да |  |
| `pitch` | `number` | Нет | deg |
| `profile_type` | `string` | Нет | (enum: circular, metric_60) |
| `start_z` | `number` | Нет | mm |
| `starts` | `integer` | Нет | mm |
| `thread_spec` | `string` | Нет |  |

#### Пример запроса

```json
{"name": "cut_helical_groove", "arguments": {}}
```

---

### 9. `boolean_difference`

Subtracts the.... Units:mm.Common errors:-.Next step:-.Example:{}.

#### Входные параметры

| Параметр | Тип | Обязателен | Описание |
|---|---|---|---|
| `keep_tool` | `boolean` | Нет |  |
| `length_unit` | `string` | Нет | (enum: mm, m) |
| `new_part_id` | `string` | Нет |  |
| `target_part_id` | `string` | Да |  |
| `tool_part_id` | `string` | Да |  |

#### Пример запроса

```json
{"name": "boolean_difference", "arguments": {}}
```

---

### 10. `create_joint`

Creates kinematic joint (revolute|prismatic|spherical|fixed|gear); gear omega_b = -ratio * omega_a. Units: length_unit (mm|m), limits_unit (deg|rad). Common errors: PART_NOT_FOUND. Next step: set_joint_motor. Example: {}.

#### Входные параметры

| Параметр | Тип | Обязателен | Описание |
|---|---|---|---|
| `anchor_a` | `array` | Нет | mm |
| `anchor_b` | `array` | Нет | mm |
| `axis` | `array` | Нет | dimensionless |
| `axis_a` | `array` | Нет | dimensionless |
| `axis_b` | `array` | Нет | dimensionless |
| `contact_exclusion_radius` | `number` | Нет | mm (exclusion radius around joint anchor when contacts_enabled=true) |
| `contacts_enabled` | `boolean` | Нет | Enable solver contact impulses between part_a and part_b (default false) |
| `enabled` | `boolean` | Нет |  |
| `joint_id` | `string` | Нет |  |
| `joint_type` | `string` | Да | (enum: revolute, prismatic, spherical, fixed, gear) |
| `length_unit` | `string` | Нет | (enum: mm, m) |
| `limits` | `array` | Нет | deg\|rad via limits_unit (or mm for prismatic) |
| `limits_unit` | `string` | Нет | (enum: deg, rad) |
| `part_a` | `string` | Да |  |
| `part_b` | `string` | Да |  |
| `ratio` | `number` | Нет | dimensionless (omega_b = -ratio * omega_a, ratio = -omega_b / omega_a) |
| `teeth_a` | `number` | Нет | dimensionless |
| `teeth_b` | `number` | Нет | dimensionless |

#### Пример запроса

```json
{"name": "create_joint", "arguments": {}}
```

---

### 11. `set_joint_motor`

Activates vel.... Units:mm.Common errors:-.Next step:-.Example:{}.

#### Входные параметры

| Параметр | Тип | Обязателен | Описание |
|---|---|---|---|
| `joint_id` | `string` | Да |  |
| `length_unit` | `string` | Нет | (enum: mm, m) |
| `limits_unit` | `string` | Нет | (enum: deg, rad) |
| `max_force` | `number` | Да | N*m |
| `position_gain` | `number` | Нет | mm |
| `target_position` | `number` | Нет | deg |
| `target_velocity` | `number` | Нет | rad/s |

#### Пример запроса

```json
{"name": "set_joint_motor", "arguments": {}}
```

---

### 12. `run_physics_simulation`

Steps the f64.... Units:mm.Common errors:-.Next step:-.Example:{}.

#### Входные параметры

| Параметр | Тип | Обязателен | Описание |
|---|---|---|---|
| `adjacent_penetration_tolerance` | `number` | Нет | mm (default 0.2 mm; threshold for diagnostic adjacent_penetrations audit) |
| `collider_mode` | `string` | Нет |  |
| `contact_ignore_pairs` | `array` | Нет |  |
| `contacts_enabled` | `boolean` | Нет |  |
| `duration_seconds` | `number` | Да | second |
| `gravity` | `array` | Нет | m/s |
| `joint_contact_exclusion_radius` | `number` | Нет | mm (temporary anchor exclusion radius for joints enabled by joint_contacts_mode) |
| `joint_contacts_mode` | `string` | Нет | (enum: per_joint, non_gear, all, none) |
| `step_size_ms` | `number` | Нет | Duration in milliseconds (ms) |

#### Пример запроса

```json
{"name": "run_physics_simulation", "arguments": {}}
```

---

### 13. `run_fea_analysis`

Generates a 3.... Units:mm.Common errors:-.Next step:-.Example:{}.

#### Входные параметры

| Параметр | Тип | Обязателен | Описание |
|---|---|---|---|
| `accuracy_mode` | `string` | Нет | (enum: fast, standard, high) |
| `convergence_study` | `boolean` | Нет |  |
| `element_order` | `integer` | Нет | dimensionless |
| `fea_case` | `string` | Нет |  |
| `fixed` | `array` | Нет |  |
| `fixed[].components` | `string` | Нет | (enum: all, x, y, z, xy, xz, yz) |
| `fixed[].face` | `string` | Нет |  |
| `fixed[].face_id` | `integer` | Нет | mm |
| `fixed[].faces` | `array` | Нет |  |
| `fixed[].tolerance` | `number` | Нет | mm |
| `fixed[].where` | `object` | Нет |  |
| `fixed_faces` | `array` | Нет |  |
| `length_unit` | `string` | Нет | (enum: mm, m) |
| `levels` | `array` | Нет |  |
| `loads` | `array` | Нет |  |
| `loads[].face` | `string` | Нет |  |
| `loads[].face_id` | `integer` | Нет | mm |
| `loads[].faces` | `array` | Нет |  |
| `loads[].force` | `array` | Нет | Newton |
| `loads[].moment` | `array` | Нет | N*m |
| `loads[].pressure` | `number` | Нет | MPa |
| `loads[].tolerance` | `number` | Нет | mm |
| `loads[].where` | `object` | Нет |  |
| `max_seconds` | `number` | Нет | second |
| `mesh_density` | `string` | Нет | (enum: coarse, medium, fine) |
| `part_id` | `string` | Нет |  |
| `part_ids` | `array` | Нет |  |
| `tied_contacts` | `array` | Нет |  |
| `tied_contacts[].face_a` | `string` | Нет |  |
| `tied_contacts[].face_b` | `string` | Нет |  |
| `tied_contacts[].part_a` | `string` | Да |  |
| `tied_contacts[].part_b` | `string` | Да |  |
| `tied_contacts[].tolerance` | `number` | Нет | mm |

#### Пример запроса

```json
{"name": "run_fea_analysis", "arguments": {}}
```

---

### 14. `get_fea_heatmap_image`

Renders an of.... Units:mm.Common errors:-.Next step:-.Example:{}.

#### Входные параметры

| Параметр | Тип | Обязателен | Описание |
|---|---|---|---|
| `camera_eye` | `array` | Нет | mm |
| `camera_orbit` | `object` | Нет |  |
| `camera_orbit.azimuth_deg` | `number` | Нет | deg |
| `camera_orbit.elevation_deg` | `number` | Нет | deg |
| `camera_orbit.zoom` | `number` | Нет | mm |
| `camera_preset` | `string` | Нет | (enum: isometric, iso, front, back, left, right, top, bottom) |
| `camera_target` | `array` | Нет | mm |
| `clip_plane` | `any` | Нет |  |
| `height` | `integer` | Нет | px |
| `layout` | `string` | Нет | (enum: single, multiview_2x2) |
| `length_unit` | `string` | Нет | (enum: mm, m) |
| `part_id` | `string` | Да |  |
| `show_annotations` | `boolean` | Нет |  |
| `width` | `integer` | Нет | px |

#### Пример запроса

```json
{"name": "get_fea_heatmap_image", "arguments": {}}
```

---

### 15. `capture_viewport`

Captures offscreen PNG/Base64 viewport (output_path restricted to workspace root or MCP_CAD_ALLOWED_OUTPUT_DIRS; omit for Base64). Units: px (1..=4096). Common errors: PART_NOT_FOUND, INVALID_ARGUMENT, VIEWER_EMPTY_MESH. Next step: export_stl. Example: {}.

#### Входные параметры

| Параметр | Тип | Обязателен | Описание |
|---|---|---|---|
| `camera_eye` | `array` | Нет | mm |
| `camera_orbit` | `object` | Нет |  |
| `camera_orbit.azimuth_deg` | `number` | Нет | deg |
| `camera_orbit.elevation_deg` | `number` | Нет | deg |
| `camera_orbit.zoom` | `number` | Нет | mm |
| `camera_preset` | `string` | Нет | (enum: isometric, iso, front, back, left, right, top, bottom) |
| `camera_target` | `array` | Нет | mm |
| `clip_plane` | `any` | Нет |  |
| `debug_mode` | `string` | Нет | (enum: none, wireframe, shaded_wireframe, normals, backfaces, boundary_edges, flat_shading) |
| `height` | `integer` | Нет | px |
| `include_base64` | `boolean` | Нет |  |
| `layout` | `string` | Нет | (enum: single, multiview_2x2) |
| `length_unit` | `string` | Нет | (enum: mm, m) |
| `output_path` | `string` | Нет | PNG output path confined to workspace root (or MCP_CAD_ALLOWED_OUTPUT_DIRS); when set, include_base64 defaults to false |
| `part_id` | `string` | Нет |  |
| `show_annotations` | `boolean` | Нет |  |
| `width` | `integer` | Нет | px |

#### Пример запроса

```json
{"name": "capture_viewport", "arguments": {}}
```

---

### 16. `export_stl`

Exports one C.... Units:mm.Common errors:-.Next step:-.Example:{}.

#### Входные параметры

| Параметр | Тип | Обязателен | Описание |
|---|---|---|---|
| `angular_tolerance_deg` | `number` | Нет | deg |
| `binary` | `boolean` | Нет |  |
| `chord_tolerance` | `number` | Нет | mm |
| `file_path` | `string` | Нет |  |
| `filepath` | `string` | Нет |  |
| `length_unit` | `string` | Нет | (enum: mm, m) |
| `max_edge_length` | `number` | Нет | mm |
| `output_dir` | `string` | Нет |  |
| `part_id` | `string` | Нет |  |
| `part_ids` | `array` | Нет |  |
| `quality` | `string` | Нет | (enum: current, coarse, medium, fine) |
| `stl_unit` | `string` | Нет | (enum: mm, m) |

#### Пример запроса

```json
{"name": "export_stl", "arguments": {}}
```

---

### 17. `get_simulation_metrics_json`

Returns the c.... Units:mm.Common errors:-.Next step:-.Example:{}.

#### Входные параметры

| Параметр | Тип | Обязателен | Описание |
|---|---|---|---|
| `length_unit` | `string` | Нет | (enum: mm, m) |

#### Пример запроса

```json
{"name": "get_simulation_metrics_json", "arguments": {}}
```

---

### 18. `open_preview_window`

Opens 3D viewer window (spawns binary with --stl). Units: mm. Common errors: PART_NOT_FOUND. Next step: capture_viewport. Example: {}.

#### Входные параметры

| Параметр | Тип | Обязателен | Описание |
|---|---|---|---|
| `part_id` | `string` | Нет |  |

#### Пример запроса

```json
{"name": "open_preview_window", "arguments": {}}
```

---

### 19. `import_stl`

Imports an ex.... Units:mm.Common errors:-.Next step:-.Example:{}.

#### Входные параметры

| Параметр | Тип | Обязателен | Описание |
|---|---|---|---|
| `file_path` | `string` | Нет |  |
| `filepath` | `string` | Нет |  |
| `is_fixed` | `boolean` | Нет |  |
| `length_unit` | `string` | Нет | (enum: mm, m) |
| `material` | `string` | Нет |  |
| `name` | `string` | Нет |  |
| `part_id` | `string` | Нет |  |
| `stl_unit` | `string` | Нет | (enum: mm, m, auto) |

#### Пример запроса

```json
{"name": "import_stl", "arguments": {}}
```

---

### 20. `tessellate_part`

Evaluates ada.... Units:mm.Common errors:-.Next step:-.Example:{}.

#### Входные параметры

| Параметр | Тип | Обязателен | Описание |
|---|---|---|---|
| `angular_tolerance_deg` | `number` | Нет | deg |
| `chord_tolerance` | `number` | Нет | mm |
| `length_unit` | `string` | Нет | (enum: mm, m) |
| `max_edge_length` | `number` | Нет | mm |
| `part_id` | `string` | Да |  |
| `quality` | `string` | Нет | (enum: coarse, medium, fine) |

#### Пример запроса

```json
{"name": "tessellate_part", "arguments": {}}
```

---

### 21. `query_part_geometry`

Inspects deta.... Units:mm.Common errors:-.Next step:-.Example:{}.

#### Входные параметры

| Параметр | Тип | Обязателен | Описание |
|---|---|---|---|
| `face_selector` | `any` | Нет |  |
| `length_unit` | `string` | Нет | (enum: mm, m) |
| `part_id` | `string` | Да |  |
| `where` | `object` | Нет |  |

#### Пример запроса

```json
{"name": "query_part_geometry", "arguments": {}}
```

---

### 22. `boolean_union`

Performs a CS.... Units:mm.Common errors:-.Next step:-.Example:{}.

#### Входные параметры

| Параметр | Тип | Обязателен | Описание |
|---|---|---|---|
| `keep_tool` | `boolean` | Нет |  |
| `length_unit` | `string` | Нет | (enum: mm, m) |
| `new_part_id` | `string` | Нет |  |
| `target_part_id` | `string` | Да |  |
| `tool_part_id` | `string` | Да |  |

#### Пример запроса

```json
{"name": "boolean_union", "arguments": {}}
```

---

### 23. `boolean_intersection`

Performs a CS.... Units:mm.Common errors:-.Next step:-.Example:{}.

#### Входные параметры

| Параметр | Тип | Обязателен | Описание |
|---|---|---|---|
| `keep_tool` | `boolean` | Нет |  |
| `length_unit` | `string` | Нет | (enum: mm, m) |
| `new_part_id` | `string` | Нет |  |
| `target_part_id` | `string` | Да |  |
| `tool_part_id` | `string` | Да |  |

#### Пример запроса

```json
{"name": "boolean_intersection", "arguments": {}}
```

---

### 24. `transform_part`

Applies trans.... Units:mm.Common errors:-.Next step:-.Example:{}.

#### Входные параметры

| Параметр | Тип | Обязателен | Описание |
|---|---|---|---|
| `align_face` | `object` | Нет |  |
| `align_face.face` | `any` | Нет |  |
| `align_face.target_point` | `array` | Нет | mm |
| `length_unit` | `string` | Нет | (enum: mm, m) |
| `part_id` | `string` | Да |  |
| `pivot_face` | `any` | Нет |  |
| `rotation_deg` | `array` | Нет | deg |
| `scale` | `array` | Нет | dimensionless |
| `translation` | `array` | Нет | mm |

#### Пример запроса

```json
{"name": "transform_part", "arguments": {}}
```

---

### 25. `define_material`

Defines custom material with Phase 5 fields: ultimate_strength_mpa, ultimate_strength_pa, hardening_modulus_gpa, hardening_modulus_pa, fracture_strain, fracture_energy_j_m2, friction_coeff, failure_mode. Units: kg/m3, GPa, MPa, Pa, j/m^2. Common errors: INVALID_ARGUMENT. Next step: create_part. Example: {}.

#### Входные параметры

| Параметр | Тип | Обязателен | Описание |
|---|---|---|---|
| `density_kg_m3` | `number` | Да | kg |
| `failure_mode` | `string` | Нет | (enum: ductile, brittle) |
| `fracture_energy_j_m2` | `number` | Нет | j/m^2 |
| `fracture_strain` | `number` | Нет | dimensionless |
| `friction_coeff` | `number` | Нет | dimensionless |
| `hardening_modulus_gpa` | `number` | Нет | GPa |
| `id` | `string` | Да |  |
| `name` | `string` | Нет |  |
| `poisson_ratio` | `number` | Да | dimensionless |
| `ultimate_strength_mpa` | `number` | Нет | MPa |
| `yield_strength_mpa` | `number` | Да | MPa |
| `young_modulus_gpa` | `number` | Да | GPa |

#### Пример запроса

```json
{"name": "define_material", "arguments": {}}
```

---

### 26. `batch_cad_operations`

Executes a pi.... Units:mm.Common errors:-.Next step:-.Example:{}.

#### Входные параметры

| Параметр | Тип | Обязателен | Описание |
|---|---|---|---|
| `operations` | `array` | Да |  |
| `operations[].as` | `string` | Нет |  |
| `operations[].params` | `object` | Да |  |
| `operations[].tool` | `string` | Да |  |
| `post_check` | `object` | Нет |  |
| `post_check.capture_viewport` | `any` | Нет |  |
| `post_check.check_requirements` | `boolean` | Нет |  |
| `post_check.part_ids` | `array` | Нет |  |
| `post_check.query_geometry` | `any` | Нет |  |
| `post_check.scene_summary` | `boolean` | Нет |  |
| `post_check.validate_mesh` | `boolean` | Нет |  |
| `response_mode` | `string` | Нет | (enum: full, summary, last_only) |
| `vars` | `object` | Нет |  |

#### Пример запроса

```json
{"name": "batch_cad_operations", "arguments": {}}
```

---

### 27. `validate_mesh`

Checks manifoldness & quality (strict_slivers for sliver strictness). Units: mm|m. Common errors: PART_NOT_FOUND. Next step: run_fea_analysis. Example: {}.

#### Входные параметры

| Параметр | Тип | Обязателен | Описание |
|---|---|---|---|
| `expected_genus` | `integer` | Нет | mm |
| `length_unit` | `string` | Нет | (enum: mm, m) |
| `part_id` | `string` | Да |  |
| `strict_slivers` | `boolean` | Нет |  |

#### Пример запроса

```json
{"name": "validate_mesh", "arguments": {}}
```

---

### 28. `optimize_feature_tree`

Runs the Cost.... Units:mm.Common errors:-.Next step:-.Example:{}.

#### Входные параметры

| Параметр | Тип | Обязателен | Описание |
|---|---|---|---|
| `apply` | `boolean` | Нет |  |
| `length_unit` | `string` | Нет | (enum: mm, m) |
| `part_id` | `string` | Да |  |

#### Пример запроса

```json
{"name": "optimize_feature_tree", "arguments": {}}
```

---

### 29. `set_units`

Sets the acti.... Units:mm.Common errors:-.Next step:-.Example:{}.

#### Входные параметры

| Параметр | Тип | Обязателен | Описание |
|---|---|---|---|
| `length_unit` | `string` | Да | (enum: mm, m) |

#### Пример запроса

```json
{"name": "set_units", "arguments": {}}
```

---

### 30. `save_project`

Saves the com.... Units:mm.Common errors:-.Next step:-.Example:{}.

#### Входные параметры

| Параметр | Тип | Обязателен | Описание |
|---|---|---|---|
| `include_simulation_data` | `boolean` | Нет |  |
| `path` | `string` | Да |  |
| `project_name` | `string` | Нет |  |

#### Пример запроса

```json
{"name": "save_project", "arguments": {}}
```

---

### 31. `load_project`

Atomically lo.... Units:mm.Common errors:-.Next step:-.Example:{}.

#### Входные параметры

| Параметр | Тип | Обязателен | Описание |
|---|---|---|---|
| `path` | `string` | Да |  |

#### Пример запроса

```json
{"name": "load_project", "arguments": {}}
```

---

### 32. `set_requirements`

Declares engi.... Units:mm.Common errors:-.Next step:-.Example:{}.

#### Входные параметры

| Параметр | Тип | Обязателен | Описание |
|---|---|---|---|
| `auto_check` | `boolean` | Нет |  |
| `length_unit` | `string` | Нет | (enum: mm, m) |
| `part_id` | `string` | Нет |  |
| `requirements` | `array` | Да |  |
| `requirements[].dims` | `array` | Нет | mm |
| `requirements[].expected` | `integer` | Нет | deg |
| `requirements[].expected_genus` | `integer` | Нет | mm |
| `requirements[].fea_case` | `string` | Нет |  |
| `requirements[].id` | `string` | Нет |  |
| `requirements[].kg` | `number` | Нет | kg |
| `requirements[].pairs` | `array` | Нет |  |
| `requirements[].type` | `string` | Да | (enum: bbox_max, bbox_min, mass_max, mesh_valid, min_safety_factor, no_interference, mechanism_dof) |
| `requirements[].value` | `number` | Нет | dimensionless |
| `scope` | `string` | Нет | (enum: part, scene) |

#### Пример запроса

```json
{"name": "set_requirements", "arguments": {}}
```

---

### 33. `check_requirements`

Evaluates reg.... Units:mm.Common errors:-.Next step:-.Example:{}.

#### Входные параметры

| Параметр | Тип | Обязателен | Описание |
|---|---|---|---|
| `length_unit` | `string` | Нет | (enum: mm, m) |
| `part_id` | `string` | Нет |  |

#### Пример запроса

```json
{"name": "check_requirements", "arguments": {}}
```

---

### 34. `get_scene_summary`

Returns a com.... Units:mm.Common errors:-.Next step:-.Example:{}.

#### Входные параметры

| Параметр | Тип | Обязателен | Описание |
|---|---|---|---|
| `length_unit` | `string` | Нет | (enum: mm, m) |

#### Пример запроса

```json
{"name": "get_scene_summary", "arguments": {}}
```

---

### 35. `get_part_load_cases`

Extracts dyna.... Units:mm.Common errors:-.Next step:-.Example:{}.

#### Входные параметры

| Параметр | Тип | Обязателен | Описание |
|---|---|---|---|
| `length_unit` | `string` | Нет | (enum: mm, m) |
| `part_id` | `string` | Да |  |
| `select` | `any` | Нет |  |

#### Пример запроса

```json
{"name": "get_part_load_cases", "arguments": {}}
```

---

### 36. `run_fea_from_simulation`

Runs 3D Finit.... Units:mm.Common errors:-.Next step:-.Example:{}.

#### Входные параметры

| Параметр | Тип | Обязателен | Описание |
|---|---|---|---|
| `accuracy_mode` | `string` | Нет | (enum: fast, standard, high) |
| `convergence_study` | `boolean` | Нет |  |
| `element_order` | `integer` | Нет | dimensionless |
| `fea_case` | `string` | Нет |  |
| `joint_faces` | `object` | Нет |  |
| `length_unit` | `string` | Нет | (enum: mm, m) |
| `levels` | `array` | Нет |  |
| `load_radius` | `number` | Нет | mm |
| `max_seconds` | `number` | Нет | second |
| `mesh_density` | `string` | Нет | (enum: coarse, medium, fine) |
| `part_id` | `string` | Да |  |
| `select` | `any` | Нет |  |

#### Пример запроса

```json
{"name": "run_fea_from_simulation", "arguments": {}}
```

---

### 37. `check_gear_strength`

Checks spur gear bending/pitting (youngs_modulus_gpa in GPa, poissons_ratio dimensionless (-1.0, 0.5)). Units: mm|m, GPa, MPa, N*m, rpm. Common errors: UNKNOWN_MATERIAL. Next step: run_fea_analysis. Example: {}.

#### Входные параметры

| Параметр | Тип | Обязателен | Описание |
|---|---|---|---|
| `allowable_bending_stress_mpa` | `number` | Нет | MPa |
| `allowable_contact_stress_mpa` | `number` | Нет | MPa |
| `face_width` | `number` | Нет | mm |
| `length_unit` | `string` | Нет | (enum: mm, m) |
| `manufacturing_method` | `string` | Нет | (enum: commercial_cut, precision_ground, static) |
| `material` | `string` | Нет |  |
| `mating_material` | `string` | Нет |  |
| `mating_teeth` | `integer` | Нет | dimensionless |
| `module` | `number` | Нет | mm |
| `part_id` | `string` | Нет |  |
| `poissons_ratio` | `number` | Нет | dimensionless in (-1.0, 0.5) |
| `power_kw` | `number` | Нет | watt |
| `power_watts` | `number` | Нет | m/s |
| `pressure_angle_deg` | `number` | Нет | deg |
| `speed_rpm` | `number` | Нет | rad/s |
| `teeth` | `integer` | Нет | dimensionless |
| `torque` | `number` | Нет | N*m |
| `yield_strength_mpa` | `number` | Нет | MPa |
| `youngs_modulus_gpa` | `number` | Нет | GPa |

#### Пример запроса

```json
{"name": "check_gear_strength", "arguments": {}}
```

---

### 38. `analyze_mechanism`

Analyzes mech.... Units:mm.Common errors:-.Next step:-.Example:{}.

#### Входные параметры

| Параметр | Тип | Обязателен | Описание |
|---|---|---|---|
| `length_unit` | `string` | Нет | (enum: mm, m) |
| `part_ids` | `array` | Нет |  |
| `rank_tolerance` | `number` | Нет | dimensionless |

#### Пример запроса

```json
{"name": "analyze_mechanism", "arguments": {}}
```

---

### 39. `check_interference`

Performs stat.... Units:mm.Common errors:-.Next step:-.Example:{}.

#### Входные параметры

| Параметр | Тип | Обязателен | Описание |
|---|---|---|---|
| `ignore_adjacent` | `boolean` | Нет | Skip all joint-connected pairs (still audits non-gear pairs in skipped_adjacent_interferences) |
| `ignore_joint_types` | `array` | Нет | Joint types to skip (e.g. `["gear"]`) while keeping revolute/prismatic/fixed pairs checked |
| `ignore_pairs` | `array` | Нет | Explicit `[part_a, part_b]` pairs to exclude |
| `length_unit` | `string` | Нет | (enum: mm, m) |
| `pairs` | `array` | Нет |  |
| `part_ids` | `array` | Нет |  |
| `penetration_tolerance` | `number` | Нет | mm (default 0; overlaps <= tolerance marked within_tolerance) |

#### Пример запроса

```json
{"name": "check_interference", "arguments": {}}
```

---

### 40. `sweep_joint`

Sweeps a 'rev.... Units:mm.Common errors:-.Next step:-.Example:{}.

#### Входные параметры

| Параметр | Тип | Обязателен | Описание |
|---|---|---|---|
| `angle_unit` | `string` | Нет | (enum: deg, rad) |
| `from` | `number` | Да | deg |
| `ignore_adjacent` | `boolean` | Нет | Skip all joint-connected pairs (prefer ignore_joint_types) |
| `ignore_joint_types` | `array` | Нет | Joint types to skip along sweep (e.g. `["gear"]`) |
| `ignore_pairs` | `array` | Нет | Explicit `[part_a, part_b]` pairs to exclude |
| `joint_id` | `string` | Да |  |
| `length_unit` | `string` | Нет | (enum: mm, m) |
| `penetration_tolerance` | `number` | Нет | mm (default 0) |
| `steps` | `integer` | Да | dimensionless |
| `to` | `number` | Да | deg |

#### Пример запроса

```json
{"name": "sweep_joint", "arguments": {}}
```

---

### 41. `apply_recipe`

Applies a nam.... Units:mm.Common errors:-.Next step:-.Example:{}.

#### Входные параметры

| Параметр | Тип | Обязателен | Описание |
|---|---|---|---|
| `length_unit` | `string` | Нет | (enum: mm, m) |
| `params` | `object` | Нет |  |
| `params.active_coils` | `number` | Нет | dimensionless |
| `params.bolt_hole_diameter` | `number` | Нет | mm |
| `params.bolt_holes_count` | `integer` | Нет | dimensionless |
| `params.bore_diameter` | `number` | Нет | mm |
| `params.face_width` | `number` | Нет | mm |
| `params.flange_diameter` | `number` | Нет | mm |
| `params.flange_position` | `string` | Нет | (enum: bottom, top, center) |
| `params.flange_thickness` | `number` | Нет | mm |
| `params.frame_clearance` | `number` | Нет | mm |
| `params.frame_id` | `string` | Нет |  |
| `params.frame_material` | `string` | Нет |  |
| `params.frame_thickness` | `number` | Нет | mm |
| `params.free_length` | `number` | Нет | mm |
| `params.gear_id` | `string` | Нет |  |
| `params.helix_radius` | `number` | Нет | mm |
| `params.id_prefix` | `string` | Нет |  |
| `params.is_fixed` | `boolean` | Нет |  |
| `params.is_right_hand` | `boolean` | Нет |  |
| `params.keyway_depth` | `number` | Нет | mm |
| `params.keyway_length` | `number` | Нет | mm |
| `params.keyway_step_index` | `integer` | Нет | dimensionless |
| `params.keyway_width` | `number` | Нет | mm |
| `params.length_unit` | `string` | Нет | (enum: mm, m) |
| `params.material` | `string` | Нет |  |
| `params.module` | `number` | Нет | mm |
| `params.motor_max_torque_nm` | `number` | Нет | N*m |
| `params.motor_velocity_rad_s` | `number` | Нет | rad/s |
| `params.name` | `string` | Нет |  |
| `params.part_id` | `string` | Нет |  |
| `params.pcd_diameter` | `number` | Нет | mm |
| `params.pinion_id` | `string` | Нет |  |
| `params.pitch` | `number` | Нет | mm |
| `params.pressure_angle_deg` | `number` | Нет | deg |
| `params.sleeve_length` | `number` | Нет | mm |
| `params.sleeve_outer_diameter` | `number` | Нет | mm |
| `params.steps` | `array` | Нет |  |
| `params.teeth_gear` | `integer` | Нет | dimensionless |
| `params.teeth_pinion` | `integer` | Нет | dimensionless |
| `params.wire_radius` | `number` | Нет | mm |
| `recipe` | `string` | Да | (enum: flanged_bushing, stepped_shaft, gear_transmission, coil_spring) |

#### Пример запроса

```json
{"name": "apply_recipe", "arguments": {}}
```

---

### 42. `bake_coupled_simulation`

Runs, monitor.... Units:mm.Common errors:-.Next step:-.Example:{}.

#### Входные параметры

| Параметр | Тип | Обязателен | Описание |
|---|---|---|---|
| `accuracy_level` | `string` | Нет | (enum: standard, high, ultra) |
| `action` | `string` | Нет | (enum: bake, status, cancel) |
| `async_mode` | `boolean` | Нет |  |
| `contact_friction` | `number` | Нет | dimensionless |
| `corotated` | `boolean` | Нет |  |
| `crack_max_penetration_tol` | `number` | Нет | mm (active length_unit) |
| `crack_self_contact_friction` | `number` | Нет | dimensionless |
| `dt_max_ms` | `number` | Нет | Duration in milliseconds (ms) |
| `dt_min_ms` | `number` | Нет | Duration in milliseconds (ms) |
| `dt_ms` | `number` | Нет | Duration in milliseconds (ms) |
| `duration_s` | `number` | Нет | second |
| `enable_contact` | `boolean` | Нет |  |
| `enable_fracture` | `boolean` | Нет |  |
| `enable_plasticity` | `boolean` | Нет |  |
| `face_split_normal_alignment` | `number` | Нет | dimensionless |
| `fixed_faces` | `array` | Нет | AABB (min_x..max_z) or named CAD faces (e.g. cap_bottom, cap_top); tolerance in length_unit |
| `force_curve` | `object` | Нет | Load time curve: type (constant\|ramp\|pulse\|sine), amplitude, duration_s (ramp), start_s/end_s (pulse), frequency_hz/phase_rad (sine) |
| `force_curve.amplitude` | `number` | Нет | dimensionless |
| `force_curve.duration_s` | `number` | Нет | second |
| `force_curve.end_s` | `number` | Нет | second |
| `force_curve.frequency_hz` | `number` | Нет | Hz |
| `force_curve.phase_rad` | `number` | Нет | dimensionless |
| `force_curve.start_s` | `number` | Нет | second |
| `force_curve.type` | `string` | Нет | (enum: constant, ramp, pulse, sine) |
| `fracture_topology_mode` | `string` | Нет | (enum: element_erosion, face_splitting) |
| `gravity` | `array` | Нет | m/s |
| `hht_alpha` | `number` | Нет | dimensionless |
| `initial_overlap_mode` | `string` | Нет | (enum: offset, ramp_in, strict) |
| `initial_overlap_ramp_ms` | `number` | Нет | Duration in milliseconds (ms) |
| `initial_velocities` | `any` | Нет |  |
| `job_id` | `string` | Нет |  |
| `length_unit` | `string` | Нет | (enum: mm, m) |
| `linear_solver` | `string` | Нет | (enum: auto, ldlt, ic_pcg, ssor_pcg, jacobi_pcg) |
| `loads` | `array` | Нет | AABB (min_x..max_z) or named CAD faces (e.g. cap_bottom, cap_top); tolerance in length_unit |
| `mass_matrix` | `string` | Нет | (enum: consistent, lumped) |
| `max_frames` | `integer` | Нет | mm |
| `mesh_density` | `string` | Нет | (enum: coarse, medium, fine) |
| `output_fps` | `number` | Нет | dimensionless |
| `part_ids` | `array` | Нет |  |
| `use_physics_joints` | `boolean` | Нет |  |
| `wait_for_new_frame` | `boolean` | Нет |  |
| `wait_timeout_ms` | `integer` | Нет | Duration in milliseconds (ms) |

#### Пример запроса

```json
{"name": "bake_coupled_simulation", "arguments": {}}
```

---

### 43. `query_simulation_frame`

Queries a com.... Units:mm.Common errors:-.Next step:-.Example:{}.

#### Входные параметры

| Параметр | Тип | Обязателен | Описание |
|---|---|---|---|
| `frame_index` | `integer` | Нет | mm |
| `include_fragment_meshes` | `boolean` | Нет |  |
| `include_mesh_fields` | `boolean` | Нет |  |
| `length_unit` | `string` | Нет | (enum: mm, m) |
| `part_id` | `string` | Нет |  |
| `simulation_id` | `string` | Нет |  |
| `time_s` | `number` | Нет | second |

#### Пример запроса

```json
{"name": "query_simulation_frame", "arguments": {}}
```

---

### 44. `sculpt_stroke`

Applies an or.... Units:mm.Common errors:-.Next step:-.Example:{}.

#### Входные параметры

| Параметр | Тип | Обязателен | Описание |
|---|---|---|---|
| `auto_subdivide` | `boolean` | Нет |  |
| `brush` | `string` | Нет | (enum: standard, clay_buildup, inflate, smooth, flatten, crease, pinch, move, grab, snake_hook) |
| `dyntopo_collapse_factor` | `number` | Нет | dimensionless |
| `dyntopo_constant_detail` | `number` | Нет | mm |
| `dyntopo_detail_ratio` | `number` | Нет | dimensionless |
| `dyntopo_enabled` | `boolean` | Нет |  |
| `dyntopo_mode` | `string` | Нет | (enum: relative, constant) |
| `dyntopo_split_factor` | `number` | Нет | dimensionless |
| `falloff` | `string` | Нет | (enum: smooth, linear, sharp, plateau) |
| `invert` | `boolean` | Нет |  |
| `length_unit` | `string` | Нет | (enum: mm, m) |
| `masks` | `array` | Нет |  |
| `part_id` | `string` | Да |  |
| `points` | `array` | Нет |  |
| `points[].delta` | `array` | Нет | mm |
| `points[].normal` | `array` | Нет | dimensionless |
| `points[].position` | `array` | Да | mm |
| `project_to_surface` | `boolean` | Нет |  |
| `radial_count` | `integer` | Нет | mm |
| `radius` | `number` | Нет | mm |
| `ray_direction` | `array` | Нет | mm |
| `strength` | `number` | Нет | dimensionless |
| `symmetry_x` | `boolean` | Нет |  |
| `symmetry_y` | `boolean` | Нет |  |
| `symmetry_z` | `boolean` | Нет |  |

#### Пример запроса

```json
{"name": "sculpt_stroke", "arguments": {}}
```

---

### 45. `subdivide_mesh`

Applies globa.... Units:mm.Common errors:-.Next step:-.Example:{}.

#### Входные параметры

| Параметр | Тип | Обязателен | Описание |
|---|---|---|---|
| `iterations` | `integer` | Нет | dimensionless |
| `length_unit` | `string` | Нет | (enum: mm, m) |
| `part_id` | `string` | Да |  |
| `smooth_factor` | `number` | Нет | dimensionless |

#### Пример запроса

```json
{"name": "subdivide_mesh", "arguments": {}}
```

---

### 46. `raycast_surface`

Queries exact.... Units:mm.Common errors:-.Next step:-.Example:{}.

#### Входные параметры

| Параметр | Тип | Обязателен | Описание |
|---|---|---|---|
| `all_hits` | `boolean` | Нет |  |
| `camera_orbit` | `object` | Нет |  |
| `camera_preset` | `string` | Нет | (enum: isometric, iso, front, back, left, right, top, bottom) |
| `closest_points` | `array` | Нет | mm |
| `direction` | `array` | Нет | mm |
| `height` | `integer` | Нет | mm |
| `length_unit` | `string` | Нет | (enum: mm, m) |
| `max_distance` | `number` | Нет | mm |
| `origin` | `array` | Нет | mm |
| `part_id` | `string` | Да |  |
| `pixels` | `array` | Нет | mm |
| `point` | `array` | Нет | mm |
| `rays` | `array` | Нет |  |
| `screen_points` | `array` | Нет | mm |
| `width` | `integer` | Нет | mm |

#### Пример запроса

```json
{"name": "raycast_surface", "arguments": {}}
```

---

### 47. `remesh_mesh`

Watertight Su.... Units:mm.Common errors:-.Next step:-.Example:{}.

#### Входные параметры

| Параметр | Тип | Обязателен | Описание |
|---|---|---|---|
| `length_unit` | `string` | Нет | (enum: mm, m) |
| `part_id` | `string` | Да |  |
| `reproject_strength` | `number` | Нет | mm |
| `smooth_iterations` | `integer` | Нет | dimensionless |
| `voxel_size` | `number` | Нет | mm |

#### Пример запроса

```json
{"name": "remesh_mesh", "arguments": {}}
```

---

### 48. `manage_feature`

Deletes, supp.... Units:mm.Common errors:-.Next step:-.Example:{}.

#### Входные параметры

| Параметр | Тип | Обязателен | Описание |
|---|---|---|---|
| `action` | `string` | Да | (enum: delete, suppress, unsuppress) |
| `feature_id` | `string` | Да |  |
| `length_unit` | `string` | Нет | (enum: mm, m) |
| `part_id` | `string` | Да |  |

#### Пример запроса

```json
{"name": "manage_feature", "arguments": {}}
```

---

### 49. `update_part`

Updates a par.... Units:mm.Common errors:-.Next step:-.Example:{}.

#### Входные параметры

| Параметр | Тип | Обязателен | Описание |
|---|---|---|---|
| `collider_type` | `any` | Нет |  |
| `color` | `any` | Нет |  |
| `is_fixed` | `boolean` | Нет |  |
| `material` | `string` | Нет |  |
| `name` | `string` | Нет |  |
| `part_id` | `string` | Да |  |

#### Пример запроса

```json
{"name": "update_part", "arguments": {}}
```

---

### 50. `clone_part`

Deeply clones.... Units:mm.Common errors:-.Next step:-.Example:{}.

#### Входные параметры

| Параметр | Тип | Обязателен | Описание |
|---|---|---|---|
| `color` | `any` | Нет |  |
| `copy_requirements` | `boolean` | Нет |  |
| `is_fixed` | `boolean` | Нет |  |
| `length_unit` | `string` | Нет | (enum: mm, m) |
| `name` | `string` | Нет |  |
| `new_part_id` | `string` | Нет |  |
| `rotation_deg` | `array` | Нет | deg |
| `source_part_id` | `string` | Да |  |
| `translation` | `array` | Нет | mm |

#### Пример запроса

```json
{"name": "clone_part", "arguments": {}}
```

---

### 51. `manage_joint`

Deletes, enab.... Units:mm.Common errors:-.Next step:-.Example:{}.

#### Входные параметры

| Параметр | Тип | Обязателен | Описание |
|---|---|---|---|
| `action` | `string` | Да | (enum: delete, modify, enable, disable) |
| `joint_id` | `string` | Да |  |
| `length_unit` | `string` | Нет | (enum: mm, m) |
| `params` | `object` | Нет | Updated joint parameters for action='modify' (anchor_a, anchor_b, axis, axis_a, axis_b, limits, limits_unit, ratio, teeth_a, teeth_b, enabled, contacts_enabled, contact_exclusion_radius) |

#### Пример запроса

```json
{"name": "manage_joint", "arguments": {}}
```

---

### 52. `reset_physics_state`

Resets physic.... Units:mm.Common errors:-.Next step:-.Example:{}.

#### Входные параметры

| Параметр | Тип | Обязателен | Описание |
|---|---|---|---|

#### Пример запроса

```json
{"name": "reset_physics_state", "arguments": {}}
```

---

### 53. `clear_scene`

Clears all pa.... Units:mm.Common errors:-.Next step:-.Example:{}.

#### Входные параметры

| Параметр | Тип | Обязателен | Описание |
|---|---|---|---|
| `clear_custom_materials` | `boolean` | Нет |  |
| `reset_units` | `boolean` | Нет |  |

#### Пример запроса

```json
{"name": "clear_scene", "arguments": {}}
```

---

### 54. `extrude_sketch`

Extrudes (add.... Units:mm.Common errors:-.Next step:-.Example:{}.

#### Входные параметры

| Параметр | Тип | Обязателен | Описание |
|---|---|---|---|
| `centered` | `boolean` | Нет |  |
| `corner_fillet_radius` | `number` | Нет | mm |
| `depth` | `number` | Нет | mm |
| `draft_angle_deg` | `number` | Нет | deg |
| `hole_segments` | `array` | Нет |  |
| `holes` | `array` | Нет |  |
| `length_unit` | `string` | Нет | (enum: mm, m) |
| `operation` | `string` | Нет | (enum: add, cut, intersect) |
| `part_id` | `string` | Да |  |
| `plane` | `any` | Нет |  |
| `position` | `array` | Нет | mm |
| `profile` | `array` | Нет | mm |
| `rotation_deg` | `array` | Нет | deg |
| `segments` | `array` | Нет |  |
| `through_all` | `boolean` | Нет |  |
| `twist_deg` | `number` | Нет | deg |
| `vertex_fillets` | `array` | Нет |  |

#### Пример запроса

```json
{"name": "extrude_sketch", "arguments": {}}
```

---

### 55. `define_datum`

Creates or up.... Units:mm.Common errors:-.Next step:-.Example:{}.

#### Входные параметры

| Параметр | Тип | Обязателен | Описание |
|---|---|---|---|
| `angle_deg` | `number` | Нет | deg |
| `axis_direction` | `array` | Нет |  |
| `axis_origin` | `array` | Нет |  |
| `base` | `string` | Нет | (enum: xy, xz, yz) |
| `datum_axis` | `string` | Нет |  |
| `direction` | `array` | Нет |  |
| `face` | `string` | Нет |  |
| `kind` | `string` | Нет | (enum: plane, axis) |
| `length_unit` | `string` | Нет | (enum: mm, m) |
| `method` | `string` | Нет | (enum: auto, offset_principal, three_points, from_face, from_datum, angled, origin_normal) |
| `name` | `string` | Да |  |
| `normal` | `array` | Нет |  |
| `offset` | `number` | Нет | mm |
| `origin` | `array` | Нет |  |
| `part_id` | `string` | Да |  |
| `points` | `array` | Нет |  |
| `source_datum` | `string` | Нет |  |
| `u_axis` | `array` | Нет |  |

#### Пример запроса

```json
{"name": "define_datum", "arguments": {}}
```

---

### 56. `loft_profiles`

Lofts 2+ plan.... Units:mm.Common errors:-.Next step:-.Example:{}.

#### Входные параметры

| Параметр | Тип | Обязателен | Описание |
|---|---|---|---|
| `closed_caps` | `boolean` | Нет |  |
| `guide_curves` | `array` | Нет |  |
| `interpolation` | `string` | Нет | (enum: linear, smooth_spline) |
| `length_unit` | `string` | Нет | (enum: mm, m) |
| `operation` | `string` | Нет | (enum: add, cut, intersect) |
| `part_id` | `string` | Да |  |
| `position` | `array` | Нет | mm |
| `rotation_deg` | `array` | Нет | deg |
| `seam_alignment` | `string` | Нет | (enum: auto_min_twist, fixed_index) |
| `sections` | `array` | Да |  |
| `sections[].corner_fillet_radius` | `number` | Нет | mm |
| `sections[].hole_segments` | `array` | Нет |  |
| `sections[].holes` | `array` | Нет |  |
| `sections[].normal` | `array` | Нет | dimensionless |
| `sections[].offset` | `number` | Нет | mm |
| `sections[].origin` | `array` | Нет | mm |
| `sections[].pivot` | `array` | Нет | mm |
| `sections[].plane` | `any` | Нет |  |
| `sections[].position` | `array` | Нет | mm |
| `sections[].profile` | `array` | Нет | mm |
| `sections[].scale` | `number` | Нет | dimensionless |
| `sections[].segments` | `array` | Нет |  |
| `sections[].twist_deg` | `number` | Нет | deg |
| `sections[].u_axis` | `array` | Нет | dimensionless |
| `sections[].vertex_fillets` | `array` | Нет |  |
| `sections[].z_offset` | `number` | Нет | mm |
| `u_samples` | `integer` | Нет | dimensionless |
| `v_substeps` | `integer` | Нет | dimensionless |
| `wall_thickness` | `number` | Нет | mm |

#### Пример запроса

```json
{"name": "loft_profiles", "arguments": {}}
```

---

### 57. `sweep_profile`

Sweeps a clos.... Units:mm.Common errors:-.Next step:-.Example:{}.

#### Входные параметры

| Параметр | Тип | Обязателен | Описание |
|---|---|---|---|
| `corner_fillet_radius` | `number` | Нет | mm |
| `hole_segments` | `array` | Нет |  |
| `holes` | `array` | Нет |  |
| `length_unit` | `string` | Нет | (enum: mm, m) |
| `operation` | `string` | Нет | (enum: add, cut, intersect) |
| `orientation` | `any` | Нет |  |
| `part_id` | `string` | Да |  |
| `path` | `object` | Да |  |
| `path.axis` | `array` | Нет | dimensionless |
| `path.center` | `array` | Нет | mm |
| `path.is_right_hand` | `boolean` | Нет |  |
| `path.kind` | `string` | Нет | (enum: polyline, spline, helix) |
| `path.pitch` | `number` | Нет | mm |
| `path.points` | `array` | Нет | mm |
| `path.radius` | `number` | Нет | mm |
| `path.turns` | `number` | Нет | dimensionless |
| `path_segments` | `integer` | Нет | dimensionless |
| `position` | `array` | Нет | mm |
| `profile` | `array` | Нет | mm |
| `rotation_deg` | `array` | Нет | deg |
| `scale_end` | `number` | Нет | dimensionless |
| `scale_points` | `array` | Нет | dimensionless |
| `segments` | `array` | Нет |  |
| `twist_deg` | `number` | Нет | deg |
| `vertex_fillets` | `array` | Нет |  |

#### Пример запроса

```json
{"name": "sweep_profile", "arguments": {}}
```

---

### 58. `modify_body_shape`

Applies mold .... Units:mm.Common errors:-.Next step:-.Example:{}.

#### Входные параметры

| Параметр | Тип | Обязателен | Описание |
|---|---|---|---|
| `action` | `string` | Да | (enum: draft, rib, thicken, split_body) |
| `angle_deg` | `number` | Нет | deg |
| `depth` | `number` | Нет | mm |
| `draft_angle_deg` | `number` | Нет | deg |
| `faces` | `array` | Нет |  |
| `keep` | `string` | Нет | (enum: positive, negative) |
| `length_unit` | `string` | Нет | (enum: mm, m) |
| `neutral_origin` | `array` | Нет |  |
| `operation` | `string` | Нет | (enum: add, cut, intersect) |
| `part_id` | `string` | Да |  |
| `path_2d` | `array` | Нет |  |
| `plane` | `any` | Нет |  |
| `plane_normal` | `array` | Нет |  |
| `plane_origin` | `array` | Нет |  |
| `points_grid` | `array` | Нет |  |
| `pull_direction` | `array` | Нет |  |
| `symmetric` | `boolean` | Нет |  |
| `thickness` | `number` | Нет | mm |
| `thickness_grid` | `array` | Нет |  |

#### Пример запроса

```json
{"name": "modify_body_shape", "arguments": {}}
```

---

### 59. `linear_pattern`

Creates a 1D .... Units:mm.Common errors:-.Next step:-.Example:{}.

#### Входные параметры

| Параметр | Тип | Обязателен | Описание |
|---|---|---|---|
| `count` | `integer` | Да | dimensionless |
| `count_2` | `integer` | Нет | dimensionless |
| `direction` | `array` | Да | mm |
| `direction_2` | `array` | Нет | mm |
| `feature_id` | `string` | Нет |  |
| `length_unit` | `string` | Нет | (enum: mm, m) |
| `part_id` | `string` | Да |  |
| `spacing` | `number` | Да | mm |
| `spacing_2` | `number` | Нет | mm |

#### Пример запроса

```json
{"name": "linear_pattern", "arguments": {}}
```

---

### 60. `circular_pattern`

Creates a cir.... Units:mm.Common errors:-.Next step:-.Example:{}.

#### Входные параметры

| Параметр | Тип | Обязателен | Описание |
|---|---|---|---|
| `axis_direction` | `array` | Нет | mm |
| `axis_origin` | `array` | Нет | mm |
| `count` | `integer` | Да | dimensionless |
| `feature_id` | `string` | Нет |  |
| `length_unit` | `string` | Нет | (enum: mm, m) |
| `part_id` | `string` | Да |  |
| `total_angle_deg` | `number` | Нет | deg |

#### Пример запроса

```json
{"name": "circular_pattern", "arguments": {}}
```

---

### 61. `mirror_part`

Mirrors a par.... Units:mm.Common errors:-.Next step:-.Example:{}.

#### Входные параметры

| Параметр | Тип | Обязателен | Описание |
|---|---|---|---|
| `keep_original` | `boolean` | Нет |  |
| `length_unit` | `string` | Нет | (enum: mm, m) |
| `new_part_id` | `string` | Нет |  |
| `part_id` | `string` | Да |  |
| `plane` | `any` | Да |  |

#### Пример запроса

```json
{"name": "mirror_part", "arguments": {}}
```

---

### 62. `mate_parts`

Aligns two as.... Units:mm.Common errors:-.Next step:-.Example:{}.

#### Входные параметры

| Параметр | Тип | Обязателен | Описание |
|---|---|---|---|
| `axial_offset` | `number` | Нет | mm |
| `flush` | `boolean` | Нет |  |
| `length_unit` | `string` | Нет | (enum: mm, m) |
| `mate_type` | `string` | Нет | (enum: coincident, concentric) |
| `moving_face` | `any` | Да |  |
| `moving_part_id` | `string` | Да |  |
| `offset` | `number` | Нет | mm |
| `target_face` | `any` | Да |  |
| `target_part_id` | `string` | Да |  |

#### Пример запроса

```json
{"name": "mate_parts", "arguments": {}}
```

---

### 63. `measure_distance`

Measures exac.... Units:mm.Common errors:-.Next step:-.Example:{}.

#### Входные параметры

| Параметр | Тип | Обязателен | Описание |
|---|---|---|---|
| `face_a` | `any` | Нет |  |
| `face_b` | `any` | Нет |  |
| `length_unit` | `string` | Нет | (enum: mm, m) |
| `part_a` | `string` | Да |  |
| `part_b` | `string` | Да |  |

#### Пример запроса

```json
{"name": "measure_distance", "arguments": {}}
```

---

### 64. `fillet_edges`

Fillets sharp.... Units:mm.Common errors:-.Next step:-.Example:{}.

#### Входные параметры

| Параметр | Тип | Обязателен | Описание |
|---|---|---|---|
| `face_a` | `string` | Нет |  |
| `face_b` | `string` | Нет |  |
| `length_unit` | `string` | Нет | (enum: mm, m) |
| `part_id` | `string` | Да |  |
| `radius` | `number` | Нет | mm |
| `radius_end` | `number` | Нет | mm |
| `radius_points` | `array` | Нет |  |
| `radius_start` | `number` | Нет | mm |
| `segments` | `integer` | Нет | dimensionless |

#### Пример запроса

```json
{"name": "fillet_edges", "arguments": {}}
```

---

### 65. `chamfer_edges`

Chamfers shar.... Units:mm.Common errors:-.Next step:-.Example:{}.

#### Входные параметры

| Параметр | Тип | Обязателен | Описание |
|---|---|---|---|
| `distance` | `number` | Да | mm |
| `face_a` | `string` | Нет |  |
| `face_b` | `string` | Нет |  |
| `length_unit` | `string` | Нет | (enum: mm, m) |
| `part_id` | `string` | Да |  |

#### Пример запроса

```json
{"name": "chamfer_edges", "arguments": {}}
```

---

### 66. `shell_part`

Hollows out a.... Units:mm.Common errors:-.Next step:-.Example:{}.

#### Входные параметры

| Параметр | Тип | Обязателен | Описание |
|---|---|---|---|
| `length_unit` | `string` | Нет | (enum: mm, m) |
| `open_faces` | `array` | Нет |  |
| `part_id` | `string` | Да |  |
| `wall_thickness` | `number` | Да | mm |

#### Пример запроса

```json
{"name": "shell_part", "arguments": {}}
```

---

### 67. `export_step`

Exports analy.... Units:mm.Common errors:-.Next step:-.Example:{}.

#### Входные параметры

| Параметр | Тип | Обязателен | Описание |
|---|---|---|---|
| `allow_faceted_fallback` | `boolean` | Нет |  |
| `filepath` | `string` | Да |  |
| `part_id` | `string` | Нет |  |
| `part_ids` | `array` | Нет |  |

#### Пример запроса

```json
{"name": "export_step", "arguments": {}}
```

---

### 68. `export_3mf`

Exports part(.... Units:mm.Common errors:-.Next step:-.Example:{}.

#### Входные параметры

| Параметр | Тип | Обязателен | Описание |
|---|---|---|---|
| `filepath` | `string` | Да |  |
| `part_id` | `string` | Нет |  |
| `part_ids` | `array` | Нет |  |

#### Пример запроса

```json
{"name": "export_3mf", "arguments": {}}
```

---

### 69. `export_glb`

Exports part(.... Units:mm.Common errors:-.Next step:-.Example:{}.

#### Входные параметры

| Параметр | Тип | Обязателен | Описание |
|---|---|---|---|
| `filepath` | `string` | Да |  |
| `glb_unit` | `string` | Нет | (enum: m, mm) |
| `part_id` | `string` | Нет |  |
| `part_ids` | `array` | Нет |  |

#### Пример запроса

```json
{"name": "export_glb", "arguments": {}}
```

---


