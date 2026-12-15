# MCP-CAD Server: Справочник инструментов API

> Автогенерировано из `mcp-cad-server --dump-api-docs`. Всего инструментов: **65**.

### 1. `create_part`

Creates empty part. Materials: aluminum_6061_t6 (alu_6061, Al6061-T6), steel_structural_aisi1020 (steel_1020), steel_carbon_aisi1045 (steel_1045), steel_high_strength_4140 (steel_4140), stainless_steel_304, titanium_ti6al4v (titanium_grade5_ti6al4v, ti_6al_4v), copper_c11000, brass_c36000 (brass_c360), abs_plastic (pla_filament_3dprint, petg_filament_3dprint), nylon_pa6 (nylon_pa12), borosilicate_glass (pyrex, glass). Units: kg/m3, GPa, MPa. Common errors: UNKNOWN_MATERIAL. Next step: add_feature_primitive. Example: {}.

#### Входные параметры

| Параметр | Тип | Обязателен | Описание |
|---|---|---|---|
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

Lists all existing CAD parts in the engine scene. Units: mm|m. Common errors: INVALID. Next step: validate_mesh. Example: {}.

#### Входные параметры

| Параметр | Тип | Обязателен | Описание |
|---|---|---|---|
| `length_unit` | `string` | Нет |  |

#### Пример запроса

```json
{"name": "list_parts", "arguments": {}}
```

---

### 3. `delete_part`

Deletes a part from the scene, physics simula.... Units: mm|m. Common errors: INVALID. Next step: validate_mesh. Example: {}.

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
| `length_unit` | `string` | Нет |  |
| `params` | `object` | Да |  |
| `params.angle_deg` | `number` | Нет | deg |
| `params.bolt_hole_diameter` | `number` | Нет | mm |
| `params.bolt_holes_count` | `integer` | Нет | dimensionless |
| `params.bore_diameter` | `number` | Нет | mm |
| `params.bore_radius` | `number` | Нет | mm |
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
| `primitive_type` | `string` | Да |  |

#### Пример запроса

```json
{"name": "add_feature_primitive", "arguments": {}}
```

---

### 5. `cut_hole`

Cuts a cylindrical hole through or into a CAD.... Units: mm|m. Common errors: INVALID. Next step: validate_mesh. Example: {}.

#### Входные параметры

| Параметр | Тип | Обязателен | Описание |
|---|---|---|---|
| `depth` | `number` | Нет | mm |
| `diameter` | `number` | Нет | mm |
| `keyway_depth` | `number` | Нет | mm |
| `keyway_width` | `number` | Нет | mm |
| `length_unit` | `string` | Нет |  |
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

Edits parameters of an existing step in the p.... Units: mm|m. Common errors: INVALID. Next step: validate_mesh. Example: {}.

#### Входные параметры

| Параметр | Тип | Обязателен | Описание |
|---|---|---|---|
| `feature_id` | `string` | Да |  |
| `length_unit` | `string` | Нет |  |
| `params` | `object` | Да |  |
| `part_id` | `string` | Да |  |

#### Пример запроса

```json
{"name": "modify_feature", "arguments": {}}
```

---

### 7. `get_feature_tree`

Retrieves the full ordered parametric DAG his.... Units: mm|m. Common errors: INVALID. Next step: validate_mesh. Example: {}.

#### Входные параметры

| Параметр | Тип | Обязателен | Описание |
|---|---|---|---|
| `length_unit` | `string` | Нет |  |
| `part_id` | `string` | Да |  |

#### Пример запроса

```json
{"name": "get_feature_tree", "arguments": {}}
```

---

### 8. `cut_helical_groove`

Cuts one or more helical grooves (drill flute.... Units: mm|m. Common errors: INVALID. Next step: validate_mesh. Example: {}.

#### Входные параметры

| Параметр | Тип | Обязателен | Описание |
|---|---|---|---|
| `groove_radius` | `number` | Да | mm |
| `height` | `number` | Да | mm |
| `helix_radius` | `number` | Да | mm |
| `is_right_hand` | `boolean` | Нет |  |
| `length_unit` | `string` | Нет |  |
| `part_id` | `string` | Да |  |
| `pitch` | `number` | Да | deg |
| `profile_type` | `string` | Нет |  |
| `start_z` | `number` | Нет | mm |
| `starts` | `integer` | Нет | mm |

#### Пример запроса

```json
{"name": "cut_helical_groove", "arguments": {}}
```

---

### 9. `boolean_difference`

Subtracts the 3D geometry of 'tool_part_id' f.... Units: mm|m. Common errors: INVALID. Next step: validate_mesh. Example: {}.

#### Входные параметры

| Параметр | Тип | Обязателен | Описание |
|---|---|---|---|
| `keep_tool` | `boolean` | Нет |  |
| `length_unit` | `string` | Нет |  |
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
| `joint_id` | `string` | Нет |  |
| `joint_type` | `string` | Да |  |
| `length_unit` | `string` | Нет |  |
| `limits` | `array` | Нет | deg\|rad via limits_unit (or mm for prismatic) |
| `limits_unit` | `string` | Нет |  |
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

Activates velocity motor control with a maxim.... Units: mm|m. Common errors: INVALID. Next step: validate_mesh. Example: {}.

#### Входные параметры

| Параметр | Тип | Обязателен | Описание |
|---|---|---|---|
| `joint_id` | `string` | Да |  |
| `max_force` | `number` | Да | N*m |
| `target_velocity` | `number` | Да | rad/s |

#### Пример запроса

```json
{"name": "set_joint_motor", "arguments": {}}
```

---

### 12. `run_physics_simulation`

Steps the f64 DAE multi-body physics simulati.... Units: mm|m. Common errors: INVALID. Next step: validate_mesh. Example: {}.

#### Входные параметры

| Параметр | Тип | Обязателен | Описание |
|---|---|---|---|
| `duration_seconds` | `number` | Да | second |
| `gravity` | `array` | Нет | m/s |
| `step_size_ms` | `number` | Нет | Duration in milliseconds (ms) |

#### Пример запроса

```json
{"name": "run_physics_simulation", "arguments": {}}
```

---

### 13. `run_fea_analysis`

Generates a 3D tetrahedral mesh (TET4), solve.... Units: mm|m. Common errors: INVALID. Next step: validate_mesh. Example: {}.

#### Входные параметры

| Параметр | Тип | Обязателен | Описание |
|---|---|---|---|
| `accuracy_mode` | `string` | Нет |  |
| `convergence_study` | `boolean` | Нет |  |
| `element_order` | `integer` | Нет | dimensionless |
| `fea_case` | `string` | Нет |  |
| `fixed` | `array` | Нет |  |
| `fixed_faces` | `array` | Нет |  |
| `length_unit` | `string` | Нет |  |
| `levels` | `array` | Нет |  |
| `loads` | `array` | Нет |  |
| `max_seconds` | `number` | Нет | second |
| `mesh_density` | `string` | Нет |  |
| `part_id` | `string` | Нет |  |
| `part_ids` | `array` | Нет |  |
| `tied_contacts` | `array` | Нет |  |

#### Пример запроса

```json
{"name": "run_fea_analysis", "arguments": {}}
```

---

### 14. `get_fea_heatmap_image`

Renders an offscreen 3D view of the part colo.... Units: mm|m. Common errors: INVALID. Next step: validate_mesh. Example: {}.

#### Входные параметры

| Параметр | Тип | Обязателен | Описание |
|---|---|---|---|
| `camera_eye` | `array` | Нет | mm |
| `camera_orbit` | `object` | Нет |  |
| `camera_orbit.azimuth_deg` | `number` | Нет | deg |
| `camera_orbit.elevation_deg` | `number` | Нет | deg |
| `camera_orbit.zoom` | `number` | Нет | mm |
| `camera_preset` | `string` | Нет |  |
| `camera_target` | `array` | Нет | mm |
| `clip_plane` | `any` | Нет |  |
| `height` | `integer` | Нет | px |
| `layout` | `string` | Нет |  |
| `length_unit` | `string` | Нет |  |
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
| `camera_preset` | `string` | Нет |  |
| `camera_target` | `array` | Нет | mm |
| `clip_plane` | `any` | Нет |  |
| `debug_mode` | `string` | Нет |  |
| `height` | `integer` | Нет | px |
| `include_base64` | `boolean` | Нет |  |
| `layout` | `string` | Нет |  |
| `length_unit` | `string` | Нет |  |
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

Exports a CAD part's surface mesh to an STL f.... Units: mm|m. Common errors: INVALID. Next step: validate_mesh. Example: {}.

#### Входные параметры

| Параметр | Тип | Обязателен | Описание |
|---|---|---|---|
| `angular_tolerance_deg` | `number` | Нет | deg |
| `binary` | `boolean` | Нет |  |
| `chord_tolerance` | `number` | Нет | mm |
| `file_path` | `string` | Нет |  |
| `filepath` | `string` | Да |  |
| `length_unit` | `string` | Нет |  |
| `max_edge_length` | `number` | Нет | mm |
| `part_id` | `string` | Да |  |
| `quality` | `string` | Нет |  |
| `stl_unit` | `string` | Нет |  |

#### Пример запроса

```json
{"name": "export_stl", "arguments": {}}
```

---

### 17. `get_simulation_metrics_json`

Returns the comprehensive engineering metrics.... Units: mm|m. Common errors: INVALID. Next step: validate_mesh. Example: {}.

#### Входные параметры

| Параметр | Тип | Обязателен | Описание |
|---|---|---|---|
| `length_unit` | `string` | Нет |  |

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

Imports an external 3D STL file (ASCII or bin.... Units: mm|m. Common errors: INVALID. Next step: validate_mesh. Example: {}.

#### Входные параметры

| Параметр | Тип | Обязателен | Описание |
|---|---|---|---|
| `file_path` | `string` | Нет |  |
| `filepath` | `string` | Нет |  |
| `is_fixed` | `boolean` | Нет |  |
| `length_unit` | `string` | Нет |  |
| `material` | `string` | Нет |  |
| `name` | `string` | Нет |  |
| `part_id` | `string` | Нет |  |
| `stl_unit` | `string` | Нет |  |

#### Пример запроса

```json
{"name": "import_stl", "arguments": {}}
```

---

### 20. `tessellate_part`

Evaluates adaptive tessellation on a CAD part.... Units: mm|m. Common errors: INVALID. Next step: validate_mesh. Example: {}.

#### Входные параметры

| Параметр | Тип | Обязателен | Описание |
|---|---|---|---|
| `angular_tolerance_deg` | `number` | Нет | deg |
| `chord_tolerance` | `number` | Нет | mm |
| `length_unit` | `string` | Нет |  |
| `max_edge_length` | `number` | Нет | mm |
| `part_id` | `string` | Да |  |
| `quality` | `string` | Нет |  |

#### Пример запроса

```json
{"name": "tessellate_part", "arguments": {}}
```

---

### 21. `query_part_geometry`

Inspects detailed 3D geometry and topological.... Units: mm|m. Common errors: INVALID. Next step: validate_mesh. Example: {}.

#### Входные параметры

| Параметр | Тип | Обязателен | Описание |
|---|---|---|---|
| `face_selector` | `any` | Нет |  |
| `length_unit` | `string` | Нет |  |
| `part_id` | `string` | Да |  |
| `where` | `object` | Нет |  |

#### Пример запроса

```json
{"name": "query_part_geometry", "arguments": {}}
```

---

### 22. `boolean_union`

Performs a CSG boolean union combining the 3D.... Units: mm|m. Common errors: INVALID. Next step: validate_mesh. Example: {}.

#### Входные параметры

| Параметр | Тип | Обязателен | Описание |
|---|---|---|---|
| `keep_tool` | `boolean` | Нет |  |
| `length_unit` | `string` | Нет |  |
| `new_part_id` | `string` | Нет |  |
| `target_part_id` | `string` | Да |  |
| `tool_part_id` | `string` | Да |  |

#### Пример запроса

```json
{"name": "boolean_union", "arguments": {}}
```

---

### 23. `boolean_intersection`

Performs a CSG boolean intersection keeping o.... Units: mm|m. Common errors: INVALID. Next step: validate_mesh. Example: {}.

#### Входные параметры

| Параметр | Тип | Обязателен | Описание |
|---|---|---|---|
| `keep_tool` | `boolean` | Нет |  |
| `length_unit` | `string` | Нет |  |
| `new_part_id` | `string` | Нет |  |
| `target_part_id` | `string` | Да |  |
| `tool_part_id` | `string` | Да |  |

#### Пример запроса

```json
{"name": "boolean_intersection", "arguments": {}}
```

---

### 24. `transform_part`

Applies translation, Euler RPY rotation, dime.... Units: mm|m. Common errors: INVALID. Next step: validate_mesh. Example: {}.

#### Входные параметры

| Параметр | Тип | Обязателен | Описание |
|---|---|---|---|
| `align_face` | `object` | Нет |  |
| `align_face.face` | `any` | Нет |  |
| `align_face.target_point` | `array` | Нет | mm |
| `length_unit` | `string` | Нет |  |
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
| `failure_mode` | `string` | Нет |  |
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

Executes a sequence of MCP CAD operations ato.... Units: mm|m. Common errors: INVALID. Next step: validate_mesh. Example: {}.

#### Входные параметры

| Параметр | Тип | Обязателен | Описание |
|---|---|---|---|
| `operations` | `array` | Да |  |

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
| `length_unit` | `string` | Нет |  |
| `part_id` | `string` | Да |  |
| `strict_slivers` | `boolean` | Нет |  |

#### Пример запроса

```json
{"name": "validate_mesh", "arguments": {}}
```

---

### 28. `optimize_feature_tree`

Runs the Cost-Based CAD Query Optimizer (CBO).... Units: mm|m. Common errors: INVALID. Next step: validate_mesh. Example: {}.

#### Входные параметры

| Параметр | Тип | Обязателен | Описание |
|---|---|---|---|
| `apply` | `boolean` | Нет |  |
| `length_unit` | `string` | Нет |  |
| `part_id` | `string` | Да |  |

#### Пример запроса

```json
{"name": "optimize_feature_tree", "arguments": {}}
```

---

### 29. `set_units`

Sets the active linear length unit ('mm' or '.... Units: mm|m. Common errors: INVALID. Next step: validate_mesh. Example: {}.

#### Входные параметры

| Параметр | Тип | Обязателен | Описание |
|---|---|---|---|
| `length_unit` | `string` | Да |  |

#### Пример запроса

```json
{"name": "set_units", "arguments": {}}
```

---

### 30. `save_project`

Saves the complete CAD/CAE engine state (part.... Units: mm|m. Common errors: INVALID. Next step: validate_mesh. Example: {}.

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

Atomically loads a CAD/CAE project from a ver.... Units: mm|m. Common errors: INVALID. Next step: validate_mesh. Example: {}.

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

Declares engineering design requirements for .... Units: mm|m. Common errors: INVALID. Next step: validate_mesh. Example: {}.

#### Входные параметры

| Параметр | Тип | Обязателен | Описание |
|---|---|---|---|
| `auto_check` | `boolean` | Нет |  |
| `length_unit` | `string` | Нет |  |
| `part_id` | `string` | Нет |  |
| `requirements` | `array` | Да |  |
| `scope` | `string` | Нет |  |

#### Пример запроса

```json
{"name": "set_requirements", "arguments": {}}
```

---

### 33. `check_requirements`

Evaluates registered engineering requirements.... Units: mm|m. Common errors: INVALID. Next step: validate_mesh. Example: {}.

#### Входные параметры

| Параметр | Тип | Обязателен | Описание |
|---|---|---|---|
| `length_unit` | `string` | Нет |  |
| `part_id` | `string` | Нет |  |

#### Пример запроса

```json
{"name": "check_requirements", "arguments": {}}
```

---

### 34. `get_scene_summary`

Returns a compact text and JSON overview of t.... Units: mm|m. Common errors: INVALID. Next step: validate_mesh. Example: {}.

#### Входные параметры

| Параметр | Тип | Обязателен | Описание |
|---|---|---|---|
| `length_unit` | `string` | Нет |  |

#### Пример запроса

```json
{"name": "get_scene_summary", "arguments": {}}
```

---

### 35. `get_part_load_cases`

Extracts dynamic or quasi-static load cases a.... Units: mm|m. Common errors: INVALID. Next step: validate_mesh. Example: {}.

#### Входные параметры

| Параметр | Тип | Обязателен | Описание |
|---|---|---|---|
| `length_unit` | `string` | Нет |  |
| `part_id` | `string` | Да |  |
| `select` | `any` | Нет |  |

#### Пример запроса

```json
{"name": "get_part_load_cases", "arguments": {}}
```

---

### 36. `run_fea_from_simulation`

Runs 3D Finite Element Analysis (FEA) on a pa.... Units: mm|m. Common errors: INVALID. Next step: validate_mesh. Example: {}.

#### Входные параметры

| Параметр | Тип | Обязателен | Описание |
|---|---|---|---|
| `accuracy_mode` | `string` | Нет |  |
| `convergence_study` | `boolean` | Нет |  |
| `element_order` | `integer` | Нет | dimensionless |
| `fea_case` | `string` | Нет |  |
| `joint_faces` | `object` | Нет |  |
| `length_unit` | `string` | Нет |  |
| `levels` | `array` | Нет |  |
| `load_radius` | `number` | Нет | mm |
| `max_seconds` | `number` | Нет | second |
| `mesh_density` | `string` | Нет |  |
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
| `length_unit` | `string` | Нет |  |
| `manufacturing_method` | `string` | Нет |  |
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

Analyzes mechanism mobility, degrees of freed.... Units: mm|m. Common errors: INVALID. Next step: validate_mesh. Example: {}.

#### Входные параметры

| Параметр | Тип | Обязателен | Описание |
|---|---|---|---|
| `length_unit` | `string` | Нет |  |
| `part_ids` | `array` | Нет |  |
| `rank_tolerance` | `number` | Нет | dimensionless |

#### Пример запроса

```json
{"name": "analyze_mechanism", "arguments": {}}
```

---

### 39. `check_interference`

Performs static multi-body geometric interfer.... Units: mm|m. Common errors: INVALID. Next step: validate_mesh. Example: {}.

#### Входные параметры

| Параметр | Тип | Обязателен | Описание |
|---|---|---|---|
| `ignore_adjacent` | `boolean` | Нет |  |
| `length_unit` | `string` | Нет |  |
| `pairs` | `array` | Нет |  |
| `part_ids` | `array` | Нет |  |

#### Пример запроса

```json
{"name": "check_interference", "arguments": {}}
```

---

### 40. `sweep_joint`

Sweeps a 'revolute' or 'prismatic' joint acro.... Units: mm|m. Common errors: INVALID. Next step: validate_mesh. Example: {}.

#### Входные параметры

| Параметр | Тип | Обязателен | Описание |
|---|---|---|---|
| `angle_unit` | `string` | Нет |  |
| `from` | `number` | Да | deg |
| `ignore_adjacent` | `boolean` | Нет |  |
| `joint_id` | `string` | Да |  |
| `length_unit` | `string` | Нет |  |
| `steps` | `integer` | Да | dimensionless |
| `to` | `number` | Да | deg |

#### Пример запроса

```json
{"name": "sweep_joint", "arguments": {}}
```

---

### 41. `apply_recipe`

Applies a named parametric engineering recipe.... Units: mm|m. Common errors: INVALID. Next step: validate_mesh. Example: {}.

#### Входные параметры

| Параметр | Тип | Обязателен | Описание |
|---|---|---|---|
| `length_unit` | `string` | Нет |  |
| `params` | `object` | Нет |  |
| `params.active_coils` | `number` | Нет | dimensionless |
| `params.bolt_hole_diameter` | `number` | Нет | mm |
| `params.bolt_holes_count` | `integer` | Нет | dimensionless |
| `params.bore_diameter` | `number` | Нет | mm |
| `params.face_width` | `number` | Нет | mm |
| `params.flange_diameter` | `number` | Нет | mm |
| `params.flange_position` | `string` | Нет | enum: bottom, top, center |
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
| `params.length_unit` | `string` | Нет | enum: mm, m |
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
| `recipe` | `string` | Да |  |

#### Пример запроса

```json
{"name": "apply_recipe", "arguments": {}}
```

---

### 42. `bake_coupled_simulation`

Runs, monitors, or cancels a server-side coup.... Units: mm|m. Common errors: INVALID. Next step: validate_mesh. Example: {}.

#### Входные параметры

| Параметр | Тип | Обязателен | Описание |
|---|---|---|---|
| `accuracy_level` | `string` | Нет |  |
| `action` | `string` | Нет |  |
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
| `force_curve.type` | `string` | Нет | enum: constant, ramp, pulse, sine |
| `fracture_topology_mode` | `string` | Нет |  |
| `gravity` | `array` | Нет | m/s |
| `hht_alpha` | `number` | Нет | dimensionless |
| `initial_overlap_mode` | `string` | Нет |  |
| `initial_overlap_ramp_ms` | `number` | Нет | Duration in milliseconds (ms) |
| `initial_velocities` | `any` | Нет |  |
| `job_id` | `string` | Нет |  |
| `length_unit` | `string` | Нет |  |
| `linear_solver` | `string` | Нет |  |
| `loads` | `array` | Нет | AABB (min_x..max_z) or named CAD faces (e.g. cap_bottom, cap_top); tolerance in length_unit |
| `mass_matrix` | `string` | Нет |  |
| `max_frames` | `integer` | Нет | mm |
| `mesh_density` | `string` | Нет |  |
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

Queries a compact cached frame from an active.... Units: mm|m. Common errors: INVALID. Next step: validate_mesh. Example: {}.

#### Входные параметры

| Параметр | Тип | Обязателен | Описание |
|---|---|---|---|
| `frame_index` | `integer` | Нет | mm |
| `include_fragment_meshes` | `boolean` | Нет |  |
| `include_mesh_fields` | `boolean` | Нет |  |
| `length_unit` | `string` | Нет |  |
| `part_id` | `string` | Нет |  |
| `simulation_id` | `string` | Нет |  |
| `time_s` | `number` | Нет | second |

#### Пример запроса

```json
{"name": "query_simulation_frame", "arguments": {}}
```

---

### 44. `sculpt_stroke`

Applies an organic digital sculpting brush st.... Units: mm|m. Common errors: INVALID. Next step: validate_mesh. Example: {}.

#### Входные параметры

| Параметр | Тип | Обязателен | Описание |
|---|---|---|---|
| `auto_subdivide` | `boolean` | Нет |  |
| `brush` | `string` | Нет |  |
| `dyntopo_collapse_factor` | `number` | Нет | dimensionless |
| `dyntopo_constant_detail` | `number` | Нет | mm |
| `dyntopo_detail_ratio` | `number` | Нет | dimensionless |
| `dyntopo_enabled` | `boolean` | Нет |  |
| `dyntopo_mode` | `string` | Нет |  |
| `dyntopo_split_factor` | `number` | Нет | dimensionless |
| `falloff` | `string` | Нет |  |
| `invert` | `boolean` | Нет |  |
| `length_unit` | `string` | Нет |  |
| `masks` | `array` | Нет |  |
| `part_id` | `string` | Да |  |
| `points` | `array` | Нет |  |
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

Applies global watertight 1-to-4 edge-midpoin.... Units: mm|m. Common errors: INVALID. Next step: validate_mesh. Example: {}.

#### Входные параметры

| Параметр | Тип | Обязателен | Описание |
|---|---|---|---|
| `iterations` | `integer` | Нет | dimensionless |
| `length_unit` | `string` | Нет |  |
| `part_id` | `string` | Да |  |
| `smooth_factor` | `number` | Нет | dimensionless |

#### Пример запроса

```json
{"name": "subdivide_mesh", "arguments": {}}
```

---

### 46. `raycast_surface`

Queries exact 3D surface positions and normal.... Units: mm|m. Common errors: INVALID. Next step: validate_mesh. Example: {}.

#### Входные параметры

| Параметр | Тип | Обязателен | Описание |
|---|---|---|---|
| `all_hits` | `boolean` | Нет |  |
| `camera_orbit` | `object` | Нет |  |
| `camera_preset` | `string` | Нет |  |
| `closest_points` | `array` | Нет | mm |
| `direction` | `array` | Нет | mm |
| `height` | `integer` | Нет | mm |
| `length_unit` | `string` | Нет |  |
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

Watertight Surface-Nets Voxel Remesher that m.... Units: mm|m. Common errors: INVALID. Next step: validate_mesh. Example: {}.

#### Входные параметры

| Параметр | Тип | Обязателен | Описание |
|---|---|---|---|
| `length_unit` | `string` | Нет |  |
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

Deletes, suppresses, or unsuppresses a node i.... Units: mm|m. Common errors: INVALID. Next step: validate_mesh. Example: {}.

#### Входные параметры

| Параметр | Тип | Обязателен | Описание |
|---|---|---|---|
| `action` | `string` | Да |  |
| `feature_id` | `string` | Да |  |
| `length_unit` | `string` | Нет |  |
| `part_id` | `string` | Да |  |

#### Пример запроса

```json
{"name": "manage_feature", "arguments": {}}
```

---

### 49. `update_part`

Updates a part's name, engineering material (.... Units: mm|m. Common errors: INVALID. Next step: validate_mesh. Example: {}.

#### Входные параметры

| Параметр | Тип | Обязателен | Описание |
|---|---|---|---|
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

Deeply clones an existing part (DAG, material.... Units: mm|m. Common errors: INVALID. Next step: validate_mesh. Example: {}.

#### Входные параметры

| Параметр | Тип | Обязателен | Описание |
|---|---|---|---|
| `color` | `any` | Нет |  |
| `copy_requirements` | `boolean` | Нет |  |
| `is_fixed` | `boolean` | Нет |  |
| `length_unit` | `string` | Нет |  |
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

Deletes or modifies parameters (anchors, axes.... Units: mm|m. Common errors: INVALID. Next step: validate_mesh. Example: {}.

#### Входные параметры

| Параметр | Тип | Обязателен | Описание |
|---|---|---|---|
| `action` | `string` | Да |  |
| `joint_id` | `string` | Да |  |
| `length_unit` | `string` | Нет |  |
| `params` | `object` | Нет | Updated joint parameters for action='modify' (anchor_a, anchor_b, axis, axis_a, axis_b, limits, limits_unit, ratio, teeth_a, teeth_b) |

#### Пример запроса

```json
{"name": "manage_joint", "arguments": {}}
```

---

### 52. `reset_physics_state`

Resets physics body poses, velocities, solver.... Units: mm|m. Common errors: INVALID. Next step: validate_mesh. Example: {}.

#### Входные параметры

| Параметр | Тип | Обязателен | Описание |
|---|---|---|---|

#### Пример запроса

```json
{"name": "reset_physics_state", "arguments": {}}
```

---

### 53. `clear_scene`

Clears all parts, joints, FEA results, couple.... Units: mm|m. Common errors: INVALID. Next step: validate_mesh. Example: {}.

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

Extrudes a closed 2D polygon profile with opt.... Units: mm|m. Common errors: INVALID. Next step: validate_mesh. Example: {}.

#### Входные параметры

| Параметр | Тип | Обязателен | Описание |
|---|---|---|---|
| `centered` | `boolean` | Нет |  |
| `corner_fillet_radius` | `number` | Нет | mm |
| `depth` | `number` | Да | mm |
| `holes` | `array` | Нет |  |
| `length_unit` | `string` | Нет |  |
| `part_id` | `string` | Да |  |
| `plane` | `string` | Нет |  |
| `position` | `array` | Нет | mm |
| `profile` | `array` | Да | mm |
| `rotation_deg` | `array` | Нет | deg |

#### Пример запроса

```json
{"name": "extrude_sketch", "arguments": {}}
```

---

### 55. `linear_pattern`

Creates a 1D or 2D linear pattern of a featur.... Units: mm|m. Common errors: INVALID. Next step: validate_mesh. Example: {}.

#### Входные параметры

| Параметр | Тип | Обязателен | Описание |
|---|---|---|---|
| `count` | `integer` | Да | dimensionless |
| `count_2` | `integer` | Нет | dimensionless |
| `direction` | `array` | Да | mm |
| `direction_2` | `array` | Нет | mm |
| `feature_id` | `string` | Нет |  |
| `length_unit` | `string` | Нет |  |
| `part_id` | `string` | Да |  |
| `spacing` | `number` | Да | mm |
| `spacing_2` | `number` | Нет | mm |

#### Пример запроса

```json
{"name": "linear_pattern", "arguments": {}}
```

---

### 56. `circular_pattern`

Creates a circular array of a feature node or.... Units: mm|m. Common errors: INVALID. Next step: validate_mesh. Example: {}.

#### Входные параметры

| Параметр | Тип | Обязателен | Описание |
|---|---|---|---|
| `axis_direction` | `array` | Нет | mm |
| `axis_origin` | `array` | Нет | mm |
| `count` | `integer` | Да | dimensionless |
| `feature_id` | `string` | Нет |  |
| `length_unit` | `string` | Нет |  |
| `part_id` | `string` | Да |  |
| `total_angle_deg` | `number` | Нет | deg |

#### Пример запроса

```json
{"name": "circular_pattern", "arguments": {}}
```

---

### 57. `mirror_part`

Mirrors a part across a coordinate or custom .... Units: mm|m. Common errors: INVALID. Next step: validate_mesh. Example: {}.

#### Входные параметры

| Параметр | Тип | Обязателен | Описание |
|---|---|---|---|
| `keep_original` | `boolean` | Нет |  |
| `length_unit` | `string` | Нет |  |
| `new_part_id` | `string` | Нет |  |
| `part_id` | `string` | Да |  |
| `plane` | `any` | Да |  |

#### Пример запроса

```json
{"name": "mirror_part", "arguments": {}}
```

---

### 58. `mate_parts`

Aligns two assembly parts face-to-face ('coin.... Units: mm|m. Common errors: INVALID. Next step: validate_mesh. Example: {}.

#### Входные параметры

| Параметр | Тип | Обязателен | Описание |
|---|---|---|---|
| `axial_offset` | `number` | Нет | mm |
| `flush` | `boolean` | Нет |  |
| `length_unit` | `string` | Нет |  |
| `mate_type` | `string` | Нет |  |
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

### 59. `measure_distance`

Measures exact minimum surface distance, cent.... Units: mm|m. Common errors: INVALID. Next step: validate_mesh. Example: {}.

#### Входные параметры

| Параметр | Тип | Обязателен | Описание |
|---|---|---|---|
| `face_a` | `any` | Нет |  |
| `face_b` | `any` | Нет |  |
| `length_unit` | `string` | Нет |  |
| `part_a` | `string` | Да |  |
| `part_b` | `string` | Да |  |

#### Пример запроса

```json
{"name": "measure_distance", "arguments": {}}
```

---

### 60. `fillet_edges`

Fillets sharp convex or concave edges on a pa.... Units: mm|m. Common errors: INVALID. Next step: validate_mesh. Example: {}.

#### Входные параметры

| Параметр | Тип | Обязателен | Описание |
|---|---|---|---|
| `face_a` | `string` | Нет |  |
| `face_b` | `string` | Нет |  |
| `length_unit` | `string` | Нет |  |
| `part_id` | `string` | Да |  |
| `radius` | `number` | Да | mm |
| `segments` | `integer` | Нет | dimensionless |

#### Пример запроса

```json
{"name": "fillet_edges", "arguments": {}}
```

---

### 61. `chamfer_edges`

Chamfers sharp edges on a part (optionally fi.... Units: mm|m. Common errors: INVALID. Next step: validate_mesh. Example: {}.

#### Входные параметры

| Параметр | Тип | Обязателен | Описание |
|---|---|---|---|
| `distance` | `number` | Да | mm |
| `face_a` | `string` | Нет |  |
| `face_b` | `string` | Нет |  |
| `length_unit` | `string` | Нет |  |
| `part_id` | `string` | Да |  |

#### Пример запроса

```json
{"name": "chamfer_edges", "arguments": {}}
```

---

### 62. `shell_part`

Hollows out a solid part leaving uniform wall.... Units: mm|m. Common errors: INVALID. Next step: validate_mesh. Example: {}.

#### Входные параметры

| Параметр | Тип | Обязателен | Описание |
|---|---|---|---|
| `length_unit` | `string` | Нет |  |
| `open_faces` | `array` | Нет |  |
| `part_id` | `string` | Да |  |
| `wall_thickness` | `number` | Да | mm |

#### Пример запроса

```json
{"name": "shell_part", "arguments": {}}
```

---

### 63. `export_step`

Exports analytical B-Rep CAD part(s) as ISO 1.... Units: mm|m. Common errors: INVALID. Next step: validate_mesh. Example: {}.

#### Входные параметры

| Параметр | Тип | Обязателен | Описание |
|---|---|---|---|
| `filepath` | `string` | Да |  |
| `part_id` | `string` | Нет |  |
| `part_ids` | `array` | Нет |  |

#### Пример запроса

```json
{"name": "export_step", "arguments": {}}
```

---

### 64. `export_3mf`

Exports part(s) or full assembly as a 3MF con.... Units: mm|m. Common errors: INVALID. Next step: validate_mesh. Example: {}.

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

### 65. `export_glb`

Exports part(s) or full assembly as a binary .... Units: mm|m. Common errors: INVALID. Next step: validate_mesh. Example: {}.

#### Входные параметры

| Параметр | Тип | Обязателен | Описание |
|---|---|---|---|
| `filepath` | `string` | Да |  |
| `glb_unit` | `string` | Нет |  |
| `part_id` | `string` | Нет |  |
| `part_ids` | `array` | Нет |  |

#### Пример запроса

```json
{"name": "export_glb", "arguments": {}}
```

---


