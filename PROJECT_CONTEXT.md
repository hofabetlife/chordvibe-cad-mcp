# PROJECT_CONTEXT: MCP-CAD Engine

> **Единый источник правды для инженеров и ИИ-агентов.**  
> Актуальная архитектура, инварианты, контракты единиц/ошибок, принятые ADR и команды сборки/тестирования. Исторические отчёты фаз `P0`–`P5` находятся в [`CHANGELOG.md`](CHANGELOG.md) и [`docs/archive/`](docs/archive/README.md).

---

## 1. Стек, платформа и Cargo Workspace

**MCP-CAD Engine** — автономная 3D CAD/CAE-система на **Rust**, управляемая ИИ-агентами по **Model Context Protocol (MCP)** (`2024-11-05`, JSON-RPC 2.0) и через тонкий веб-клиент **Web Studio**.

$$\text{Requirements} \longrightarrow \text{Solid DAG} \longrightarrow \text{Mesh Audit} \longrightarrow \text{FEA \& } f64 \text{ DAE} \longrightarrow \text{WGPU Render / STL}$$

- **Платформа и тулчейн**: Windows 10/11 x64 и Linux x86_64; **Rust `1.91`** (Edition 2021, [`rust-toolchain.toml`](rust-toolchain.toml)); **TypeScript / React 19 / Vite 6 / Three.js** для Web Studio (порт `3000`).
- **Pure Rust (Zero C++)**: без C/C++ библиотек, OpenCASCADE, MSVC C++ SDK, CMake или Clang. Лицензия: `MIT OR Apache-2.0`.

| Крейт | Назначение | Ключевые зависимости |
|---|---|---|
| `crates/mcp-cad-core` | Примитивы, 2D-эскиз (`sketch.rs`), массивы (`pattern.rs`), CSG (`csg.rs`), `FeatureTree` DAG (`dag.rs`), CBO-оптимизатор, скульптинг (`sculpt.rs`, `sculpt_dyntopo.rs`), ремешинг/raycast/кривые (`remesh.rs`), топология, STL I/O | `nalgebra ^0.33`, `serde`, `serde_json`, `uuid`, `thiserror` |
| `crates/mcp-cad-physics` | Собственный `f64` Index-2 DAE / KKT Box-LCP решатель (`MultiBodySolver`), `TriMeshBvh`, коллизии с трением Кулона, кинематика и интерференция | `mcp-cad-core`, `nalgebra ^0.33`, `serde`, `thiserror` |
| `crates/mcp-cad-fea` | Сетка `TET10 + fe_snap` и `TET4`, статика и Co-Rotated $J_2$, контакт AL/Mortar, разрушение Бажанта, динамика `HHT-α` | `mcp-cad-core`, `nalgebra ^0.33`, `rayon ^1.10`, `serde`, `thiserror` |
| `crates/mcp-cad-viewer` | WGPU + Winit 3D-вьюпорт, оффскрин-рендер PNG/Base64 и Pure-Rust CPU-растеризатор (`software.rs`) | `mcp-cad-core`, `wgpu ^22.0`, `winit ^0.30`, `image ^0.25`, `bytemuck`, `base64`, `pollster` |
| `crates/mcp-cad-server` | Единый сервер (`stdio` / HTTP+SSE на `axum`), `EngineState`, 57 MCP-инструментов и REST/SSE API для Web Studio | Все 4 крейта, `tokio ^1.40`, `axum ^0.7`, `tower-http`, `clap ^4.5`, `parking_lot`, `tracing` |

Граф зависимостей: `mcp-cad-core` (базовый) ← `mcp-cad-physics`, `mcp-cad-fea`, `mcp-cad-viewer` ← `mcp-cad-server`.

### Расположение ключевых директорий

- `crates/` — Rust workspace (единственный источник вычислений).
- `src/` + [`server.ts`](server.ts) — тонкий клиент **Web Studio**.
- `docs/` — актуальная документация ([`AGENT_GUIDE.md`](docs/AGENT_GUIDE.md), [`MCP_API_REFERENCE.md`](docs/MCP_API_REFERENCE.md), [`ARCHITECTURE.md`](docs/ARCHITECTURE.md), [`DECISIONS.md`](docs/DECISIONS.md), [`UNITS.md`](docs/UNITS.md), [`FACE_NAMING_DESIGN.md`](docs/FACE_NAMING_DESIGN.md), [`FEA_ACCURACY.md`](docs/FEA_ACCURACY.md), [`PHYSICS_FEA_ACCURACY.md`](docs/PHYSICS_FEA_ACCURACY.md), [`OPTIMIZATION_AND_ROADMAP_STRATEGY.md`](docs/OPTIMIZATION_AND_ROADMAP_STRATEGY.md), [`adr/`](docs/adr/)).
- `docs/archive/` — архивные отчёты `P0`–`P5` и ранний аудит ([`docs/archive/README.md`](docs/archive/README.md)).
- `spikes/` (`manifold_rust`, `monstertruck_brep`, `fe_snap`), `examples/` (эталонные JSON-сборки), `scripts/` (`sync-skill.ps1`, `remove-web-studio.sh`).

---

## 2. Единый Rust-бэкенд и тонкий Web Studio (`ADR-001`..`ADR-003`)

Вся геометрия, CSG, скульптинг, физика, МКЭ и рендеринг выполняются **исключительно на Rust-сервере** (`mcp-cad-server`). Дублировавший вычисления TS-движок из `src/cad/` удалён; добавлять CAD/FEA/физические расчёты в TypeScript запрещено.

- **Режимы запуска [`crates/mcp-cad-server/src/main.rs`](crates/mcp-cad-server/src/main.rs)**:
  - `--mode stdio` (по умолчанию): JSON-RPC 2.0 по `stdin`/`stdout`; все логи `tracing` направляются строго в `stderr`.
  - `--mode sse` / `--port <PORT>` (по умолчанию `8080`): HTTP/SSE-сервер на `axum`.
  - `--gui`, `--standalone`, `--stl <PATH>`: нативное 3D-окно `winit` + `wgpu` с фоновым SSE-сервером.
- **Эндпоинты [`crates/mcp-cad-server/src/sse.rs`](crates/mcp-cad-server/src/sse.rs)**:
  - MCP: `GET /sse`, `POST /message`
  - Thin Studio: `GET /api/state`, `GET /api/events`, `GET /api/parts/:part_id/mesh`, `GET /api/parts/:part_id/fea-field`, `POST /api/physics/step`, `GET /api/physics/trajectory`, `POST /api/parts/import-stl-bytes`
  - Live Sync & Coupled Sim (`HHT-α`): `GET /api/live/scene`, `GET /api/live/part/:part_id`, `/api/coupled-sim/{events, bake, status, status/:job_id, cancel/:job_id, frames/:frame_index, frames/:sim_id/:frame_index, fragments, fragments/:sim_id}`.
- **Web Studio (`server.ts` + `src/`)**: Express + Vite на порту `3000` проксирует/поднимает Rust-сервер; клиент (`native_bridge.ts`, `rust_scene_sync.ts`, `live_sync_adapter.ts`, `CadViewport3D.tsx`, `orbit_camera.ts`, `useCadWorkspaceActions.ts`) получает бинарные меши, поля МКЭ и траектории от Rust и рендерит их в Three.js.
- **Оффскрин-рендеринг (`ADR-003`)**: `OffscreenRenderer` работает на `wgpu` (Vulkan/DX12/Lavapipe) с автоматическим fallback на Pure-Rust CPU-растеризатор (`software.rs`, принудительно `MCP_CAD_FORCE_CPU_RENDERER=1`).

---

## 3. Система координат (Z-up) и единицы (`[DECISION-UNITS-1]`)

### 3.1. Система координат и примитивы (`primitives.rs`, `sketch.rs`)

Принята **правая система координат Z-up** (ось вращения/высоты вдоль $+Z$). Примитивы строятся с центром в `[0,0,0]`. При задании `rotation_deg: [rx, ry, rz]` (Euler RPY в градусах) и `position: [px, py, pz]` геометрия **сначала поворачивается** вокруг `[0,0,0]`, **затем переносится** на `position`.

| `primitive_type` | Ключевые параметры | Ориентация / диапазон | Канонические грани |
|---|---|---|---|
| `box` | `width` ($X$), `height` ($Y$), `depth` ($Z$) | $[-w/2,w/2]\times[-h/2,h/2]\times[-d/2,d/2]$ | `top`/`bottom` ($\pm Z$), `right`/`left` ($\pm X$), `back`/`front` ($\pm Y$) |
| `cylinder` | `radius`, `height`, `segments?` | Ось $Z$, $Z \in [-h/2, +h/2]$ | `cap_top`, `cap_bottom`, `side` |
| `cone` | `radius_bottom`, `radius_top?`, `height`, `segments?` | Ось $Z$; `radius_bottom` на $Z=-h/2$, `radius_top` на $Z=+h/2$ | `cap_bottom`, `cap_top`, `side` |
| `sphere` | `radius`, `sectors?`, `stacks?` | Центр $[0,0,0]$, полюса по $\pm Z$ | `surface` (`sphere_surface`, `side`) |
| `polygon_prism` | `height`, `sides?` (`6`), `width_across_flats?`/`radius?`, `chamfer?` | Ось $Z$, $R=S/(2\cos(\pi/n))$, фаски 30° DIN 934 | `cap_top`, `cap_bottom`, `side_0..n-1`, `chamfer_*` |
| `spur_gear` | `module`, `teeth`, `face_width`, `pressure_angle_deg?`, `bore_*?`, `keyway_*?`, `hub_*?` | Ось $Z$, венец $[-b/2,b/2]$, ступица к $+Z$, шпонка $+X$ | Профиль DIN 867 / ISO 53, шпонка DIN 6885 |
| `revolve` | `profile: [[r,z],...]`, `inner_radius?`, `angle_deg?`, `segments?` | Вращение $(r,z)$ вокруг $Z$ (от $+X$ к $+Y$) | Поверхность вращения + торцы при `<360°` |
| `wheel_rim` | `rim_diameter`, `rim_width`, `pcd_diameter?`, `bolt_*?`, `spokes_count?`, `offset_et?` | Ось $Z$, центр в $[0,0,0]$ | Обод ISO/ETRTO, ЦО, разболтовка, спицы |
| `helix` / `coil_spring` | `helix_radius`, `wire_radius`, `pitch`, `height`, `starts?`, `is_right_hand?` | Винтовой стержень вдоль $Z$ | Водонепроницаемая 3D-спираль |
| `sculpt_clay_sphere` / `sculpt_bust_blank` / `curve_tube` (`hair_strand`) | `radius` / `scale`, `include_shoulders?` / `points` | Z-up (`+Z` макушка, `-Y` лицо) | Изотропная заготовка/прядь для скульптинга |

Инструмент `extrude_sketch` строит 2D-профиль `profile` с отверстиями `holes` и `corner_fillet_radius` на `"xy"|"xz"|"yz"` (грани `cap_top`, `cap_bottom`, `side_*`, `inner_wall_*`).

### 3.2. Контракт единиц измерения (`docs/UNITS.md`)

- **Граница MCP**: по умолчанию `EngineState::length_unit = "mm"` (переключение `set_units`, либо локально `"length_unit": "mm" | "m"` в любом вызове). Линейные величины в `mm`, площади в `mm²`, объёмы в `mm³` (дублируются СИ-поля `volume_m3`, `surface_area_m2`, `mass_kg`, `gravity_m_s2`).
- **Ядра (`core`, `physics`, `fea`)**: строгое **СИ** (`m`, `Pa`, `kg/m³`, `N`, `N·m`, `s`, `m/s²`).
- **Фиксированные единицы**: сила — `N`, момент — `N·m`, напряжение/давление — `MPa`, модуль Юнга — `GPa`, прогибы МКЭ — `mm`, масса — `kg`, углы CAD/пределы `revolute` — `deg` (или `rad` при `limits_unit: "rad"`), угловая скорость — `rad/s`.
- **STL на диске**: `export_stl` / `import_stl` по умолчанию используют **метры СИ (`m`)** (`stl_vertex_unit: "m"`). Мутации проверяют масштаб через `check_scale_sanity` (`warnings`).

---

## 4. Инварианты подсистем

### 4.1. `FeatureTree` DAG и CBO-оптимизатор (`dag.rs`, `query_optimizer.rs`)

- Первый активный узел примитива (`node_idx == 0`) создаёт тело; каждый следующий `add_feature_primitive` на том же `part_id` **автоматически объединяется** через `csg_union`. Отдельные тела создаются через `create_part`.
- `cut_hole` (`through: true` автоматически проецирует AABB, шпонка DIN 6885) маркирует стенку как `hole_wall:feat_k`; `cut_helical_groove` (`"circular"` / `"metric_60"`) при опущенном `start_z` привязывается к нижней грани (или локальной оси наклонённой заготовки). Поддерживаются `ExtrudeSketch`, `LinearPattern`, `CircularPattern`, `Mirror`, `Boolean*Mesh`, `Transform`, `ImportedMesh`, `SubdivideMesh`, `SculptStroke`.
- **CBO (`R1`–`R5`)** не переносит вырезы через барьерные узлы (`Transform`, аддитивные `Add*`, `BooleanUnionMesh`/`BooleanIntersectionMesh`) и принимает план только при `validate_mesh == PASS`, сохранении `genus` и $\Delta V / V \le 1\%$.

### 4.2. Именованные грани (`FaceInfo` / `FaceSelector`)

- `TriangleMesh` несёт `face_ids: Vec<u32>` и `faces: Vec<FaceInfo>` (`role`, `kind`, `centroid`, `sample_point` на реальном металле грани, `normal_or_axis`, `radius`, `area`).
- В `csg.rs` слияние в квады, флипы Делоне и сглаживание запрещены через границу разных `face_id`. В `mcp-cad-fea/src/boundary.rs` узлы сетки проецируются на выбранную CAD-грань с точностью главного вектора $< 10^{-9}$.

### 4.3. Ревизии, требования, транзакционность и шарниры

- `Part::revision: u64` растёт при изменении геометрии/материала; расхождение с `last_fea_revisions` переводит отчёт МКЭ и `min_safety_factor` в **`STALE`**. `tessellate_part`, `export_stl` и холостой `optimize_feature_tree` **не меняют** `revision`.
- `set_requirements` (`auto_check: true`) проверяет `bbox_max`, `bbox_min`, `mass_max`, `mesh_valid`, `min_safety_factor`, `no_interference`, `mechanism_dof` после каждой мутации.
- При ошибке в `batch_cad_operations` откатывается вся сцена включая `physics_world.clone()`; `modify_feature`, `manage_feature`, `tessellate_part`, `export_stl`, `apply_recipe` откатывают снимок детали.
- `PhysicsWorld::update_part_collider` обновляет коллайдер и `MassProperties::from_part` на существующем `BodyHandle`, сохраняя шарниры и моторы. Якоря `"ground"` / `"world"` зарезервированы.
- `save_project` / `load_project` (`schema_version = "1.0.0"`) хранят DAG процедурных деталей без мешей (кроме `ImportedMesh` / булевых снимков).

### 4.4. Физика (`mcp-cad-physics`, `ADR-004`) и МКЭ (`mcp-cad-fea`, `ADR-002`, `ADR-005`)

- **Физика**: Pure-Rust `f64` Index-2 DAE / KKT Box-LCP (`rapier3d` удалён), Lie–Poisson предиктор вращения, `TriMeshBvh` с трением Кулона, 5 шарниров (`Revolute`, `Prismatic`, `Spherical`, `Fixed`, `Gear`), прямое извлечение реакций Лагранжа $\boldsymbol{\lambda}$ в МКЭ, `analyze_mechanism` (Грюблер + SVD), `check_interference`, `sweep_joint` (+ `ClosedLoopSolver`).
- **МКЭ**: предполётный `validate_mesh` (`MESH_INVALID`); `TET4` и гранично-согласованный `TET10 + fe_snap` ($J_s \ge 0.06$), PCG, контроль 6 мод, `equilibrium_error_pct`, зона сингулярности, сходимость Ричардсона, схема **3-2-1** для нагрузок из симуляции; нелинейный `HHT-α` (`bake_coupled_simulation` / `query_simulation_frame`) с Co-Rotated $J_2$, AL/Mortar контактом, повреждаемостью Бажанта, `ElementErosion`/`FaceSplitting` и `SparseLdlt`/`IC(0)-PCG` (`rayon`). Подробности верификации — [`docs/FEA_ACCURACY.md`](docs/FEA_ACCURACY.md) и [`docs/PHYSICS_FEA_ACCURACY.md`](docs/PHYSICS_FEA_ACCURACY.md).

---

## 5. Контракт MCP API и ошибок (`65` инструментов)

Полные схемы приведены в [`docs/MCP_API_REFERENCE.md`](docs/MCP_API_REFERENCE.md). Зарегистрированные инструменты (`crates/mcp-cad-server/src/tools/mod.rs`):

- **Детали и сцена**: `create_part`, `list_parts`, `update_part`, `clone_part`, `delete_part`, `clear_scene`, `set_units`, `save_project`, `load_project`, `get_scene_summary`, `get_simulation_metrics_json`, `batch_cad_operations`, `apply_recipe`.
- **DAG, эскиз, массивы, отделка, скульптинг**: `add_feature_primitive`, `extrude_sketch`, `cut_hole`, `cut_helical_groove`, `modify_feature`, `manage_feature`, `get_feature_tree`, `linear_pattern`, `circular_pattern`, `mirror_part`, `fillet_edges`, `chamfer_edges`, `shell_part`, `transform_part`, `optimize_feature_tree`, `sculpt_stroke`, `subdivide_mesh`, `remesh_mesh`, `raycast_surface`.
- **CSG, топология, сборка и экспорт**: `boolean_union`, `boolean_difference`, `boolean_intersection`, `tessellate_part`, `query_part_geometry`, `validate_mesh`, `mate_parts`, `measure_distance`, `import_stl`, `export_stl`, `export_step`, `export_3mf`, `export_glb`.
- **Материалы и требования**: `define_material`, `set_requirements`, `check_requirements`, `check_gear_strength`.
- **Физика и МКЭ**: `create_joint`, `manage_joint`, `set_joint_motor`, `run_physics_simulation`, `reset_physics_state`, `get_part_load_cases`, `analyze_mechanism`, `check_interference`, `sweep_joint`, `run_fea_analysis`, `run_fea_from_simulation`, `get_fea_heatmap_image`, `bake_coupled_simulation`, `query_simulation_frame`.
- **Рендеринг**: `capture_viewport`, `open_preview_window`.

**Ошибки (`[DECISION-ERRORS]`)**: JSON-RPC `"error"` — только для ошибок протокола; ошибки инструментов возвращаются с **`result.isError = true`** и `ErrorEnvelope` (`code`, `message`, `param`, `hint`, `retryable`, `details`).

---

## 6. Принятые ADR и конвенции кодирования

- [`docs/adr/0001-geometry-kernel.md`](docs/adr/0001-geometry-kernel.md) *(Proposed)*: миграция CSG на `manifold-rust` (`spikes/manifold_rust`) + STEP через `monstertruck-step` (`spikes/monstertruck_brep`).
- [`docs/adr/0002-fe-mesher.md`](docs/adr/0002-fe-mesher.md) *(Accepted & Implemented)*: гранично-согласованный мешер `TET10 + fe_snap`.
- `ADR-001`..`ADR-005` ([`docs/DECISIONS.md`](docs/DECISIONS.md)): единый Rust-бэкенд и тонкий TS-клиент (`ADR-001`), сеть/безопасность порта 3000 (`ADR-002`), оффскрин-рендер с CPU-fallback (`ADR-003`), `f64` DAE/KKT физика без `rapier3d` (`ADR-004`), сопряжённый нелинейный МКЭ (`ADR-005`).

**Конвенции**: отсутствие паник (запрет неконтролируемых `.unwrap()`/`.expect()`, защита `safe_clamp` и `is_finite()`), чистота `stdout` в `--mode stdio` (логи только в `stderr`), запрет дублирования CAD/FEA/физических расчётов в TypeScript.

---

## 7. Команды сборки, тестов и синхронизации

```powershell
cargo build --workspace
cargo test --workspace --no-fail-fast
cargo clippy --workspace --all-targets -- -D warnings

npm run lint
npm run build
npm test

powershell -ExecutionPolicy Bypass -File scripts/sync-skill.ps1
```

Headless Linux/CI (см. [`.github/workflows/ci.yml`](.github/workflows/ci.yml)): `WGPU_BACKEND=vulkan`, `LIBGL_ALWAYS_SOFTWARE=1`, `MCP_CAD_DISABLE_GUI_SPAWN=1`.

---

## 8. История изменений и архивы

- Журнал изменений по задачам: [`CHANGELOG.md`](CHANGELOG.md)
- Бэклог и дорожная карта: [`TASKS.md`](TASKS.md), [`docs/OPTIMIZATION_AND_ROADMAP_STRATEGY.md`](docs/OPTIMIZATION_AND_ROADMAP_STRATEGY.md)
- Архив отчётов `P0`–`P5` и раннего аудита: [`docs/archive/README.md`](docs/archive/README.md)
