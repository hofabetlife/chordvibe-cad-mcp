# MCP-CAD: План работ и реестр задач (Backlog)

> **Единый источник правды по архитектуре и принятым решениям:** Все фундаментальные архитектурные решения, таблицы систем координат примитивов, семантика Solid DAG и контракты 43 инструментов MCP перенесены и подробно описаны в **[`PROJECT_CONTEXT.md`](PROJECT_CONTEXT.md)** (разделы 4, 5 и 8).  
> **Пошаговые отчёты о выполненных задачах (`P0-T1..T12`, `P1-T1..T4`, `P2-T1..T40`, `P3-T1..T24`, `P4-T0..T10`, `P5-T1..T67`):** хранятся в [`docs/agent_tasks/`](docs/agent_tasks/) и сведены в [Разделе 3](#3-архивный-реестр-выполненных-задач-completed-tasks-p0p5).  
> **Текущий статус верификации (03.12.2026):**  
> - **Последняя выполненная задача — `P5-T67`** (вынос общего helper `cloneDagNodeParams` в `src/cad/dag_inspector.ts`, замена `JSON.parse(JSON.stringify(...))` в `cloneDag` в `src/cad/query_optimizer.ts` и дедупликация в `src/cad/mcp_dispatcher.ts` с сохранением `Float32Array`/`Uint32Array` в `params.mesh` и `params.tool_mesh`, плюс тесты в `src/cad/__tests__/dag_inspector.test.ts` и `src/cad/cad_engine.test.ts`):  
>   - `npx --yes tsx --test src/cad/__tests__/dag_inspector.test.ts`: **7/7 PASS** (`0 failed`); `npx --yes tsx --test --test-name-pattern="verifies P5-T67|verifies P5-T41|verifies P5-T54|verifies P5-T66" src/cad/cad_engine.test.ts`: **4/4 PASS** (`0 failed`); `npm run build` (`vite build`): **PASS** (`0` ошибок); `npm run lint` (`tsc --noEmit`): **0** ошибок в изменённых файлах;  
>   - Rust-слой (актуален по `P5-T64`): `cargo test -p mcp-cad-server --lib --no-fail-fast`: **95/95 PASS**, `mcp_contract_tests`: **69/69 PASS** (`cargo clippy`: `0` новых предупреждений; сохраняются 2 предсуществующих в `cad.rs` — `P5-T107`, и 1 в `sculpt_dyntopo.rs:1219` — `P5-T109`); `mcp-cad-core`: **146/146 PASS** (`P5-T63`); `mcp-cad-fea`: **78/78** (`--lib` **35/35**, `dynamic_hht_tests` **11/11**, `local_fracture_tests` **10/10**, `fea_tests` **14/14**, `deformable_contact_tests` **5/5**, `nonlinear_elastoplastic_tests` **4/4**, `phase5_verification_suite` **6/6**, `fea_benchmarks` **3/3**), `mcp-cad-physics`: **47/47**, `mcp-cad-viewer`: **14/14**;  
>   - Общий прогон `npm test`: **169/173 PASS** (4 предсуществующих падения счётчиков инструментов/воркбенчей после добавления скульптинга в `cad_engine.test.ts` — заведены как `P5-T105`; `2` ошибки `tsc --noEmit` в `src/cad/__tests__/rust_scene_sync.test.ts:1239,1302` — заведены как `P5-T106`).

---

## 1. Актуальный бэклог задач (Active Backlog)

### Сводная таблица открытых задач

| ID | Фаза | Задача | Зависит от | Размер | Компонент | Статус |
|---|---|---|---|---|---|---|
| **P5-T62** | P5 Contract Hygiene | Строгая валидация типов и диапазонов параметров в Rust `check_gear_strength` (`torque`, `allowable_bending_stress_mpa`, `allowable_contact_stress_mpa`, `mating_teeth`, `pressure_angle_deg`, `manufacturing_method`, нечисловые переопределения в `cad.rs` и маршрутизация `pressure_angle_deg` в `error.rs`) | P5-T25 | S | `mcp-cad-server` | ✅ DONE |
| **P5-T63** | P5 Core / Server | Пропуск отключённых узлов (`!node.enabled`) при чтении `AddSpurGear` в `check_gear_strength` (`cad.rs:4311-4329`) и динамический текст допущения $K_v$ в `GearStrengthReport::assumptions` (`gear_strength.rs:412-446`) | P5-T25 | S | `mcp-cad-core`, `mcp-cad-server` | ✅ DONE |
| **P5-T64** | P5 Contract Hygiene | Ранняя строгая валидация пустых/пробельных и невалидных по типу `filepath`/`name`/`part_id`/`material`/`is_fixed` до файлового I/O в Rust `import_stl` (`cad.rs`) и булева типа `is_fixed` в `create_part` (`cad.rs`) | P5-T26 | S | `mcp-cad-server` | ✅ DONE |
| **P5-T65** | P5 Live Sync | Обновление изменённых свойств существующих пользовательских материалов при Live Sync (`src/cad/live_sync_adapter.ts`, `src/App.tsx`) | P5-T38 | S | `src/cad/`, `src/App.tsx` | ✅ DONE |
| **P5-T66** | P5 Web UI / Docs | Динамическая интерполяция `${RUST_MCP_TOOLS_COUNT} Rust / ${TS_MCP_TOOLS_COUNT} TS` в `ENGINEERING_WORKBENCHES[optimizer].subtitle` (`src/cad/workbenches.ts`) и усиление проверки в `BUG-021` (`src/cad/cad_engine.test.ts:1222`) | P5-T42 | S | `src/cad/` | ✅ DONE |
| **P5-T67** | P5 TS Core | Сохранение бинарных `TypedArray`-буферов (`params.mesh`, `params.tool_mesh`) в `cloneDag` (`src/cad/query_optimizer.ts`) через общий `cloneDagNodeParams` (`src/cad/dag_inspector.ts`) | P5-T42 | S | `src/cad/` | ✅ DONE |
| **P5-T68** | P5 Web UI | Обработка отсутствующих файлов `/qa/artifacts/*.png` (`onError`-фолбэк вместо битой иконки `<img>`) в карточке «Эталонные рендеры Windows WGPU» (`src/components/CadRightSidebar.tsx:1122`) | P5-T42 | S | `src/components/` | 📋 TODO |
| **P5-T69** | P5 Live Sync | Проброс второй оси `axis_b` зубчатого шарнира (`CadJointType::Gear`) в `LiveSceneJoint` (`crates/mcp-cad-server/src/live_sync.rs:118-137, 722-727`) и `src/cad/live_sync_adapter.ts:77-89, 306` (`axisB`) | P5-T44 | S | `mcp-cad-server`, `src/cad/` | 📋 TODO |
| **P5-T70** | P5 TS Kinematics | Учёт фактических осей `joint.axis` и `joint.axisB` зубчатых шарниров (`joint.type === 'gear'`) в `stepKinematicsAssembly` (`src/cad/kinematics.ts:116-134`) вместо зашитой оси `Z` | P5-T44 | S | `src/cad/` | 📋 TODO |
| **P5-T71** | P5 Rust Scene Sync | Корректный порядок создания и обработка отсутствующих/статических `tool_part_id` для булевых узлов `boolean_union` / `boolean_difference` / `boolean_intersection` в `buildRustSceneSyncPlan` (`src/cad/rust_scene_sync.ts:457-470, 560-588`) | P5-T45 | S | `src/cad/` | 📋 TODO |
| **P5-T72** | P5 TS Tests / CI | Подключение пропущенных сьютов `src/cad/__tests__/coupled_sim_stream.test.ts` и `src/cad/__tests__/press_simulation.test.ts` в скрипт `"test"` в `package.json:12` (CI) | P5-T45 | S | `package.json` | ✅ DONE |
| **P5-T73** | P5 TS Kinematics | Обнуление `linearVelocities` на упорах `joint.limits` и валидация конечности `joint.limits` / нулевого хода `[c, c]` для призматических шарниров в `stepKinematicsAssembly` (`src/cad/kinematics.ts:119-144`) | P5-T46 | S | `src/cad/` | 📋 TODO |
| **P5-T74** | P5 TS Press | Устранение эвристики `v > 0.5 ? v * 1e-3 : v` в `extractHelixParams` / `buildHelixKinematicsData` (`src/cad/press_simulation.ts:280, 865`) и ограничение `totalStrokeTarget <= jointSpan` при `jointSpan < initialGapM` (`press_simulation.ts:1901`) | P5-T47 | S | `src/cad/` | 📋 TODO |
| **P5-T75** | P5 Contract / Rust | Обработка `Value::Null` для `ratio`/`teeth_a`/`teeth_b` и отложенная регистрация тел в `state.physics_world` до полной валидации аргументов в Rust `create_joint` (`crates/mcp-cad-server/src/tools/physics.rs:163-178, 294-331`) | P5-T43 | S | `mcp-cad-server` | 📋 TODO |
| **P5-T76** | P5 TS Dispatcher | Строгая валидация типов элементов `limits` (`typeof === 'number'`), строкового типа `length_unit` и ненулевой оси `axis` (`||axis|| >= 1e-7`) для `revolute`/`prismatic` в TS `create_joint` (`src/cad/mcp_dispatcher.ts`) | P5-T48 | S | `src/cad/` | 📋 TODO |
| **P5-T77** | P5 Web UI | Запрет самосоединения (`partA === partB`) и бесколлизионная генерация `joint.id` в UI-форме создания шарнира `handleCreateJointSubmit` (`src/components/CadLeftSidebar.tsx:117-142, 740-769`) | P5-T48 | S | `src/components/` | 📋 TODO |
| **P5-T78** | P5 Rust Scene Sync | Поворот локальных осей шарниров (`joint.axis`, `joint.axisB`) в запечённую мировую СК деталей с ненулевым `part.rotation` в `buildRustSceneSyncPlan` (`src/cad/rust_scene_sync.ts:839-849`) | P5-T49 | S | `src/cad/` | 📋 TODO |
| **P5-T79** | P5 Rust Scene Sync | Исключение принудительной перезаписи моторов (`set_joint_motor`) для пассивных межзвенных и вторичных шарниров в `buildRustSceneSyncPlan` (`src/cad/rust_scene_sync.ts:866-909`) | P5-T49 | S | `src/cad/` | 📋 TODO |
| **P5-T80** | P5 TS Dispatcher | Проброс `is_fixed`, отклонение дублирующего `part_id` (и бесколлизионный авто-ID) в TS `create_part` / `import_stl` и строгая валидация явного пустого/нестрокового `file_path`/`filepath` в TS `import_stl` (`src/cad/mcp_dispatcher.ts`) | P5-T50 | S | `src/cad/` | 📋 TODO |
| **P5-T81** | P5 TS Dispatcher | Строгая валидация `new_part_id`/`result_id` (отклонение пустых/нестроковых и зарезервированных `"ground"`/`"world"`) в TS `boolean_*` и очистка `selectedPartId` при удалении последней детали в `delete_part` (`src/cad/mcp_dispatcher.ts`) | P5-T50 | S | `src/cad/` | 📋 TODO |
| **P5-T82** | P5 Docs | Устранение битых относительных ссылок в `docs/FACE_NAMING_DESIGN.md:6, 284` (`../agent_prompts/P1_kernel_migration.md`) и `docs/MIGRATION_TS_TO_RUST.md:5` (`../fix/P1_architecture.md`) и включение этих файлов в тест `P5-T52` | P5-T52 | S | Docs, `src/cad/` | 📋 TODO |
| **P5-T83** | P5 Docs | Актуализация устаревшего описания FEA (`README.md:66-70, 373`: нелинейный `TET10`/`HHT-α` вместо только линейного `TET4`), статуса `clippy` (`README.md:328`) и команды прогона всех 12 TS-сьютов (`README.md:346`) | P5-T52 | S | `README.md` | 📋 TODO |
| **P5-T84** | P5 Contract / Rust | Маршрутизация префиксов `SIMULATION_NOT_FOUND` и `JOB_NOT_FOUND` в структурированные коды `ErrorBody` (`SIMULATION_NOT_FOUND`, `JOB_NOT_FOUND`) в `crates/mcp-cad-server/src/error.rs` | P5-T51 | S | `mcp-cad-server` | 📋 TODO |
| **P5-T85** | P5 Contract / Rust | Строгая валидация JSON-типов оставшихся нечисловых опциональных параметров (`action`, `accuracy_level`, `mass_matrix`, `linear_solver`, `mesh_density`, булевых флагов, массивов/объектов и строковых ID) в `crates/mcp-cad-server/src/tools/coupled_sim.rs` | P5-T51 | S | `mcp-cad-server` | 📋 TODO |
| **P5-T86** | P5 Runtime / Bridge | Синхронизация порта Rust MCP-сервера по умолчанию в `server.ts:18` (`8081` → `8080`) со всем остальным проектом (`main.rs`, `Dockerfile`, `native_bridge.ts`, документация) | — | S | `server.ts` | ✅ DONE |
| **P5-T87** | P5 Web UI / Server | Удаление статических пресетов `raw_stl_*` (`/output/*.stl`) из режима «Просмотр» и защита `server.ts` от отдачи `index.html` (`200 OK`) вместо `404` для отсутствующих `/output/*` и `/qa/artifacts/*` | P5-T68 | S | `server.ts`, `src/App.tsx`, `src/cad/` | ✅ DONE |
| **P5-T88** | P5 Security / Server | Удаление неиспользуемых эндпоинтов `server.ts` (`/api/git/*`, `/api/rust/test`), привязка `127.0.0.1` по умолчанию на локальной машине и очистка временных STL в `GET /api/stl/:partId` | — | M | `server.ts` | ✅ DONE |
| **P5-T89** | P5 Security / Rust | Ограничение файловых путей рабочей директорией (sandbox) в `export_stl`, `save_project`, `load_project`, `import_stl` и верхний лимит разрешения `width`/`height` (`4096`) в `capture_viewport`/`render_fea_heatmap` | P5-T64 | M | `mcp-cad-server`, `src/cad/` | ✅ DONE |
| **P5-T90** | P5 Security / Rust | Замена `CorsLayer::permissive()` на явный белый список локальных Origin (`localhost`/`127.0.0.1` + `MCP_CAD_ALLOWED_ORIGINS`) в HTTP/SSE сервере `crates/mcp-cad-server/src/sse.rs` | — | S | `mcp-cad-server` | ✅ DONE |
| **P5-T91** | P5 Web UI / UX | Адаптивная вёрстка Web Studio для экранов `< 1024px`: автоскрытие сайдбаров в overlay/drawer, видимые кнопки переключения панелей (`CadTitleBar.tsx:230`) и устранение наложений в шапке | — | M | `src/components/`, `src/App.tsx` | ⏸️ DEFERRED (Desktop-first) |
| **P5-T92** | P5 Web UI / UX | Унификация единиц измерения в инспекторе дерева операций DAG (`CadLeftSidebar.tsx:308-389`): перевод отображения/ввода линейных параметров в `мм` с явными суффиксами единиц (подтверждено: вариант `мм`) | — | S | `src/components/` | ✅ DONE |
| **P5-T93** | P5 Web UI / Perf | Устранение начальной вспышки неверного пресета (`spur_gear` / 0 деталей → `v8_piston` в `src/App.tsx:202, 1923`) и дедупликация/отмена дублирующихся стартовых запросов (`/api/rust/status`, `/api/live-sync/*`) | — | S | `src/App.tsx` | ✅ DONE |
| **P5-T94** | P5 TS Tests / CI | Подключение оставшихся пропущенных TS-сьютов `orbit_camera.test.ts` и `ui_formatters.test.ts` (в дополнение к `P5-T72`, итого 15 сьютов с `server_security.test.ts`) в `package.json` `"test"` и CI | P5-T72 | S | `package.json`, `README.md` | ✅ DONE |
| **P5-T95** | P5 Metadata / Docs | Очистка устаревших ссылок на удалённый `Rapier3D` и `lang="en"` в `index.html` и `metadata.json`, обновление описания МКЭ в `workbenches.ts:27` и `PRD.md`, дополнение `.env.example` | P5-T83 | S | `index.html`, `metadata.json`, `PRD.md`, `.env.example`, `src/cad/` | ✅ DONE |
| **P5-T96** | P5 Web UI / L10n | Исправление русской локализации UI: опечатка «Кирсча» → «Кирша» (`workbenches.ts`, `CadRibbonToolbar.tsx`, `CadRightSidebar.tsx`), склонение числительных в CBO-оптимизаторе (`pluralizeRu`) и локаль `ru-RU` в `CadStatusBar.tsx` | — | S | `src/components/`, `src/cad/` | ✅ DONE |
| **P5-T97** | P5 Architecture | Поэтапная декомпозиция монолитного `src/App.tsx` (4 093 строки) на модульные хуки (`useLiveSync`, `useDestructionSim`, `useScenePresets`, `useStudioHotkeys`) и компоненты режимов (`PreviewWindowView`, `StudioIdeView`) | — | L | `src/App.tsx`, `src/` | 📋 TODO |
| **P5-T98** | P5 Web UI / STL | Бесколлизионная генерация `part.id` при повторной загрузке локального STL с тем же именем файла в `handleImportStlFile` (`src/App.tsx`, `src/cad/native_bridge.ts`) | P5-T53 | S | `src/App.tsx`, `src/cad/` | 📋 TODO |
| **P5-T99** | P5 Live Sync | Защита от двойной трансформации Live-Sync деталей с `dag = [stl_import, transform]` без `params.mesh` при смене материала или качества (`src/App.tsx:1575`, `src/cad/primitives.ts`) | P5-T53 | S | `src/App.tsx`, `src/cad/` | 📋 TODO |
| **P5-T100** | P5 TS Core | Автоматическое булево объединение (`csgUnionMesh`) последовательных аддитивных примитивов (`node_idx >= 1`) в TS `evaluateFeatureTree` (`src/cad/primitives.ts`) в паритете с Rust `FeatureTree` | P5-T54 | S | `src/cad/` | 📋 TODO |
| **P5-T101** | P5 TS Core | Сброс `basePrimitiveNode = null` после `case 'transform'` в `evaluateFeatureTree` (`src/cad/primitives.ts`) для сохранения трансформации при последующем `cut_hole`/`cut_helical_groove` | P5-T54 | S | `src/cad/` | 📋 TODO |
| **P5-T102** | P5 High-Accuracy FEM | Unit- и интеграционные тесты для `DeformedSurfaceMesh::closest_point_signed_self_contact` (`SelfContactSearchParams`, `contact.rs:1135`) и ветки самоконтакта `DeformablePair` (`body_a == body_b`) в `solve_dynamic_hht_coupled` (`dynamics.rs`) | P5-T55 | S | `mcp-cad-fea` | 📋 TODO |
| **P5-T103** | P5 High-Accuracy FEM | Изопараметрическое интегрирование объёма и HRZ-согласованные узловые веса `vol_weights` для `TET10` в `build_simulation_boundary_conditions` (`crates/mcp-cad-fea/src/boundary.rs:3690-3703`) | P5-T56 | S | `mcp-cad-fea` | 📋 TODO |
| **P5-T104** | P5 Contract / Sim | Проброс опций `fracture_topology_mode` (`"element_erosion" \| "face_splitting"`), `face_split_normal_alignment`, `crack_max_penetration_tol`, `crack_self_contact_friction` и телеметрии `total_split_faces` / `split_face_count` / `max_crack_self_penetration_m` / `crack_self_contact_force_n` в `bake_coupled_simulation` и `query_simulation_frame` (`coupled_sim.rs`, `mod.rs`, `docs/MCP_API_REFERENCE.md`) | P5-T57 | S | `mcp-cad-server`, Docs | 📋 TODO |
| **P5-T105** | P5 TS Tests / Docs | Синхронизация контрактных тестов (`src/cad/cad_engine.test.ts:509,537,1102,3209`), `docs/MCP_API_REFERENCE.md`, `src/cad/workbenches.ts` и `README.md` с добавленным разделом `'sculpting'` (5 разделов) и 2 инструментами скульптинга (`sculpt_stroke`, `subdivide_mesh` — `45 Rust / 33 TS`) | P5-T52 | S | `src/cad/`, Docs | 📋 TODO |
| **P5-T106** | P5 TS Tests / Lint | Исправление ошибок типов TypeScript (`tsc --noEmit`) в тесте скульптинга `src/cad/__tests__/rust_scene_sync.test.ts:1239,1302` (`MeshGeometryData` и `DestructionSimConfig`) | — | S | `src/cad/__tests__/` | 📋 TODO |
| **P5-T107** | P5 Rust Hygiene | Устранение 2 предсуществующих предупреждений `clippy` в коде скульптинга `crates/mcp-cad-server/src/tools/cad.rs:4708,7740` (`clippy::manual_range_contains` и `clippy::unnecessary_mut_passed`) | — | S | `mcp-cad-server` | 📋 TODO |
| **P5-T108** | P5 TS Materials / Dispatcher | Строгая проверка JSON-типов ненулевых опциональных параметров Фазы 5 (`ultimate_strength_*`, `hardening_modulus_pa`, `fracture_strain`, `fracture_energy_j_m2`, `friction_coeff`) и строкового типа `name` в TS `normalizeMaterialSpec` / `define_material` (`src/cad/materials.ts`, `src/cad/mcp_dispatcher.ts`) в паритете с Rust `P5-T60` | P5-T59, P5-T60 | S | `src/cad/` | 📋 TODO |
| **P5-T109** | P5 Rust Hygiene | Устранение предсуществующего предупреждения `clippy::needless_range_loop` в `crates/mcp-cad-core/src/sculpt_dyntopo.rs:1219` (`export_compact_buffers`) | — | S | `mcp-cad-core` | 📋 TODO |
| **P5-T110** | P5 Contract Hygiene | Строгая валидация типов и диапазона `pressure_angle_deg` в `(0.0, 90.0)` для `spur_gear` в Rust `add_feature_primitive` и `modify_feature` (`crates/mcp-cad-server/src/tools/cad.rs`) | P5-T62 | S | `mcp-cad-server` | 📋 TODO |
| **P5-T111** | P5 Contract Hygiene | Ранняя строгая валидация `filepath`/`file_path`, `binary`, `quality`, `chord_tolerance`, `angular_tolerance_deg`, `max_edge_length` до тесселяции в Rust `export_stl` (`cad.rs`) и удаление неиспользуемого `tools/export.rs` | P5-T64 | S | `mcp-cad-server` | 📋 TODO |
| **P5-T112** | P5 TS Core | Защита узлов `boolean_difference` с реальным `params.tool_mesh` от безусловного удаления в `R3` при наличии `cut_hole` и расчёт реального AABB для `stl_import`/`cone`/`revolve`/`spur_gear` в `getBaseBoundingHalfExtents` (`src/cad/query_optimizer.ts:310-337, 659-665`) | P5-T67 | S | `src/cad/` | 📋 TODO |
| **P5-T113** | P5 TS Core | Сравнение `meshAfter.isWatertight` с `meshBefore.isWatertight` (вместо требования `meshAfter.isWatertight === true` при негерметичной исходной BSP-сетке) в `optimizeCadFeatureTree` (`src/cad/query_optimizer.ts:924-927`) | P5-T67 | S | `src/cad/` | 📋 TODO |
| **P6-T1** | P6 Single Engine | Расширение HTTP/Binary/SSE API в `crates/mcp-cad-server` (`GET /api/state`, `GET /api/events`, `GET /api/parts/:id/mesh`, `GET /api/parts/:id/fea-field`, `POST /api/physics/step`, `GET /api/physics/trajectory`, `POST /api/parts/import-stl-bytes`) и проксирование в `server.ts` | P5-T90 | M | `mcp-cad-server`, `server.ts` | 📋 TODO |
| **P6-T2** | P6 Single Engine | Перевод моделирования, DAG, CSG, параметрических пресетов и STL I/O в Web Studio на Rust API (отказ от `src/cad/primitives.ts` и `src/cad/csg_bsp.ts`) | P6-T1 | M | `src/App.tsx`, `src/cad/`, `src/components/` | 📋 TODO |
| **P6-T3** | P6 Single Engine | Перевод линейного/нелинейного МКЭ и тепловой карты напряжений во вьюпорте на Rust API (`run_fea_analysis` + `/api/parts/:id/fea-field`, отказ от `src/cad/fea_solver.ts`) | P6-T1 | M | `src/App.tsx`, `src/cad/`, `src/components/` | 📋 TODO |
| **P6-T4** | P6 Single Engine | Перевод интерактивной кинематики, анализа механизмов и проверки интерференции в Web Studio на Rust `f64` DAE-решатель (отказ от `src/cad/kinematics.ts`) | P6-T1 | M | `src/App.tsx`, `src/cad/` | 📋 TODO |
| **P6-T5** | P6 Single Engine | Перевод CBO Query Optimizer (`CadQueryOptimizerPanel`) и MCP Tool Runner (`CadRightSidebar`) на Rust MCP (43 инструмента, отказ от `src/cad/query_optimizer.ts` и `src/cad/mcp_dispatcher.ts`) | P6-T1 | M | `src/App.tsx`, `src/components/`, `src/cad/` | 📋 TODO |
| **P6-T6** | P6 Single Engine | Полный перевод симуляции разрушения и пресса на Rust Coupled `HHT-α` (`/api/coupled-sim/*`) с выносом чистых UI-утилит и отказом от TS-солверов `destruction_engine.ts` / `press_simulation.ts` | P6-T2 | M | `src/App.tsx`, `src/cad/`, `src/components/` | 📋 TODO |
| **P6-T7** | P6 Single Engine | Унификация каталога материалов (физика из Rust `MaterialRegistry`, в TS только PBR-палитра) и перевод `bench/run_benchmark.ts` на Rust MCP | P6-T1, P6-T5 | S | `src/cad/materials.ts`, `bench/` | 📋 TODO |
| **P6-T8** | P6 Single Engine | Удаление дублирующих вычислительных модулей `src/cad/*.ts` (~17,3 тыс. строк), консолидация TS-тестов под тонкий клиентский слой, закрытие устаревших TS-задач (`P5-T53..T81`) и актуализация документации | P6-T2..P6-T7 | M | `src/cad/`, `package.json`, Docs | 📋 TODO |

---

## 2. Детальная спецификация открытых задач

### Фаза 5: Высокоточный физический движок деформаций, контактных нагрузок и разрушения (Accuracy-First FEM Engine)

> **Инженерный принцип Фазы 5 (приоритет точности над скоростью):**  
> Расчёт нагрузок, контакта, деформаций и разрушения опирается на единый высокоточный `f64` нелинейный упруго-пластический МКЭ-конвейер (`Co-Rotated TET10 + fe_snap + J2 Radial Return + Augmented Lagrangian Contact + Local Damage / Element Erosion / FaceSplitting + HHT-α`) с офлайн-запеканием в кэш, покадровым воспроизведением на таймлайне и строгим паритетом контрактов между Rust-сервером, документацией и TypeScript-слоем Web Studio.

---

#### P5-T68 [S]: Обработка отсутствующих файлов `/qa/artifacts/*.png` (`onError`-фолбэк) в карточке «Эталонные рендеры Windows WGPU» (`src/components/CadRightSidebar.tsx:1122`)
- **Проблема**:
  Выявлено при визуальной браузерной проверке `P5-T42` (`Playwright Chromium 1440×900`, вкладка `Оптимизатор и MCP` → `Эталоны QA`): в карточке «Эталонные рендеры Windows WGPU» (`src/components/CadRightSidebar.tsx:1121-1132`) тег `<img src="/qa/artifacts/spur_gear_hub_keyway_shaded.png">` рендерит системную иконку сломанного изображения, когда локальный каталог `qa/artifacts/` отсутствует (как в веб-контейнере без предварительного локального прогона Windows WGPU QA).
- **Что сделать**:
  1. Добавить состояние ошибки загрузки `imgError` (сброс при смене `artifactImgUrl`) и обработчик `onError` в `src/components/CadRightSidebar.tsx:1121-1132`, отображающий аккуратную инженерную заглушку с путём файла и подсказкой генерации эталонов вместо сломанной иконки браузера.
  2. Проверить рендер вкладки `Эталоны QA` в живом браузере (`Playwright Chromium`) на отсутствие битых `<img>`.
- **Критерии приёмки**:
  - [ ] При отсутствии `/qa/artifacts/*.png` карточка «Эталонные рендеры Windows WGPU» отображает чистый fallback-блок без сломанной иконки изображения, а при наличии файла продолжает показывать PNG-эталон.
- **Компонент**: `src/components/CadRightSidebar.tsx`

---

#### P5-T69 [S]: Проброс второй оси `axis_b` зубчатого шарнира (`CadJointType::Gear`) в `LiveSceneJoint` (`live_sync.rs`, `live_sync_adapter.ts`)
- **Проблема**:
  Выявлено при аудите потребителей `KinematicJoint.axisB` в `P5-T44`: в `crates/mcp-cad-server/src/live_sync.rs:118-137, 722-727` (`LiveSceneJoint` / `serialize_live_joint`) вторая ось зубчатой передачи `axis_b` явно отбрасывается (`CadJointType::Gear { ratio, axis_a, axis_b: _ }`), а `src/cad/live_sync_adapter.ts:77-89, 306` не читает `axis_b` и не заполняет `KinematicJoint.axisB`. В результате при Live Sync конической или несоосной зубчатой передачи из Rust в Web Studio ось второго звена теряется.
- **Что сделать**:
  1. Добавить опциональное обратно совместимое поле `axis_b: Option<[f64; 3]>` (`#[serde(default, skip_serializing_if = "Option::is_none")]`) в `LiveSceneJoint` (`crates/mcp-cad-server/src/live_sync.rs`) и заполнять его из `CadJointType::Gear { axis_b, .. }`.
  2. Добавить `axis_b?: [number, number, number] | null` в TS `LiveSceneJoint` и пробросить в `KinematicJoint.axisB` в `mapRustJointsToWebStudio` (`src/cad/live_sync_adapter.ts`).
  3. Добавить unit-тесты в `crates/mcp-cad-server/src/live_sync.rs` и `src/cad/__tests__/live_sync_adapter.test.ts`.
- **Критерии приёмки**:
  - [ ] Live Sync сохраняет обе оси `axis_a` (`axis`) и `axis_b` (`axisB`) для зубчатых шарниров при обратной совместимости со старыми снимками без `axis_b`.
- **Компонент**: `crates/mcp-cad-server/src/live_sync.rs`, `src/cad/live_sync_adapter.ts`, `src/cad/__tests__/live_sync_adapter.test.ts`

---

#### P5-T70 [S]: Учёт фактических осей `joint.axis` и `joint.axisB` зубчатых шарниров в `stepKinematicsAssembly` (`src/cad/kinematics.ts:116-134`)
- **Проблема**:
  Выявлено при аудите `joint.type === 'gear'` в `P5-T44`: в `stepKinematicsAssembly` (`src/cad/kinematics.ts:116-134`) ветка зубчатой передачи жёстко читает и записывает только Z-компоненту вращения (`gearB.rotation[2] = -gearA.rotation[2] * ratio + meshPhaseOffset` и `angularVelocities[gearB.id] = [0, 0, -wA * ratio]`), игнорируя фактические оси `joint.axis` и `joint.axisB`. Для зубчатых пар с осями вдоль `X`/`Y` или ортогональных конических передач (`axis = [0,0,1]`, `axisB = [1,0,0]`) ведомая шестерня в локальной кинематической анимации вращается вокруг неверной оси или остаётся неподвижной.
- **Что сделать**:
  1. В `stepKinematicsAssembly` (`src/cad/kinematics.ts:116-134`) определять ведущую и ведомую оси вращения (и их знаки) из `joint.axis` и `joint.axisB ?? joint.axis`, согласованно передавая угол поворота и вектор `angularVelocities` по соответствующей компоненте (с сохранением фазового смещения для цилиндрических передач).
  2. Добавить unit-тест в `src/cad/cad_engine.test.ts` на зубчатую пару с не-Z осями / ортогональными `axis_a` и `axis_b`.
- **Критерии приёмки**:
  - [ ] `stepKinematicsAssembly` вращает ведомую шестерню вокруг `joint.axisB ?? joint.axis` с корректным знаком и передаточным отношением `-ratio`, без регрессии для стандартных Z-осевых цилиндрических передач.
- **Компонент**: `src/cad/kinematics.ts`, `src/cad/cad_engine.test.ts`

---

#### P5-T71 [S]: Корректный порядок создания и обработка отсутствующих/статических `tool_part_id` для булевых узлов `boolean_*` в `buildRustSceneSyncPlan` (`src/cad/rust_scene_sync.ts:457-470, 560-588`)
- **Проблема**:
  Выявлено при аудите `buildRustSceneSyncPlan` и `syncSceneToRustServer` в `P5-T45`: операции DAG каждой детали генерируются последовательно внутри цикла `for (const part of activeParts)` (`src/cad/rust_scene_sync.ts:561-631`). Если у детали есть узел `boolean_union`, `boolean_difference` или `boolean_intersection` со ссылкой `params.tool_part_id`, операция `boolean_*` попадает в `plan.operations` **до** создания и `transform_part` последующих деталей `activeParts`, либо ссылается на скрытую, удалённую после CSG или статическую (`isStaticSupportBench`) деталь-инструмент, отсутствующую на Rust-сервере. При последовательном проигрывании в `syncSceneToRustServer` (`src/cad/native_bridge.ts:672-676`) это обрывает синхронизацию с ошибкой `PART_NOT_FOUND`.
- **Что сделать**:
  1. В `buildRustSceneSyncPlan` (`src/cad/rust_scene_sync.ts`) выполнять булевы операции `boolean_*` только после создания и трансформации всех базовых деталей (или при недоступности `tool_part_id` среди синхронизированных деталей пропускать вызов с понятным предупреждением в `plan.warnings` вместо генерации заведомо падающей операции).
  2. Покрыть unit-тестами в `src/cad/__tests__/rust_scene_sync.test.ts` (прямой/обратный порядок `tool_part_id` и отсутствующий `tool_part_id`).
- **Критерии приёмки**:
  - [ ] `buildRustSceneSyncPlan` никогда не эмитирует `boolean_*` до создания `tool_part_id` и не роняет синхронизацию при отсутствии `tool_part_id` среди `syncedPartIds`.
- **Компонент**: `src/cad/rust_scene_sync.ts`, `src/cad/__tests__/rust_scene_sync.test.ts`

---

#### P5-T72 [S]: Подключение пропущенных сьютов `coupled_sim_stream.test.ts` и `press_simulation.test.ts` в скрипт `"test"` в `package.json:12` (CI)
- **Проблема**:
  Выявлено при сверке запускаемых TS-тестов в `P5-T45`: в репозитории 12 TypeScript тестовых файлов, однако скрипт `"test"` в `package.json:12` (вызываемый в `.github/workflows/ci.yml:122`) перечисляет только 10 из них — пропущены `src/cad/__tests__/coupled_sim_stream.test.ts` и `src/cad/__tests__/press_simulation.test.ts`.
- **Что сделать**:
  1. Добавить `src/cad/__tests__/coupled_sim_stream.test.ts` и `src/cad/__tests__/press_simulation.test.ts` в скрипт `"test"` в `package.json:12`.
  2. Убедиться, что `npm test` запускает все 12 TypeScript-сьютов (после или совместно с устранением `P5-T47` в `cad_engine.test.ts`).
- **Критерии приёмки**:
  - [ ] `npm test` и CI покрывают все 12 TS тестовых файлов в репозитории без «молча пропущенных» сьютов.
- **Компонент**: `package.json`

---

#### P5-T73 [S]: Обнуление `linearVelocities` на упорах `joint.limits` и валидация конечности `joint.limits` / нулевого хода `[c, c]` для призматических шарниров в `stepKinematicsAssembly` (`src/cad/kinematics.ts:119-144`)
- **Проблема**:
  Выявлено при реализации `P5-T46`: в ветке `joint.type === 'prismatic'` функции `stepKinematicsAssembly` (`src/cad/kinematics.ts:119-144`) при достижении упора `minL` или `maxL` перемещение `dPos` зажимается, однако `linearVelocities[targetPart.id]` на строке `143` по-прежнему выставляется в полную скорость привода `[ux * vel, uy * vel, uz * vel]` вместо `[0, 0, 0]`. Кроме того, проверка `if (joint.limits)` на строке `120` не валидирует длину кортежа и `Number.isFinite`, поэтому нечисловые пределы (например, `[NaN, 0.5]`) пробрасывают `NaN` в `joint.currentAngleRad` и `targetPart.position`.
- **Что сделать**:
  1. В ветке `joint.type === 'prismatic'` (`src/cad/kinematics.ts:119-144`) валидировать 2-элементный конечный кортеж `joint.limits`, точно фиксировать `nextPos` на `minL`/`maxL`, обнулять эффективную линейную скорость `effectiveVel = 0` при достижении упора в направлении движения и при нулевом диапазоне `[c, c]` (без `-0`), сохраняя ненулевую скорость при реверсе от упора.
  2. Добавить unit-тест в `src/cad/cad_engine.test.ts`.
- **Критерии приёмки**:
  - [ ] Призматические шарниры в `stepKinematicsAssembly` и `run_physics_simulation` обнуляют `linearVelocities` на упорах `[minL, maxL]` и при нулевом ходе `[c, c]`, сохраняют скорость при реверсе и устойчивы к нечисловым `limits`.
- **Компонент**: `src/cad/kinematics.ts`, `src/cad/cad_engine.test.ts`

---

#### P5-T74 [S]: Устранение эвристики `v > 0.5 ? v * 1e-3 : v` в `extractHelixParams` / `buildHelixKinematicsData` и ограничение `totalStrokeTarget <= jointSpan` при `jointSpan < initialGapM` (`src/cad/press_simulation.ts`)
- **Проблема**:
  Выявлено при аудите `src/cad/press_simulation.ts` в ходе `P5-T47`:
  1. В `extractHelixParams` (`src/cad/press_simulation.ts:280`) и `buildHelixKinematicsData` (`src/cad/press_simulation.ts:865`) сохраняется остаточная эвристика `const toMeters = (v: number) => (v > 0.5 ? v * 1e-3 : v);`. Для крупногабаритных промышленных пружин с высотой `height > 0.5 м` (в метрах СИ) она ошибочно делит высоту/диаметр на `1000`, а для тонкой проволоки `wire_radius <= 0.5` в мм не выполняет преобразование.
  2. В `bakePressDestructionCache` (`src/cad/press_simulation.ts:1901-1905`) целевой ход ползуна `totalStrokeTarget = press.initialGapM + Math.min(maxAchievableCompressionM, maxNonPenetratingCompM)` не ограничивается сверху величиной `jointSpan` призматического шарнира в случае `jointSpan < initialGapM`, из-за чего короткоходный пресс пролетает весь воздушный зазор `initialGapM` поверх предела `joint.limits`.
- **Что сделать**:
  1. Заменить эвристику `v > 0.5 ? v * 1e-3 : v` в `extractHelixParams` и `buildHelixKinematicsData` на согласованную проверку масштаба против фактического `freeLengthM`/AABB сетки (или строгое чтение в метрах СИ в соответствии с контрактом DAG).
  2. В `bakePressDestructionCache` ограничить `totalStrokeTarget` ходом `jointSpan` при наличии конечных `press.joint?.limits`.
  3. Добавить unit-тесты в `src/cad/__tests__/press_simulation.test.ts`.
- **Критерии приёмки**:
  - [ ] Крупная пружина высотой `> 0.5 м` корректно извлекает параметры в `extractHelixParams`/`buildHelixKinematicsData`, а пресс с `jointSpan < initialGapM` останавливается строго на пределе хода `jointSpan` без ложного контакта.
- **Компонент**: `src/cad/press_simulation.ts`, `src/cad/__tests__/press_simulation.test.ts`

---

#### P5-T75 [S]: Обработка `Value::Null` для `ratio`/`teeth_a`/`teeth_b` и отложенная регистрация тел в `state.physics_world` до полной валидации аргументов в Rust `create_joint` (`crates/mcp-cad-server/src/tools/physics.rs`)
- **Проблема**:
  Выявлено при аудите `crates/mcp-cad-server/src/tools/physics.rs` в ходе `P5-T43`:
  1. В ветке `joint_type == "gear"` (`crates/mcp-cad-server/src/tools/physics.rs:294-331`) проверки `if let Some(r_val) = args.get("ratio")` и `else if args.get("teeth_a").is_some() || args.get("teeth_b").is_some()` не трактуют JSON `null` (`Value::Null`) как опущенный параметр (в отличие от `limits`, `limits_unit`, `joint_id`, `anchor_a`/`anchor_b`, `axis*`). В результате передача `"ratio": null` вместе с `teeth_a`/`teeth_b` (или `"teeth_a": null, "teeth_b": null`) ошибочно отклоняется с `INVALID_ARGUMENT` вместо расчёта `teeth_a / teeth_b` или использования значения по умолчанию `1.0`.
  2. В `crates/mcp-cad-server/src/tools/physics.rs:163-178` вызов `state.physics_world.add_part(part, !part.is_fixed)` мутирует `state.physics_world` **до** валидации `limits_unit`, `limits`, `anchor_*`, `axis*`, `ratio`/`teeth_*`, `joint_type` и `joint_id`, оставляя побочную регистрацию тел в физическом мире при отклонённом вызове `create_joint`.
- **Что сделать**:
  1. В `physics.rs:294-331` трактовать `Some(Value::Null)` в `ratio`, `teeth_a` и `teeth_b` как отсутствующий параметр (с сохранением строгой проверки, если задано только одно из двух ненулевых `teeth_a`/`teeth_b`).
  2. Перенести ленивую регистрацию тел `state.physics_world.add_part(...)` в `physics::create_joint` после завершения всех проверок аргументов и `joint_id` (обеспечив транзакционность состояния при ошибке валидации).
  3. Добавить unit-/контрактные тесты в `crates/mcp-cad-server/src/tools/physics.rs` и `crates/mcp-cad-server/tests/mcp_contract_tests.rs`.
- **Критерии приёмки**:
  - [ ] Передача `"ratio": null` с валидными `teeth_a`/`teeth_b` вычисляет `teeth_a / teeth_b`, передача `"ratio": null, "teeth_a": null, "teeth_b": null` использует `1.0`, а ошибка валидации любого аргумента `create_joint` не оставляет побочных изменений в `state.physics_world`.
- **Компонент**: `crates/mcp-cad-server/src/tools/physics.rs`, `crates/mcp-cad-server/tests/mcp_contract_tests.rs`

---

#### P5-T76 [S]: Строгая валидация типов элементов `limits`, строкового `length_unit` и ненулевой оси `axis` для `revolute`/`prismatic` в TS `create_joint` (`src/cad/mcp_dispatcher.ts`)
- **Проблема**:
  Выявлено при аудите `case 'create_joint'` в ходе `P5-T48`:
  1. При разборе `limits` используется `Number(params.limits[0])` / `Number(params.limits[1])`, из-за чего нечисловые значения `null`, `""`, `false`, `true` или числовые строки молча приводятся к числам вместо отклонения по `typeof === 'number'` (в отличие от Rust `physics.rs:218-223`).
  2. Проверка `length_unit` выполняет `String(params.length_unit ?? 'mm')`, что пропускает нестроковые значения вроде `['mm']` без явной проверки `typeof === 'string'`.
  3. Для `revolute` и `prismatic` не проверяется ненулевая норма направляющего вектора `axis` (`Math.hypot(...) >= 1e-7`), позволяя создать шарнир с `axis: [0, 0, 0]`, тогда как для `gear` проверка уже выполняется и Rust `CadJointType::build_generic_joint` отклоняет нулевую ось с `INVALID_JOINT_CONFIGURATION`.
- **Что сделать**:
  1. Заменить `Number(...)` в разборе `limits` на строгую проверку `typeof === 'number' && Number.isFinite(...)`, проверять строковый тип ненулевого `length_unit` и отклонять нулевой вектор `axis` (`norm < 1e-7`) для `revolute` и `prismatic` в `src/cad/mcp_dispatcher.ts`.
  2. Добавить unit-тест в `src/cad/cad_engine.test.ts`.
- **Критерии приёмки**:
  - [ ] TS `create_joint` отклоняет нечисловые элементы `limits` (`null`, `boolean`, строки), нестроковый `length_unit` и нулевой вектор `axis` для `revolute`/`prismatic` в паритете с Rust `physics.rs`.
- **Компонент**: `src/cad/mcp_dispatcher.ts`, `src/cad/cad_engine.test.ts`

---

#### P5-T77 [S]: Запрет самосоединения (`partA === partB`) и бесколлизионная генерация `joint.id` в UI-форме создания шарнира `handleCreateJointSubmit` (`src/components/CadLeftSidebar.tsx`)
- **Проблема**:
  Выявлено при аудите потребителей `create_joint` в ходе `P5-T48`: в форме «Новая кинематическая пара (`create_joint`)» в `src/components/CadLeftSidebar.tsx:117-142, 740-769` пользователь может выбрать одну и ту же деталь для `Звено A` (`newJointPartA`) и `Звено B` (`newJointPartB`), создавая невалидный шарнир с `partA === partB` в обход диспетчера, а идентификатор `joint_${Date.now().toString().slice(-4)}` подвержен коллизиям при быстром создании нескольких шарниров.
- **Что сделать**:
  1. В `CadLeftSidebar.tsx` блокировать выбор `partA === partB` (валидация/подсказка в форме и отсев в `handleCreateJointSubmit`) и генерировать гарантированно уникальный `joint.id` с проверкой существующих `joints`.
  2. Проверить поведение формы в браузере или через выделенный helper + unit-тест.
- **Критерии приёмки**:
  - [ ] UI-форма создания шарнира не допускает создания самосоединения `partA === partB` и гарантирует уникальность `joint.id`.
- **Компонент**: `src/components/CadLeftSidebar.tsx`

---

#### P5-T78 [S]: Поворот локальных осей шарниров (`joint.axis`, `joint.axisB`) в запечённую мировую СК деталей с ненулевым `part.rotation` в `buildRustSceneSyncPlan` (`src/cad/rust_scene_sync.ts:839-849`)
- **Проблема**:
  Выявлено при реализации `P5-T49`: в `buildRustSceneSyncPlan` (`src/cad/rust_scene_sync.ts:713-725`) поворот `part.rotation` передаётся в Rust `transform_part` (`rotation_deg`) и запекается в вершины сетки детали (при этом `RigidBody::from_part` оставляет `rb.orientation = identity`), однако при генерации `create_joint` (`src/cad/rust_scene_sync.ts:839-849`) поля `axis`, `axis_a` и `axis_b` передаются «как есть» из `joint.axis` / `joint.axisB` без поворота через `rotateVec3RpyRad(part.rotation)` (с учётом соглашения для grounded-шарниров, где ось может быть задана в мировой СК). Для повёрнутых деталей это приводит к перекосу оси вращения/поступательного хода или зубчатого зацепления на Rust-сервере.
- **Что сделать**:
  1. Уточнить конвенцию осей для не-grounded и grounded шарниров с ненулевым `part.rotation` и поворачивать локальные оси `axis` / `axis_a` / `axis_b` в запечённую мировую СК деталей в `buildRustSceneSyncPlan` (сохраняя обратную совместимость для деталей с `rotation == [0, 0, 0]` и мировых grounded-осей).
  2. Добавить unit-тест в `src/cad/__tests__/rust_scene_sync.test.ts`.
- **Критерии приёмки**:
  - [ ] Для повёрнутых деталей с локальными шарнирными осями `buildRustSceneSyncPlan` передаёт корректно ориентированные мировые `axis` / `axis_a` / `axis_b` в `create_joint` без регрессий в существующих тестах.
- **Компонент**: `src/cad/rust_scene_sync.ts`, `src/cad/__tests__/rust_scene_sync.test.ts`

---

#### P5-T79 [S]: Исключение принудительной перезаписи моторов (`set_joint_motor`) для пассивных межзвенных и вторичных шарниров в `buildRustSceneSyncPlan` (`src/cad/rust_scene_sync.ts:866-909`)
- **Проблема**:
  Выявлено при реализации `P5-T49`: в `buildRustSceneSyncPlan` (`src/cad/rust_scene_sync.ts:866-909`) при `config.scenarioMode !== 'impact_crush'` любой `revolute` или `prismatic` шарнир, у которого `targetPartId` совпадает с `activePartIds[0]` или `activePartIds[1]` — включая пассивные (`motorEnabled: false`) межзвенные шарниры между двумя подвижными деталями (`partA !== 'ground' && partB !== 'ground'`) или вторичные шарниры на том же звене — получает принудительное `shouldDrive = true` и перезапись `target_velocity`/`max_force` из `config.motorRpmLeft` / `config.motorRpmRight` или тормозного момента `torque_overload`.
- **Что сделать**:
  1. Ограничить переопределение привода из `DestructionSimConfig` только первичными grounded-шарнирами ведущих/ведомых звеньев (или явно включёнными приводами `joint.motorEnabled`), не включая принудительно моторы на пассивных межзвенных шарнирах и вторичных степенях свободы.
  2. Добавить unit-тест в `src/cad/__tests__/rust_scene_sync.test.ts`, проверяющий сохранность пассивных межзвенных шарниров и отсутствие регрессии для сценариев `counter_clash` / `torque_overload`.
- **Критерии приёмки**:
  - [ ] Пассивные (`motorEnabled: false`) межзвенные шарниры между двумя активными телами не получают лишний `set_joint_motor`, при этом приводы и тормозной момент в сценариях разрушения шестерён работают без регрессии.
- **Компонент**: `src/cad/rust_scene_sync.ts`, `src/cad/__tests__/rust_scene_sync.test.ts`

---

#### P5-T80 [S]: Проброс `is_fixed`, отклонение дублирующего `part_id` (и бесколлизионный авто-ID) в TS `create_part` / `import_stl` и строгая валидация явного пустого/нестрокового `file_path`/`filepath` в TS `import_stl` (`src/cad/mcp_dispatcher.ts`)
- **Проблема**:
  Выявлено при аудите `case 'create_part'` и `case 'import_stl'` в `src/cad/mcp_dispatcher.ts` в ходе `P5-T50`:
  1. В `case 'create_part'` (`src/cad/mcp_dispatcher.ts:624-660`) параметр `params.is_fixed` полностью игнорируется (`newPart` не получает `isFixed`, а `response` не возвращает `is_fixed`), хотя Rust `cad.rs:398-407` и TS `import_stl` сохраняют и возвращают `is_fixed`, а тест `cad_engine.test.ts:1240-1254` уже передаёт `is_fixed: true`.
  2. В `case 'create_part'` и `case 'import_stl'` передача уже существующего `part_id` молча перезаписывает существующую деталь (`state.parts.filter((p) => p.id !== newId)`), а автогенерация `part_${Date.now()}` может давать коллизии при вызовах в пределах одной миллисекунды (в отличие от Rust `cad.rs:394-396, 2392-2394`, возвращающего ошибку о существующем `part_id`).
  3. В `case 'import_stl'` (`src/cad/mcp_dispatcher.ts:2291`) выражение `String(params.file_path || params.filepath || 'output/spur_gear.stl')` молча подставляет `'output/spur_gear.stl'` при явной передаче `file_path: ""` / `filepath: ""` или нестроковых значений (`null`, `123`) вместо возврата `INVALID_ARGUMENT`.
- **Что сделать**:
  1. В `case 'create_part'` сохранять `isFixed` (с проверкой булева типа явного ненулевого `is_fixed`) и возвращать `is_fixed` в ответе.
  2. Проверять уникальность `part_id` в `create_part`/`import_stl` (или согласовать политику с существующими тестами) и использовать бесколлизионный генератор авто-ID.
  3. В `case 'import_stl'` различать опущенные и явно пустые/пробельные/нестроковые `file_path`/`filepath` и добавить unit-тест в `src/cad/cad_engine.test.ts`.
- **Критерии приёмки**:
  - [ ] TS `create_part` сохраняет и возвращает `is_fixed`, генерирует бесколлизионный авто-ID и не допускает молчаливой перезаписи дубликата `part_id`, а TS `import_stl` отклоняет явные пустые/пробельные/нестроковые `file_path`/`filepath`.
- **Компонент**: `src/cad/mcp_dispatcher.ts`, `src/cad/cad_engine.test.ts`

---

#### P5-T81 [S]: Строгая валидация `new_part_id`/`result_id` в TS `boolean_*` и очистка `selectedPartId` при удалении последней детали в `delete_part` (`src/cad/mcp_dispatcher.ts`)
- **Проблема**:
  Выявлено при аудите идентификаторов деталей в `src/cad/mcp_dispatcher.ts` в ходе `P5-T50`:
  1. В обработчике `boolean_difference` / `boolean_union` / `boolean_intersection` (`src/cad/mcp_dispatcher.ts:993`) строка `const resultId = String(params.new_part_id || params.result_id || partAId);` использует логическое `||`, из-за чего явные `new_part_id: ""` / `result_id: ""` молча откатываются к `partAId`, а пробельные/нестроковые значения (`"   "`, `123`) и зарезервированные идентификаторы `"ground"` / `"world"` не отклоняются.
  2. В `case 'delete_part'` (`src/cad/mcp_dispatcher.ts:668-671`) условие `if (state.selectedPartId === target.id && state.parts.length > 0)` оставляет `state.selectedPartId` указывающим на удалённый `target.id`, когда удаляется последняя деталь сцены (`state.parts.length === 0`).
- **Что сделать**:
  1. Переиспользовать строгую валидацию явных непустых строковых и незарезервированных (`"ground"`/`"world"`) идентификаторов для `new_part_id`/`result_id` в `boolean_*`.
  2. В `delete_part` сбрасывать `state.selectedPartId = ''`, когда `state.selectedPartId === target.id` и `state.parts.length === 0`.
  3. Добавить unit-тест в `src/cad/cad_engine.test.ts`.
- **Критерии приёмки**:
  - [ ] TS `boolean_*` отклоняют явные пустые/пробельные/нестроковые и зарезервированные `"ground"`/`"world"` значения `new_part_id`/`result_id`, а `delete_part` сбрасывает `selectedPartId` при удалении последней детали.
- **Компонент**: `src/cad/mcp_dispatcher.ts`, `src/cad/cad_engine.test.ts`

---

#### P5-T82 [S]: Устранение битых относительных ссылок в `docs/FACE_NAMING_DESIGN.md:6, 284` и `docs/MIGRATION_TS_TO_RUST.md:5` и расширение проверки `P5-T52` на все `docs/*.md`
- **Проблема**:
  Выявлено при сквозном аудите Markdown-ссылок репозитория в `P5-T52`:
  1. В `docs/FACE_NAMING_DESIGN.md:6` и `docs/FACE_NAMING_DESIGN.md:284` относительные ссылки указывают на отсутствующий файл `../agent_prompts/P1_kernel_migration.md`.
  2. В `docs/MIGRATION_TS_TO_RUST.md:5` относительная ссылка указывает на отсутствующий файл `../fix/P1_architecture.md`.
- **Что сделать**:
  1. Заменить битые ссылки на актуальные отчёты (`docs/agent_tasks/P1-T4-report.md`, `docs/agent_tasks/P1-T1-report.md`) или оформить исторические пути как кодовые метки без битых ссылок.
  2. Добавить `docs/FACE_NAMING_DESIGN.md` и `docs/MIGRATION_TS_TO_RUST.md` (а также `docs/adr/*.md`) в автоматический контрактный тест ссылок/якорей в `src/cad/cad_engine.test.ts`.
- **Критерии приёмки**:
  - [ ] 100% внутренних якорей и локальных ссылок во всех файлах `docs/*.md` и `docs/adr/*.md` разрешаются в существующие заголовки и файлы репозитория.
- **Компонент**: `docs/FACE_NAMING_DESIGN.md`, `docs/MIGRATION_TS_TO_RUST.md`, `src/cad/cad_engine.test.ts`

---

#### P5-T83 [S]: Актуализация устаревшего описания FEA, статуса `clippy` и команды запуска TS-тестов в `README.md`
- **Проблема**:
  Выявлено при аудите `README.md` в `P5-T52`:
  1. Раздел `## ✨ Ключевые возможности` (п. 4, `README.md:66-70`) и дерево репозитория (`README.md:373`) описывают `mcp-cad-fea` только как «Линейный МКЭ-анализ прочности (TET4)», не отражая реализованные в Фазе 5 `TET10 + fe_snap`, Co-Rotated $J_2$-пластичность, деформируемый контакт `Augmented Lagrangian / Mortar`, локальное разрушение и динамику `HHT-α`.
  2. В `README.md:328` заявлено `0` предупреждений `cargo clippy --workspace --all-targets -- -D warnings` (хотя `P5-T55` и `P5-T61` отслеживают предсуществующие предупреждения в `mcp-cad-fea` и `coupled_sim.rs`), а команда на строке `346` перечисляет только 2 из 12 TS-сьютов.
- **Что сделать**:
  1. Актуализировать п. 4 раздела возможностей, описание `mcp-cad-fea` в дереве репозитория, примечание о `clippy` и команду прогона всех 12 TS-сьютов в `README.md`.
- **Критерии приёмки**:
  - [ ] Описание возможностей, дерева репозитория и команд тестирования в `README.md` полностью соответствует `PROJECT_CONTEXT.md` и `TASKS.md`.
- **Компонент**: `README.md`

---

#### P5-T84 [S]: Маршрутизация префиксов `SIMULATION_NOT_FOUND` и `JOB_NOT_FOUND` в структурированные коды `ErrorBody` в `crates/mcp-cad-server/src/error.rs`
- **Проблема**:
  Выявлено при аудите `error.rs` в `P5-T51`: схемы `bake_coupled_simulation` и `query_simulation_frame` (`crates/mcp-cad-server/src/tools/mod.rs:1827, 1962`) документируют коды ошибок `JOB_NOT_FOUND` и `SIMULATION_NOT_FOUND`, а обработчики `coupled_sim.rs` (`2539, 2543, 2788, 2792, 2828, 2908, 2917`) и `sse.rs` (`210, 226, 460, 476`) возвращают `ServerError::InvalidArgument("SIMULATION_NOT_FOUND: ...")` / `ServerError::InvalidArgument("JOB_NOT_FOUND: ...")`. Однако в `map_invalid_argument_error` (`error.rs:254-512`) отсутствуют ветки для этих префиксов, поэтому JSON-RPC `ErrorEnvelope.error.code` отдаёт общий `"INVALID_ARGUMENT"` вместо `"SIMULATION_NOT_FOUND"` (`param: "simulation_id"`) и `"JOB_NOT_FOUND"` (`param: "job_id"`).
- **Что сделать**:
  1. Добавить распознавание `SIMULATION_NOT_FOUND` и `JOB_NOT_FOUND` в `map_invalid_argument_error` (`crates/mcp-cad-server/src/error.rs`) с точными полями `code`, `param` (`"simulation_id"` / `"job_id"`) и `hint`.
  2. Добавить unit-тесты в `error.rs` и проверить в `mcp_contract_tests.rs`.
- **Критерии приёмки**:
  - [ ] Запрос несуществующей симуляции или задачи предрасчёта возвращает `ErrorEnvelope` с `code == "SIMULATION_NOT_FOUND"` (`param == "simulation_id"`) и `code == "JOB_NOT_FOUND"` (`param == "job_id"`).
- **Компонент**: `crates/mcp-cad-server/src/error.rs`, `crates/mcp-cad-server/tests/mcp_contract_tests.rs`

---

#### P5-T85 [S]: Строгая валидация JSON-типов оставшихся нечисловых опциональных параметров в `crates/mcp-cad-server/src/tools/coupled_sim.rs`
- **Проблема**:
  Выявлено при аудите `coupled_sim.rs` в `P5-T51`: после закрытия числовых/целочисленных параметров оставшиеся явные (`is_some() && !is_null()`) строковые, булевы и составные параметры (`action`, `accuracy_level`, `mass_matrix`, `linear_solver`, `mesh_density`, `enable_plasticity`, `enable_fracture`, `enable_contact`, `corotated`, `use_physics_joints`, `async_mode`/`async`, `wait_for_new_frame`, `part_ids`, `fixed_faces`, `loads`, `initial_velocities`, `force_curve.*`, `simulation_id`, `job_id`, `part_id`, `include_mesh_fields`, `include_fragment_meshes`) всё ещё извлекаются через `.and_then(|v| v.as_str() / .as_bool() / .as_array())` и при передаче неверного JSON-типа (например, `enable_fracture: "false"`, `action: 123`, `part_ids: "beam_1"`) молча откатываются к дефолтам вместо возврата `ServerError::InvalidArgument`.
- **Что сделать**:
  1. Ввести строгие хелперы `parse_opt_str` / `parse_opt_bool` / `parse_opt_array` в `coupled_sim.rs` (обрабатывающие `None` и `Value::Null` как дефолт, а неверный тип как `ServerError::InvalidArgument`) и применить их в `prepare_coupled_bake_from_parts_with_physics`, `bake_coupled_simulation`, `query_cached_frame_from_manager` и `parse_force_curve`.
  2. Покрыть unit-тестами в `coupled_sim::tests`.
- **Критерии приёмки**:
  - [ ] Явные ненулевые значения неверного JSON-типа для всех строковых, булевых и составных параметров `bake_coupled_simulation` и `query_simulation_frame` отклоняются с `INVALID_ARGUMENT`.
- **Компонент**: `crates/mcp-cad-server/src/tools/coupled_sim.rs`

---

### Аудит продукта (30.11.2026): Runtime, безопасность, UX Web Studio и сопровождаемость

---

#### P5-T86 [S]: Синхронизация порта Rust MCP-сервера по умолчанию в `server.ts:18` (`8081` → `8080`) ✅ DONE
- **Проблема**:
  В `server.ts:18` задано `const RUST_MCP_PORT = Number(process.env.RUST_MCP_PORT) || 8081;`. При этом `crates/mcp-cad-server/src/main.rs:73, 151`, `Dockerfile:29, 32`, `src/cad/native_bridge.ts:364, 426, 470-494`, `src/components/CadDestructionPanel.tsx:271`, `README.md`, `PRD.md` и даже собственные сообщения об ошибках в `server.ts:157, 464, 566` используют порт `8080`. В результате при запуске `mcp-cad-server --mode sse --port 8080` по инструкции Express-бэкенд не обнаруживает локальный Rust-демон и возвращает ошибку подключения.
- **Что сделать**:
  1. Изменить дефолт в `server.ts:18` с `8081` на `8080` (`Number(process.env.RUST_MCP_PORT) || 8080`).
  2. Убедиться, что все сообщения и конфиги (`.env.example`, `run_server.sh`, `server.ts`) ссылаются на единый порт `8080`.
  3. Добавить проверку дефолтного порта в unit-/интеграционные тесты.
- **Критерии приёмки**:
  - [x] При запуске `mcp-cad-server --mode sse --port 8080` без установки `RUST_MCP_PORT` эндпоинты `/api/rust/status`, `/api/mcp` и `/api/coupled-sim/bake` подключаются к порту `8080` по умолчанию (`src/server/server_security.ts`, `server.ts`).
- **Компонент**: `server.ts`, `src/server/server_security.ts`

---

#### P5-T87 [S]: Удаление битых пресетов `raw_stl_*` (`/output/*.stl`) в режиме «Просмотр» и защита от SPA-фолбэка `200 OK` HTML ✅ DONE
- **Проблема**:
  Воспроизведено в браузере: при выборе любого из 6 пунктов `raw_stl_*` (`spur_gear.stl`, `flanged_bushing.stl`, `stepped_shaft.stl`, `hex_nut_m10.stl`, `v8_racing_piston.stl`, `crankshaft_assembly.stl` в `src/App.tsx:144-184, 3425-3431`) фронтенд запрашивает `/output/<name>.stl`. Если директория `/output/` отсутствует, Express/Vite отдаёт SPA-фолбэк `index.html` с HTTP `200 OK`, после чего парсер `loadCachedRustStlMesh` (`src/cad/native_bridge.ts`) падает с тостом `"Corrupt STL file: neither valid binary STL nor ASCII solid header"`. Аналогично для `/qa/artifacts/*.png` при отсутствии файлов возвращается `200 OK` HTML.
- **Что сделать**:
  1. В `server.ts` до подключения Vite/SPA-фолбэка добавить явные обработчики `/output/*` и `/qa/artifacts/*`, возвращающие реальный файл при наличии или строгий `404 Not Found` при отсутствии.
  2. В `loadCachedRustStlMesh` проверять `Content-Type` ответа (отклонять `text/html` с понятным сообщением об отсутствии файла вместо `"Corrupt STL file"`).
  3. По решению владельца продукта (`3-C`) убрать статические пункты `raw_stl_*` из выпадающего списка режима «Просмотр», оставив параметрические сцены.
- **Критерии приёмки**:
  - [x] Запрос несуществующего `/output/spur_gear.stl` или `/qa/artifacts/missing.png` возвращает HTTP `404`, а не `index.html`.
  - [x] В режиме «Просмотр» статические пункты `/output/*.stl` удалены; параметрические сцены загружаются без ошибки `"Corrupt STL file"`.
- **Компонент**: `server.ts`, `src/App.tsx`, `src/cad/native_bridge.ts`

---

#### P5-T88 [M]: Удаление неиспользуемых эндпоинтов `server.ts` (`/api/git/*`, `/api/rust/test`), локальная привязка и очистка временных STL ✅ DONE
- **Проблема**:
  При аудите `server.ts` выявлены три проблемы безопасности и надёжности:
  1. `POST /api/git/push` и `GET /api/git/info` (`server.ts:710-808`) доступны без авторизации на `0.0.0.0:3000`, содержат жёстко зашитый личный репозиторий (`https://github.com/hofabetlife/chordvibe-cad-mcp.git`) и имя/почту автора (`hofabetlife`), передают `GITHUB_TOKEN` в командной строке `git push`, не валидируют `branch` (`HEAD:${branch}`) и `commitMessage`, и при этом вообще не используются фронтендом (`0` ссылок в `src/`).
  2. `POST /api/rust/test` (`server.ts:676-707`) доступен без авторизации, передаёт `req.body.crate` напрямую в `cargo test -p <crate>` без белого списка крейтов workspace и без ограничения конкурентности запусков (также `0` ссылок в `src/`).
  3. `GET /api/stl/:partId` (`server.ts:620-650`) сохраняет временный файл `/tmp/web_studio_${safeId}.stl`, никогда его не удаляет после отправки ответа и использует предсказуемое имя без уникального суффикса (риск гонки при одновременных запросах одного `partId`).
- **Что сделать**:
  1. По решению владельца продукта (`1-A`) удалить `/api/git/*` и `/api/rust/test`.
  2. В `server.ts` использовать `resolveServerHost()` (`127.0.0.1` по умолчанию локально, `0.0.0.0` в контейнере или по `HOST`).
  3. В `GET /api/stl/:partId` валидировать `partId`, создавать временный файл с уникальным суффиксом внутри `.mcp-cad-tmp/` и удалять его в блоке `finally`.
- **Критерии приёмки**:
  - [x] В репозитории нет зашитых личных GitHub URL/email и неиспользуемых эндпоинтов `/api/git/*` и `/api/rust/test`.
  - [x] Повторные и параллельные запросы `GET /api/stl/:partId` используют уникальные имена файлов и очищают временные STL в `finally`.
- **Компонент**: `server.ts`, `src/server/server_security.ts`, `.env.example`, `.gitignore`

---

#### P5-T89 [M]: Ограничение файловых путей (workspace sandbox) и лимит разрешения `capture_viewport` / `render_fea_heatmap` ✅ DONE
- **Проблема**:
  1. Файловые MCP-инструменты `export_stl` (`crates/mcp-cad-server/src/tools/export.rs`, `cad.rs`), `save_project` и `load_project` (`project.rs`) и `import_stl` (`cad.rs`) принимают произвольные абсолютные пути и пути с `..` без проверки выхода за пределы рабочей директории, а `export_stl`/`save_project` автоматически вызывают `std::fs::create_dir_all`.
  2. Инструменты `capture_viewport` (`render.rs`) и `render_fea_heatmap` (`fea.rs`) не ограничивают верхнюю границу размеров кадра — запрос с огромными `width`/`height` может привести к исчерпанию памяти.
- **Что сделать**:
  1. Ввести в `crates/mcp-cad-server/src/path_safety.rs` общий хелпер `resolve_workspace_path`, канонизирующий путь относительно `MCP_CAD_WORKSPACE_ROOT` / `cwd` и отклоняющий выход за пределы рабочей директории.
  2. Ограничить максимальные `width`/`height` (`1..=4096`) через `validate_render_dimensions` в `render.rs`, `fea.rs`, `tools/mod.rs` и `src/cad/mcp_dispatcher.ts`.
  3. Добавить unit-тесты в `path_safety.rs` и `src/server/__tests__/server_security.test.ts`.
- **Критерии приёмки**:
  - [x] Реализованы и проверены `resolve_workspace_path` и `validate_render_dimensions` во всех файловых и рендер-инструментах Rust/TS (`cargo test -p mcp-cad-server --lib`: `89/89 PASS`, `mcp_contract_tests`: `66/66 PASS`, `path_safety::tests`: `2/2 PASS`, `cargo clippy`: `0` новых предупреждений).
- **Компонент**: `crates/mcp-cad-server/src/path_safety.rs`, `crates/mcp-cad-server/src/tools/{export,project,cad,render,fea,mod}.rs`, `src/cad/mcp_dispatcher.ts`

---

#### P5-T90 [S]: Ограничение CORS-политики локального Rust HTTP/SSE сервера (`sse.rs`) ✅ DONE
- **Проблема**:
  В `crates/mcp-cad-server/src/sse.rs` для HTTP/SSE маршрутов был установлен `CorsLayer::permissive()` (`Access-Control-Allow-Origin: *`), позволяющий сторонним веб-страницам отправлять запросы к локальному Rust MCP-серверу.
- **Что сделать**:
  1. Заменить `CorsLayer::permissive()` на `build_cors_layer()` с явным списком разрешённых локальных Origin (`http://localhost:3000`, `http://127.0.0.1:3000`, `http://localhost:5173`, `http://127.0.0.1:5173` + `MCP_CAD_ALLOWED_ORIGINS` без `*`).
  2. Добавить тест `test_p5_t90_cors_restricts_external_origins` в `sse.rs`.
- **Критерии приёмки**:
  - [x] `CorsLayer::permissive()` полностью удалён и заменён на `build_cors_layer()`; пройдены `sse::tests` (`7/7 PASS`, включая `test_p5_t90_cors_restricts_external_origins`), `test_mcp_sse_endpoints` (`1/1 PASS`) и `cargo clippy` (`0` новых предупреждений).
- **Компонент**: `crates/mcp-cad-server/src/sse.rs`

---

#### P5-T91 [M]: Адаптивная вёрстка Web Studio на узких экранах (`< 1024px`)
- **Проблема**:
  Воспроизведено в браузере при `390×844`:
  1. В верхней панели `CadTitleBar` элементы переполняются и накладываются друг на друга (`MCP-CAD` перекрывает вкладку `Моделирование` / название детали `Поршень ДВС V8`).
  2. Левая (`w-[272px]`) и правая (`w-[320px]`) боковые панели по умолчанию открыты одновременно (`showLeftPanel = true`, `showRightPanel = true` в `src/App.tsx:198-199`), суммарно занимают `592px`, сжимают 3D-вьюпорт до `0px` ширины и обрезаются за границу экрана.
  3. Кнопки скрытия/показа панелей в `src/components/CadTitleBar.tsx:230` скрыты классом `hidden lg:flex`, поэтому на экранах `< 1024px` закрыть панели невозможно.
- **Что сделать**:
  1. На экранах `< 1024px` инициализировать `showLeftPanel`/`showRightPanel` как `false` (или автоматически сворачивать при resize) и открывать боковые панели поверх 3D-сцены в виде выдвижных панелей (drawer) по одной за раз.
  2. Сделать кнопки переключения левой/правой панелей видимыми на всех ширинах экрана и адаптировать `CadTitleBar` (компактный режим / перенос без перекрытия текста).
  3. Проверить вёрстку на брейкпоинтах `390×844`, `768×1024`, `1024×768` и `1440×900`.
- **Критерии приёмки**:
  - [ ] На ширине `390px` и `768px` 3D-вьюпорт занимает всю доступную ширину, шапка не имеет наложений текста и горизонтального переполнения, а левая/правая панели открываются и закрываются по клику.
- **Компонент**: `src/components/CadTitleBar.tsx`, `src/components/CadLeftSidebar.tsx`, `src/components/CadRightSidebar.tsx`, `src/App.tsx`

---

#### P5-T92 [S]: Унификация единиц измерения в инспекторе дерева операций DAG (`CadLeftSidebar.tsx:308-389`) ✅ DONE
- **Проблема**:
  В левой панели `src/components/CadLeftSidebar.tsx:308-389` числовые и векторные (`vec3`) параметры операций DAG (`radius`, `height`, `depth`, `width`, `center`, `translation`) отображаются и редактируются в «сырых» метрах СИ (`0.011`, `0.1`, `0.028`, `0.06`) без указания единицы измерения — прямо под заголовками операций в миллиметрах (`Ø22mm`, `Ø56×60mm`) и рядом с правой панелью и строкой состояния, показывающими размеры в `мм` (`85.0 × 85.0 × 65.0 мм`).
- **Что сделать**:
  1. Определить классификацию параметров DAG (линейные в `мм`, угловые в `°`, безразмерные — `teeth`, `sides`, `scale`, `starts`, `normal`) и отображать/редактировать линейные параметры в `мм` (конвертируя в/из метров СИ во внутреннем состоянии DAG) с явным суффиксом единицы.
  2. Покрыть преобразование и отображение единиц unit-тестами.
- **Критерии приёмки**:
  - [x] Все линейные поля инспектора DAG отображают значения с явной единицей (`мм`) согласованно с габаритами детали в правой панели и строке состояния (`getDagParamDisplaySpec`, `dagRawToDisplayValue`, `dagDisplayToRawValue` в `src/cad/ui_formatters.ts` и `CadLeftSidebar.tsx`, проверено unit-тестами и в браузере).
- **Компонент**: `src/components/CadLeftSidebar.tsx`, `src/cad/ui_formatters.ts`

---

#### P5-T93 [S]: Устранение начальной вспышки неверного пресета (`spur_gear` → `v8_piston`) и дублирования стартовых API-запросов ✅ DONE
- **Проблема**:
  1. В `src/App.tsx:202, 259` начальное состояние задаётся как `activePreset = 'spur_gear'` и `parts = []`, тогда как стартовый `useEffect` (`src/App.tsx:1923`) загружает `'v8_piston'`. В момент первого рендера пользователь видит мелькание «Шестерня Z=20, m=2.0», «Детали сцены: 0» и «Нет выбранной детали» перед переключением на «Поршень ДВС V8».
  2. В сетевой трассе браузера при открытии страницы зафиксированы двойные параллельные запросы к `/api/rust/status`, `/api/live-sync/scene` и `/api/live-sync/coupled-progress` (последствие двойного монтирования в React StrictMode без `AbortController` / дедупликации).
- **Что сделать**:
  1. Инициализировать `activePreset` в соответствии со стартовым пресетом (`?preset=` или `'v8_piston'`) и избегать рендера несогласованного заголовка до инициализации сцены.
  2. Добавить `AbortController` в `cleanup` стартовых `useEffect` и/или единый дедуплицированный кэш in-flight запросов для `probeWindowsMcpServer` и начальной загрузки Live Sync.
- **Критерии приёмки**:
  - [x] При открытии `/` и `/?view=studio` отсутствует мелькание заголовка `spur_gear` (`resolveInitialPresetId`).
  - [x] При загрузке страницы каждый стартовый endpoint (`/api/rust/status`, `/api/live-sync/scene`, `/api/live-sync/coupled-progress`) опрашивается ровно 1 раз без дублей (подтверждено сетевой трассой браузера и unit-тестом).
- **Компонент**: `src/App.tsx`, `src/cad/native_bridge.ts`

---

#### P5-T94 [S]: Подключение оставшихся пропущенных TS-сьютов (`orbit_camera.test.ts`, `ui_formatters.test.ts`) в `package.json` и CI ✅ DONE
- **Проблема**:
  При аудите директории `src/cad/__tests__/` обнаружено **14** TypeScript тест-сьютов (а не 12, как указано в `P5-T72` и `README.md`): помимо `coupled_sim_stream.test.ts` и `press_simulation.test.ts` (отслеживаются в `P5-T72`), в скрипт `"test"` в `package.json:12` также не включены `src/cad/__tests__/orbit_camera.test.ts` и `src/cad/__tests__/ui_formatters.test.ts`. Они проходят вручную (`23/23` суммарно по всем 4 пропущенным файлам), но не защищают от регрессий в CI.
- **Что сделать**:
  1. Добавить `src/cad/__tests__/orbit_camera.test.ts` и `src/cad/__tests__/ui_formatters.test.ts` (вместе с файлами из `P5-T72`) в скрипт `"test"` в `package.json` либо перейти на единый запуск всех `src/**/*.test.ts` без ручного перечисления.
  2. Актуализировать число TS-сьютов (`15`, с учётом `server_security.test.ts`) в `README.md` и проверках CI.
- **Критерии приёмки**:
  - [x] `npm test` запускает все 15 TypeScript тест-сьютов (`164/164 PASS`).
- **Компонент**: `package.json`, `README.md`

---

#### P5-T95 [S]: Очистка устаревших метаданных (`Rapier3D`, `<html lang="en">`), описаний МКЭ (`TET4`-only) и дополнение `.env.example` ✅ DONE
- **Проблема**:
  1. `index.html:2, 8, 10` и `metadata.json:3` всё ещё упоминают `"Rapier3D kinematics"` (движок `rapier3d` полностью удалён в `P4-T6` и заменён на собственный `f64` DAE-решатель), а атрибут `index.html:2` задан как `lang="en"` при русскоязычном интерфейсе.
  2. В `src/cad/workbenches.ts:27` (подзаголовок вкладки «Нагрузки и МКЭ») и `PRD.md` (§4.3, §8) МКЭ описан как только линейный `TET4` без упоминания `TET10`, пластичности, контакта и `HHT-α` из Фазы 5.
  3. Файл `.env.example` содержит только `GITHUB_TOKEN=`, но не документирует переменные `PORT`, `RUST_MCP_PORT`, `CARGO_TARGET_DIR`, `CARGO_BIN`, используемые в `server.ts`.
- **Что сделать**:
  1. Обновить `index.html` (`lang="ru"`, `<meta name="description">`, `og:description`) и `metadata.json` (`description` — убрать упоминание `Rapier3D`, указать `f64 DAE kinematics` и нелинейный МКЭ `TET10`).
  2. Актуализировать `src/cad/workbenches.ts:27`, `PRD.md` (§4.3, §8) и `.env.example`.
- **Критерии приёмки**:
  - [x] В `index.html`, `metadata.json`, `src/cad/workbenches.ts` и `PRD.md` отсутствуют устаревшие упоминания `Rapier3D` и `TET4`-only, а `.env.example` документирует все поддерживаемые переменные `server.ts`.
- **Компонент**: `index.html`, `metadata.json`, `PRD.md`, `.env.example`, `src/cad/workbenches.ts`

---

#### P5-T96 [S]: Исправление русской локализации UI (опечатка «Кирсча» → «Кирша», склонения в CBO-оптимизаторе и локаль чисел) ✅ DONE
- **Проблема**:
  1. Орфографическая опечатка в фамилии Кирша («Кирсча» вместо «Кирша») в трёх файлах UI: `src/cad/workbenches.ts:64`, `src/components/CadRibbonToolbar.tsx:597`, `src/components/CadRightSidebar.tsx:710`.
  2. Ошибки согласования числительных в CBO-оптимизаторе: `src/components/CadQueryOptimizerPanel.tsx:253` выводит `"1 узлов"`, `"2 узлов"`, а `src/cad/query_optimizer.ts:569, 624, 644, 699-700` — `"Свернуто 2 матричных трансформаций"`, `"Устранено 1 дублирующих/промежуточных 3D CSG-вычитаний; 1 отверстий сгруппированы"`, несмотря на наличие готовой функции `pluralizeRu` в `src/cad/ui_formatters.ts`.
  3. В `src/components/CadStatusBar.tsx:62` используется `totalTriangles.toLocaleString()` без указания локали (`7,264 треуг.` с английской запятой), тогда как правая панель форматирует числа с пробелом (`7 264`).
- **Что сделать**:
  1. Заменить «Кирсча» на «Кирша» во всех трёх UI-файлах.
  2. Использовать `pluralizeRu` для счётчиков узлов, трансформаций, операций и отверстий в `CadQueryOptimizerPanel.tsx` и `query_optimizer.ts`.
  3. Перевести форматирование счётчика треугольников в `CadStatusBar.tsx:62` на `toLocaleString('ru-RU')` (или общий форматтер из `ui_formatters.ts`).
- **Критерии приёмки**:
  - [x] В интерфейсе отсутствуют опечатка «Кирсча», рассогласованные числительные вида «1 узлов» / «1 отверстий» и английские запятые в счётчике треугольников (подтверждено unit-тестами и в браузере).
- **Компонент**: `src/cad/workbenches.ts`, `src/components/CadRibbonToolbar.tsx`, `src/components/CadRightSidebar.tsx`, `src/components/CadQueryOptimizerPanel.tsx`, `src/cad/query_optimizer.ts`, `src/components/CadStatusBar.tsx`

---

#### P5-T97 [L]: Поэтапная декомпозиция монолитного `src/App.tsx` (4 093 строки)
- **Проблема**:
  Файл `src/App.tsx` разросся до 4 093 строк (~142 КБ) и совмещает управление пресетами, Live Sync (SSE/polling), МКЭ-оркестрацию, кинематический цикл, запекание симуляции разрушения, горячие клавиши и оба режима интерфейса («Просмотр» и «Студия»). Высокая связность затрудняет сопровождение и провоцирует регрессии (рассинхронизация состояния, дублирование `useEffect`, расхождения импорта STL как в `P5-T53`).
- **Что сделать**:
  1. Вынести изолированные домены состояния в отдельные хуки (`src/hooks/useLiveSync.ts`, `src/hooks/useDestructionSim.ts`, `src/hooks/useScenePresets.ts`, `src/hooks/useStudioHotkeys.ts`).
  2. Выделить представления `PreviewWindowView` и `StudioIdeView` в отдельные компоненты, сохранив `src/App.tsx` тонким контейнером-оркестратором (< 500 строк).
- **Критерии приёмки**:
  - [ ] `src/App.tsx` сокращён без потери функциональности; все 14 TS тест-сьютов, `npm run lint` и `npm run build` проходят без ошибок.
- **Компонент**: `src/App.tsx`, `src/hooks/`, `src/components/`

---

#### P5-T98 [S]: Бесколлизионная генерация `part.id` при повторной загрузке локального STL в `handleImportStlFile` (`src/App.tsx`, `src/cad/native_bridge.ts`)
- **Проблема**:
  Выявлено при аудите `handleImportStlFile` в `P5-T53`: `buildUploadedStlPart` формирует `partId = fileName.replace(/\.stl$/i, '')`, а `handleImportStlFile` (`src/App.tsx:2729`) добавляет новую деталь через `setParts((prev) => [...prev, newPart])` без проверки уникальности `id` среди `prev`. При повторной загрузке файла с тем же именем в сцене появляются две детали с одинаковым `part.id`, что вызывает коллизии React-ключей и неоднозначность поиска `parts.find(p => p.id === ...)`.
- **Что сделать**:
  1. Передавать существующие идентификаторы (`existingIds`) в `buildUploadedStlPart` (или резолвить уникальный суффикс `partId_2`, `partId_3`, ...) внутри `setParts((prev) => ...)` в `handleImportStlFile`.
  2. Добавить unit-тест в `src/cad/cad_engine.test.ts`.
- **Критерии приёмки**:
  - [ ] Повторный импорт STL с тем же именем файла создаёт уникальный `part.id` без коллизии React-ключей и без затирания существующей детали.
- **Компонент**: `src/App.tsx`, `src/cad/native_bridge.ts`, `src/cad/cad_engine.test.ts`

---

#### P5-T99 [S]: Защита от двойной трансформации Live-Sync деталей с `dag = [stl_import, transform]` без `params.mesh` (`src/App.tsx`, `src/cad/primitives.ts`)
- **Проблема**:
  Выявлено при аудите Live Sync гидратации `stl_import` в `P5-T53`: когда Rust Live Sync передаёт деталь с `mappedDag = [stl_import, transform]` (`src/App.tsx:1575-1587`), маршрут `/api/live-sync/stl/<id>` возвращает уже вычисленную финальную (трансформированную) сетку, а корневой `stl_import` не содержит исходного `params.mesh`. При последующем вызове `onAssignMaterial` или `handleChangeQuality` в Web Studio `evaluateFeatureTree(p.dag, quality, mat.density, p.mesh)` использует уже трансформированный `p.mesh` как базу `stl_import` и повторно применяет `transform`.
- **Что сделать**:
  1. Предотвратить повторное применение узлов `transform`/`cut_hole` поверх уже запечённой Live-Sync сетки при отсутствии исходного `params.mesh` (например, различать флаг уже запечённого Live-Sync меша для пересчёта только плотности в `evaluateFeatureTree` или хранить базовый меш отдельно).
  2. Добавить unit-тест в `src/cad/cad_engine.test.ts`.
- **Критерии приёмки**:
  - [ ] Смена материала или качества тесселяции на Live-Sync детали с `dag = [stl_import (без params.mesh), transform]` масштабирует `mass`/`inertiaTensor` без двойного смещения/поворота сетки.
- **Компонент**: `src/App.tsx`, `src/cad/primitives.ts`, `src/cad/cad_engine.test.ts`

---

#### P5-T100 [S]: Автоматическое булево объединение (`csgUnionMesh`) последовательных аддитивных примитивов (`node_idx >= 1`) в TS `evaluateFeatureTree` (`src/cad/primitives.ts`)
- **Проблема**:
  Выявлено при аудите `evaluateFeatureTree` в `P5-T54`: в соответствии с `PROJECT_CONTEXT.md §4.2` каждый последующий аддитивный узел примитива (`node_idx >= 1`: `box`, `cylinder`, `sphere`, `cone`, `polygon_prism`, `spur_gear`, `revolve`, `wheel_rim`, `helix`) в одном `FeatureTree` должен автоматически объединяться с `currentMesh` через `csg_union`, однако в TS `evaluateFeatureTree` (`src/cad/primitives.ts`) ветки примитивов напрямую перезаписывают `currentMesh = create*Mesh(...)`, отбрасывая предыдущую геометрию детали.
- **Что сделать**:
  1. После создания и локальной трансформации (`position`/`rotation_deg`) примитива в `evaluateFeatureTree` объединять его с существующим `currentMesh` через `csgUnionMesh(currentMesh, primMesh, density)` (с предварительным сбросом `pendingHoles`), когда `currentMesh !== null`.
  2. Добавить unit-тест в `src/cad/cad_engine.test.ts` на многопримитивные детали (например, `box + cylinder` на одном `part_id`).
- **Критерии приёмки**:
  - [ ] Последовательные вызовы `add_feature_primitive` на одном `part_id` объединяют геометрию через `csgUnionMesh` с корректным ростом объёма и габаритов вместо перезаписи `currentMesh`.
- **Компонент**: `src/cad/primitives.ts`, `src/cad/cad_engine.test.ts`

---

#### P5-T101 [S]: Сброс `basePrimitiveNode = null` после `case 'transform'` в `evaluateFeatureTree` (`src/cad/primitives.ts`)
- **Проблема**:
  Выявлено при аудите `evaluateFeatureTree` в `P5-T54`: в ветке `case 'transform'` (`src/cad/primitives.ts`) переменная `basePrimitiveNode` не сбрасывается в `null`, поэтому если за `cylinder` или `polygon_prism` следует `transform`, а затем центрированный `cut_hole` или `cut_helical_groove`, быстрые аналитические ветки (`createRevolveMesh` / `createPolygonPrismMesh`) заново пересоздают нетрансформированный примитив из `basePrimitiveNode.params` и теряют ранее применённую трансформацию.
- **Что сделать**:
  1. Сбрасывать `basePrimitiveNode = null` в `case 'transform'` после применения нетривиальной трансформации (или после любого `transform`), чтобы последующие вырезы не откатывали геометрию к нетрансформированному примитиву.
  2. Добавить unit-тест в `src/cad/cad_engine.test.ts`.
- **Критерии приёмки**:
  - [ ] Цепочка `[cylinder | polygon_prism, transform, cut_hole]` сохраняет трансформированные координаты и габариты детали после выреза.
- **Компонент**: `src/cad/primitives.ts`, `src/cad/cad_engine.test.ts`

---

#### P5-T102 [S]: Unit- и интеграционные тесты самоконтакта (`closest_point_signed_self_contact` и `DeformablePair` с `body_a == body_b` в `HHT-α`)
- **Проблема**:
  Выявлено при рефакторинге `contact.rs` и `dynamics.rs` в `P5-T55`: публичный метод `DeformedSurfaceMesh::closest_point_signed_self_contact` (`crates/mcp-cad-fea/src/contact.rs:1135`, принимающий `SelfContactSearchParams`) и ветки самоконтакта `is_self_contact` (`body_a == body_b`) в `detect_initial_contact_overlaps`, `decay_initial_contact_overlaps_after_step` и `evaluate_dynamic_contacts` (`crates/mcp-cad-fea/src/dynamics.rs`) не имеют ни одного не-`#[ignore]` unit- или интеграционного теста в `mcp-cad-fea` (`contact.rs` не содержит `mod tests`, а тесты `spring_benchmark.rs` помечены `#[ignore]` и не покрывают самоконтакт `DeformablePair`).
- **Что сделать**:
  1. Добавить unit-тесты в `crates/mcp-cad-fea/src/contact.rs`, проверяющие `closest_point_signed_self_contact` (отсев смежных треугольников с вершиной `node`, фильтр по `min_ref_dist`, фильтр противоположных нормалей `max_normal_dot`, корректный знак `signed_dist` при сжатии витков/стенки U-образного профиля).
  2. Добавить быстрый не-`#[ignore]` интеграционный тест самоконтакта (`DeformablePair { body_a: 0, body_b: 0, ... }`) в `crates/mcp-cad-fea/tests/dynamic_hht_tests.rs`, проверяющий предотвращение взаимопроникновения при сближении двух ветвей деформируемого U-профиля или С-скобы и корректный симметричный вес `pass_weight = 0.5`.
- **Критерии приёмки**:
  - [ ] Новые unit- и интеграционный тесты самоконтакта проходят в стандартном `cargo test -p mcp-cad-fea` без `#[ignore]` и при `cargo clippy -p mcp-cad-fea --all-targets -- -D warnings`.
- **Компонент**: `crates/mcp-cad-fea/src/contact.rs`, `crates/mcp-cad-fea/tests/dynamic_hht_tests.rs`

---

#### P5-T103 [S]: Изопараметрическое интегрирование объёма и HRZ-согласованные узловые веса `vol_weights` для `TET10` в `build_simulation_boundary_conditions` (`crates/mcp-cad-fea/src/boundary.rs:3690-3703`)
- **Проблема**:
  Выявлено при аудите `build_simulation_boundary_conditions` в `P5-T56`: для квадратичных сеток `TET10` (`mesh.is_tet10()`) объёмные узловые веса `vol_weights`, используемые для объёмных сил Даламбера/гравитации и проекции инерционной разгрузки, вычисляются по линейному 4-узловому якобиану (`(p1-p0)×(p2-p0)·(p3-p0)/6`) и распределяются равномерно (`vol / 10.0`) между угловыми и серединными узлами вместо учёта криволинейного изопараметрического якобиана `TET10` (4-точечная квадратура Гаусса) и квадратичного HRZ-распределения масс (как в `dynamics.rs`). На криволинейных `TET10`-сетках это завышает долю объёмной нагрузки на угловых узлах и занижает объём искривлённых граничных тетраэдров.
- **Что сделать**:
  1. Заменить расчёт `vol_weights` для `TET10` в `build_simulation_boundary_conditions` (`crates/mcp-cad-fea/src/boundary.rs:3690-3703`) на 4-точечную квадратуру Гаусса по изопараметрическому `TET10` с положительным HRZ-лампированием (или переиспользовать вспомогательную функцию расчёта HRZ-весов `TET10` из `element.rs`/`dynamics.rs`).
  2. Добавить unit-тест в `crates/mcp-cad-fea/src/boundary.rs`, проверяющий точность суммарного объёма, ЦМ и равновесия сил инерционной разгрузки на криволинейной `TET10`-сетке.
- **Критерии приёмки**:
  - [ ] Сумма `vol_weights` на криволинейном `TET10`-цилиндре/сфере точнее воспроизводит аналитический объём тела, все веса строго положительны (`> 0`), а невязка равновесия `build_simulation_boundary_conditions` остаётся `< 1e-11` без регрессии `run_fea_from_simulation` (`P3-T7`).
- **Компонент**: `crates/mcp-cad-fea/src/boundary.rs`

---

#### P5-T104 [S]: Проброс опций `FractureTopologyMode::FaceSplitting` и телеметрии самоконтакта трещин в `bake_coupled_simulation` и `query_simulation_frame` (`coupled_sim.rs`, `mod.rs`, `docs/MCP_API_REFERENCE.md`)
- **Проблема**:
  Выявлено при реализации `P5-T57`: `HhtOptions`, `DynamicBodyFrame` и `DynamicHhtReport` в `crates/mcp-cad-fea/src/dynamics.rs` теперь поддерживают `fracture_topology_mode` (`ElementErosion | FaceSplitting`), `face_split_normal_alignment`, `crack_max_penetration_tol`, `crack_self_contact_friction` и возвращают `total_split_faces`, `max_crack_self_penetration_m`, `split_face_count` и `crack_self_contact_force_n`, однако MCP-инструменты `bake_coupled_simulation` и `query_simulation_frame` (`crates/mcp-cad-server/src/tools/coupled_sim.rs`) используют `HhtOptions::default()` (`ElementErosion`) и не экспонируют новые опции и поля телеметрии в JSON-схеме (`tools/mod.rs`) и `docs/MCP_API_REFERENCE.md`.
- **Что сделать**:
  1. Добавить опциональные входные параметры `fracture_topology_mode` (`"element_erosion" | "face_splitting"`, дефолт `"element_erosion"`), `face_split_normal_alignment` (`[0.0, 1.0]`), `crack_max_penetration_tol` (`> 0`, с учётом `length_unit`) и `crack_self_contact_friction` (`>= 0`) в `BakeCoupledRequest`, `tools/mod.rs` и `tools/coupled_sim.rs` с валидацией `INVALID_ARGUMENT`.
  2. Включить сводные поля `total_split_faces`, `max_crack_self_penetration_m` и покадровые поля `split_face_count`, `max_crack_self_penetration_m`, `crack_self_contact_force_n` в ответы `bake_coupled_simulation` / `query_simulation_frame`, синхронизировать `docs/MCP_API_REFERENCE.md` (§42, §43) и покрыть контрактными тестами.
- **Критерии приёмки**:
  - [ ] `bake_coupled_simulation` и `query_simulation_frame` принимают и возвращают параметры/телеметрию `FaceSplitting`, валидируют невалидные значения и синхронизированы с `docs/MCP_API_REFERENCE.md`.
- **Компонент**: `crates/mcp-cad-server/src/tools/coupled_sim.rs`, `crates/mcp-cad-server/src/tools/mod.rs`, `docs/MCP_API_REFERENCE.md`

---

#### P5-T105 [S]: Синхронизация контрактных тестов и документации с добавленным разделом `'sculpting'` и инструментами `sculpt_stroke` / `subdivide_mesh` (`45 Rust / 33 TS`)
- **Проблема**:
  Выявлено при полном прогоне `npm test` в `P5-T59`: после добавления раздела `'sculpting'` (`src/cad/workbenches.ts:24`, всего 5 разделов вместо 4) и двух инструментов цифрового скульптинга `sculpt_stroke` и `subdivide_mesh` (`src/cad/mcp_dispatcher.ts:266-310` и `crates/mcp-cad-server/src/tools/mod.rs`, всего 33 TS и 45 Rust инструментов) в `src/cad/cad_engine.test.ts` падают 4 контрактных теста (`validates logical Engineering Workbenches...` на строке `509`: `5 !== 4`; `BUG-015` на строке `537`: `33 !== 31`; `BUG-021` на строке `1102`: `33 !== 31`; `P5-T32` на строке `3209`: `45 !== 43`), а `docs/MCP_API_REFERENCE.md`, `src/cad/workbenches.ts:54` (`43 Rust`) и `README.md` не отражают новые инструменты.
- **Что сделать**:
  1. Задокументировать инструменты №44 `sculpt_stroke` и №45 `subdivide_mesh` в `docs/MCP_API_REFERENCE.md` (включая оглавление) и синхронизировать `RUST_MCP_TOOLS_COUNT` / `TS_MCP_TOOLS_COUNT` (`45` / `33`), `DEFAULT_BRIDGE_STATUS.activeToolsCount`, `src/cad/workbenches.ts` и документацию (`README.md`, `PROJECT_CONTEXT.md`).
  2. Обновить ожидания количества воркбенчей (`5`, включая `'sculpting'`) и инструментов (`33 TS` / `45 Rust`) в `src/cad/cad_engine.test.ts:509,537,1102,3209`.
- **Критерии приёмки**:
  - [ ] Все 4 указанных теста в `src/cad/cad_engine.test.ts` проходят, а `docs/MCP_API_REFERENCE.md` и счётчики инструментов согласованы с `crates/mcp-cad-server/src/tools/mod.rs` и `src/cad/mcp_dispatcher.ts`.
- **Компонент**: `src/cad/cad_engine.test.ts`, `src/cad/workbenches.ts`, `docs/MCP_API_REFERENCE.md`, `README.md`

---

#### P5-T106 [S]: Исправление ошибок `tsc --noEmit` в тесте скульптинга `src/cad/__tests__/rust_scene_sync.test.ts:1239,1302`
- **Проблема**:
  Выявлено при прогоне `npm run lint` (`tsc --noEmit`) в `P5-T59`: в файле `src/cad/__tests__/rust_scene_sync.test.ts` присутствуют 2 ошибки компиляции TypeScript:
  1. Строка `1239`: объект `mesh` в `sculptPart` использует устаревшие поля `positions`, `volumeM3`, `massKg`, `surfaceAreaM2` вместо полей `MeshGeometryData` (`vertices`, `volume`, `mass`, `surfaceArea`, `weldedVertexCount`, `isWatertight`, `isManifold`, `eulerCharacteristic`, `eulerGenus`, `centerOfMass`, `inertiaTensor`, `detectedPlanarFaces`).
  2. Строка `1302`: объект конфигурации симуляции приводится через `as DestructionSimConfig` без обязательных полей (`scenarioMode`, `motorRpmLeft`, `motorRpmRight`, `impactTorqueNm` и др.).
- **Что сделать**:
  1. Привести мок `sculptPart.mesh` и `DestructionSimConfig` в `src/cad/__tests__/rust_scene_sync.test.ts:1239-1308` к актуальным типам `MeshGeometryData` и `DestructionSimConfig` из `src/types/cad.ts`.
  2. Убедиться, что `npm run lint` (`tsc --noEmit`) и `npx --yes tsx --test src/cad/__tests__/rust_scene_sync.test.ts` завершаются с `0` ошибок.
- **Критерии приёмки**:
  - [ ] `npm run lint` (`tsc --noEmit`) проходит с 0 ошибок.
- **Компонент**: `src/cad/__tests__/rust_scene_sync.test.ts`

---

#### P5-T107 [S]: Устранение 2 предсуществующих предупреждений `clippy` в коде скульптинга `crates/mcp-cad-server/src/tools/cad.rs:4708,7740`
- **Проблема**:
  Выявлено при прогоне `cargo clippy -p mcp-cad-server --all-targets --no-deps` в `P5-T60`: в ранее добавленном коде скульптинга присутствуют 2 предупреждения `clippy`:
  1. `crates/mcp-cad-server/src/tools/cad.rs:4708`: `clippy::manual_range_contains` (`if !strength.is_finite() || strength < 0.0 || strength > 2.0` вместо `!(0.0..=2.0).contains(&strength)`).
  2. `crates/mcp-cad-server/src/tools/cad.rs:7740` (в тесте `test_sculpt_clay_sphere_subdivide_and_stroke_handlers`): `clippy::unnecessary_mut_passed` (`&mut state` вместо `&state` при вызове `get_feature_tree`).
- **Что сделать**:
  1. Заменить `strength < 0.0 || strength > 2.0` на `!(0.0..=2.0).contains(&strength)` в `sculpt_stroke` (`crates/mcp-cad-server/src/tools/cad.rs:4708`).
  2. Заменить `&mut state` на `&state` в `test_sculpt_clay_sphere_subdivide_and_stroke_handlers` (`crates/mcp-cad-server/src/tools/cad.rs:7740`).
- **Критерии приёмки**:
  - [ ] `cargo clippy -p mcp-cad-server --all-targets --no-deps` не выдаёт предупреждений в `crates/mcp-cad-server/src/tools/cad.rs`.
- **Компонент**: `crates/mcp-cad-server/src/tools/cad.rs`

---

#### P5-T108 [S]: Строгая проверка JSON-типов ненулевых опциональных параметров Фазы 5 и `name` в TS `normalizeMaterialSpec` / `define_material` (`src/cad/materials.ts`, `src/cad/mcp_dispatcher.ts`)
- **Проблема**:
  Выявлено при аудите паритета Rust ↔ TypeScript в `P5-T60`: в `P5-T59` строгий парсер `parseStrictFiniteNumber` был применён только к `hardening_modulus_gpa` в `normalizeMaterialSpec` (`src/cad/materials.ts:437-450`), тогда как остальные опциональные числовые поля (`ultimate_strength_pa`/`mpa`, `hardening_modulus_pa`, `fracture_strain`, `fracture_energy_j_m2`, `friction_coeff` в `src/cad/materials.ts:428-471`) по-прежнему используют `Number(...)` (молча преобразуя `""` → `0`, `true` → `1`), а `name` в `define_material` (`src/cad/mcp_dispatcher.ts:1538`) использует `String(params.name || matId)` (преобразуя числа/булевы значения в строку вместо отклонения нестрокового значения). При наличии активного TS-диспетчера это нарушает паритет с Rust `define_material` (`P5-T60`) (до вывода TS-копии в `P6-T7`/`P6-T8`).
- **Что сделать**:
  1. Распространить `parseStrictFiniteNumber` (отклоняющий нечисловые, пустые строки и булевы значения, а также затенённые алиасы с невалидным типом) на все опциональные параметры Фазы 5 в `normalizeMaterialSpec` (`src/cad/materials.ts`).
  2. Отклонять явные (`!= null`) нестроковые и пустые/пробельные значения `name` в TS `define_material` (`src/cad/mcp_dispatcher.ts`) в паритете с Rust `cad.rs` и покрыть тестом в `src/cad/cad_engine.test.ts`.
- **Критерии приёмки**:
  - [ ] TS `define_material` и `normalizeMaterialSpec` отклоняют нестроковое/пустое `name` и нечисловые ненулевые значения всех опциональных параметров Фазы 5 (включая `""`, `true`, `{}` и затенённые алиасы) вместо молчаливого приведения через `Number`/`String`.
- **Компонент**: `src/cad/materials.ts`, `src/cad/mcp_dispatcher.ts`, `src/cad/cad_engine.test.ts`

---

#### P5-T109 [S]: Устранение предсуществующего предупреждения `clippy::needless_range_loop` в `crates/mcp-cad-core/src/sculpt_dyntopo.rs:1219`
- **Проблема**:
  Выявлено при прогоне `cargo clippy --workspace --all-targets --no-deps` в `P5-T61`: в функции `DynamicSculptMesh::export_compact_buffers` (`crates/mcp-cad-core/src/sculpt_dyntopo.rs:1219`) цикл `for v in 0..v_limit` индексирует `old_to_compact[v]`, вызывая предупреждение `clippy::needless_range_loop`.
- **Что сделать**:
  1. Заменить цикл по индексу в `crates/mcp-cad-core/src/sculpt_dyntopo.rs:1219` на идиоматический итератор по `old_to_compact` (или `self.vert_active` + `enumerate()`).
  2. Подтвердить прохождение `cargo clippy -p mcp-cad-core --all-targets --no-deps -- -D warnings` и `cargo test -p mcp-cad-core` без предупреждений и регрессий.
- **Критерии приёмки**:
  - [ ] `cargo clippy -p mcp-cad-core --all-targets --no-deps -- -D warnings` завершается с `0` предупреждений и ошибок.
- **Компонент**: `crates/mcp-cad-core/src/sculpt_dyntopo.rs`

---

#### P5-T110 [S]: Строгая валидация типов и диапазона `pressure_angle_deg` для `spur_gear` в Rust `add_feature_primitive` и `modify_feature` (`crates/mcp-cad-server/src/tools/cad.rs`)
- **Проблема**:
  Выявлено при аудите родственных обработчиков шестерён в `P5-T62`: в `add_feature_primitive` (`primitive_type == "spur_gear"`, `cad.rs:837-897`) и `modify_feature` (`FeatureOp::AddSpurGear`, `cad.rs:1767-1780`) параметры `pressure_angle_deg`, `module`, `teeth`, `face_width` и опциональные размеры (`bore_radius`, `keyway_*`, `hub_*`) разбираются через `.and_then(|v| v.as_f64())`/`.as_u64()` и не валидируют диапазон `0.0 < pressure_angle_deg < 90.0` (в `primitives.rs:2345` значения вне `(0, 89)` молча откатываются к `20.0°`, а нечисловые переопределения в `modify_feature` молча игнорируются).
- **Что сделать**:
  1. Перевести параметры `spur_gear` в `add_feature_primitive` и `modify_feature` на строгие парсеры (`parse_opt_f64_aliases_strict`, `parse_opt_u64_aliases_strict`) с валидацией `0.0 < pressure_angle_deg < 90.0` (и положительности `module`/`face_width`/`teeth >= 3`), согласовав с `check_gear_strength`.
  2. Добавить unit- и контрактные тесты в `cad.rs` / `mcp_contract_tests.rs`.
- **Критерии приёмки**:
  - [ ] Нечисловые ненулевые переопределения и `pressure_angle_deg <= 0` / `>= 90` в `add_feature_primitive("spur_gear")` и `modify_feature(AddSpurGear)` отклоняются с `ErrorEnvelope` (`code == "INVALID_ARGUMENT"`).
- **Компонент**: `crates/mcp-cad-server/src/tools/cad.rs`, `crates/mcp-cad-server/tests/mcp_contract_tests.rs`

---

#### P5-T111 [S]: Ранняя строгая валидация параметров и пути в Rust `export_stl` (`cad.rs`) и очистка неиспользуемого `tools/export.rs`
- **Проблема**:
  Выявлено при аудите родственного STL-обработчика `cad::export_stl` (`crates/mcp-cad-server/src/tools/cad.rs:2991-3140`) в `P5-T64`:
  1. Проверка безопасности пути `resolve_workspace_path` вызывается только **после** дорогостоящей операции `part.tessellate(&settings)`, `filepath: null` с валидным `file_path` отклоняется как отсутствующий путь, а затенённый пустой `file_path` не проверяется.
  2. Опциональные параметры `binary`, `quality`, `chord_tolerance`, `angular_tolerance_deg` и `max_edge_length` используют мягкий `.and_then(...)` вместо `parse_opt_*_strict`, молча игнорируя невалидные типы (например, `binary: "false"`, `chord_tolerance: "0.1"`).
  3. В `crates/mcp-cad-server/src/tools/` остаётся неподключённый устаревший файл `export.rs` без `mod export;` в `tools/mod.rs`.
- **Что сделать**:
  1. Перевести `export_stl` в `cad.rs` на строгий разбор `filepath`/`file_path`, `binary`, `quality`, `chord_tolerance`, `angular_tolerance_deg`, `max_edge_length` и выполнять `resolve_workspace_path` до `part.tessellate(&settings)`.
  2. Удалить или заархивировать неиспользуемый `crates/mcp-cad-server/src/tools/export.rs`, покрыв `export_stl` unit- и контрактными тестами.
- **Критерии приёмки**:
  - [ ] Невалидные по типу/пустые аргументы и пути вне sandbox в `export_stl` отклоняются с `INVALID_ARGUMENT` до тесселяции сетки, без регрессии `part.revision` и `P2-T24`.
- **Компонент**: `crates/mcp-cad-server/src/tools/cad.rs`, `crates/mcp-cad-server/src/tools/export.rs`, `crates/mcp-cad-server/tests/mcp_contract_tests.rs`

---

#### P5-T112 [S]: Защита `boolean_difference` с `params.tool_mesh` в `R3` и реальный AABB в `getBaseBoundingHalfExtents` (`src/cad/query_optimizer.ts`)
- **Проблема**:
  Выявлено при аудите `src/cad/query_optimizer.ts` в ходе `P5-T67`:
  1. В `buildRuleOptimizedPlan` (`src/cad/query_optimizer.ts:659-665`) правило `R3_DEMORGAN_CSG_BATCH` при наличии любого узла `cut_hole` (`hasCutHole = true`) безусловно удаляет **все** узлы `boolean_difference`, включая те, которые содержат реальный буфер `params.tool_mesh` (независимое 3D CSG-вычитание другой детали, а не фиктивный маркер из `AI_UNOPTIMIZED_SCENARIOS`).
  2. Функция `getBaseBoundingHalfExtents` (`src/cad/query_optimizer.ts:310-337`) возвращает жёстко зашитый полугабарит `[0.25, 0.25, 0.25]` для `stl_import`, `cone`, `revolve`, `spur_gear`, `wheel_rim` и `helix` вместо чтения `params.mesh.boundingBox` или аналитических размеров примитива, из-за чего правило `R2_AABB_DEAD_OP_CULLING` может ошибочно удалить валидные отверстия на крупных деталях (`> 0.5 м`).
- **Что сделать**:
  1. В `buildRuleOptimizedPlan` пропускать в `R3` только маркерные `boolean_difference` без `params.tool_mesh` (сохраняя CSG-узлы с реальным `tool_mesh`).
  2. В `getBaseBoundingHalfExtents` вычислять полугабариты из `params.mesh.boundingBox` (для `stl_import`) и параметров `cone` / `revolve` / `spur_gear` / `wheel_rim` / `helix`, и добавить unit-тест в `src/cad/cad_engine.test.ts`.
- **Критерии приёмки**:
  - [ ] `optimizeCadFeatureTree` не удаляет `boolean_difference` с реальным `params.tool_mesh` при наличии `cut_hole` и не отбрасывает валидные отверстия в крупных `stl_import`/параметрических деталях (`> 0.5 м`).
- **Компонент**: `src/cad/query_optimizer.ts`, `src/cad/cad_engine.test.ts`

---

#### P5-T113 [S]: Оценка `equivalenceVerified` по сохранению `isWatertight` относительно `meshBefore` в `optimizeCadFeatureTree` (`src/cad/query_optimizer.ts:924-927`)
- **Проблема**:
  Выявлено при добавлении теста CSG-оптимизации в `P5-T67`: в `optimizeCadFeatureTree` (`src/cad/query_optimizer.ts:924-927`) флаг `equivalenceVerified` требует строго `meshAfter.isWatertight === true`, даже если исходная сетка до оптимизации уже имела `meshBefore.isWatertight === false` (например, после TS BSP CSG `boolean_difference` / `boolean_union` из-за T-junctions в `csg_bsp.ts`). В результате корректная и геометрически тождественная оптимизация (`volumeDeltaPct === 0`, `genusAfter === genusBefore`) помечается как `equivalenceVerified: false`.
- **Что сделать**:
  1. В `optimizeCadFeatureTree` (`src/cad/query_optimizer.ts:924-927`) проверять `(!meshBefore.isWatertight || meshAfter.isWatertight)` (не допускать регрессии герметичности для герметичных входов, не бракуя эквивалентные планы для исходно негерметичных BSP-сеток).
  2. Добавить проверку `equivalenceVerified === true` для `boolean_difference` + `transform` в `src/cad/cad_engine.test.ts`.
- **Критерии приёмки**:
  - [ ] `equivalenceVerified` равен `true` при сохранении объёма (`< 2%`), рода Эйлера и отсутствии деградации `isWatertight` относительно `meshBefore`.
- **Компонент**: `src/cad/query_optimizer.ts`, `src/cad/cad_engine.test.ts`

---

### Фаза 6: Устранение двойного движка TS → Rust (Single Source of Truth)

> **Цель Фазы 6 (реализация ADR-001):**  
> Полностью убрать дублирование вычислительного CAD/CSG/FEA/Physics/Optimizer/MCP-ядра между Rust (`crates/mcp-cad-*`, ~105 тыс. строк) и TypeScript (`src/cad/*.ts`, ~17,3 тыс. строк вычислительного кода + ~6,4 тыс. строк тестов TS-движка). После завершения Фазы 6 вся геометрия, топология, расчёты МКЭ, кинематика, оптимизация DAG и 43 MCP-инструмента выполняются исключительно в нативном Rust-сервере, а Web Studio остаётся тонким Three.js/React-клиентом поверх HTTP/Binary/SSE API.  
> **Задел, уже выполненный в Rust:** реестр материалов с короткими алиасами и `borosilicate_glass` (`crates/mcp-cad-core/src/material.rs`), `candidate_plans` в CBO-оптимизаторе (`crates/mcp-cad-core/src/query_optimizer.rs`), нативные маршруты `/api/coupled-sim/*` и `/api/live/*` (`crates/mcp-cad-server/src/sse.rs`).

---

#### P6-T1 [M]: Расширение HTTP/Binary/SSE API в `crates/mcp-cad-server` и прокси `server.ts` для Thin Web UI
- **Проблема**:
  В `crates/mcp-cad-server/src/sse.rs` сейчас реализованы только MCP (`/sse`, `/message`), Live STL (`/api/live/scene`, `/api/live/part/:part_id`) и эндпоинты связанного расчёта `/api/coupled-sim/*`. Веб-интерфейс не может отказаться от TS-движка, пока Rust-сервер не отдаёт напрямую вершинные буферы меша, поверхностные поля МКЭ, покадровый шаг физики, полный снимок состояния и поток событий мутаций.
- **Что сделать**:
  1. Реализовать в `crates/mcp-cad-server/src/sse.rs` (с соблюдением CORS-политики из `P5-T90` и path sandbox из `P5-T89`) маршруты:
     - `GET /api/state` — снимок метаданных сцены (детали с DAG, метриками, диагностикой, материалы из `MaterialRegistry`, шарниры, сводка последнего МКЭ и статус физики);
     - `GET /api/events` — SSE-рассылка событий `state_changed` при любых мутациях `EngineState` (как из UI, так и от внешних MCP-агентов);
     - `GET /api/parts/:part_id/mesh` — бинарный ответ (`application/octet-stream`) с упакованными буферами `positions (f32)`, `normals (f32)`, `indices (u32)` и `boundary_edge_positions (f32)` для `CadViewport3D.tsx`;
     - `GET /api/parts/:part_id/fea-field` — проекция узловых напряжений фон Мизеса и векторов перемещений `TetrahedralMesh` (`TET4`/`TET10`) на вершины поверхностного `TriangleMesh` детали + сводка `FeaReport`;
     - `POST /api/physics/step` и `GET /api/physics/trajectory` — покадровый шаг `f64` DAE-решателя и получение записанных кадров траектории;
     - `POST /api/parts/import-stl-bytes` — импорт бинарного/ASCII STL напрямую из байтового тела HTTP-запроса браузера (`<input type="file">`).
  2. Проксировать новые маршруты `/api/state`, `/api/events`, `/api/parts/*`, `/api/physics/*` в `server.ts` с валидацией параметров (`isSafeId`) и обновить клиентский мост `src/cad/native_bridge.ts` (десериализация бинарных буферов меша и FEA-полей).
  3. Добавить интеграционные тесты новых HTTP/SSE/Binary маршрутов в `crates/mcp-cad-server/tests/`.
- **Критерии приёмки**:
  - [ ] Все 6 новых групп маршрутов работают на Rust-сервере и через `server.ts`, отдают валидные бинарные буферы меша/FEA-полей и пушат SSE-событие в `/api/events` после мутации через `POST /api/mcp`.
  - [ ] `cargo test -p mcp-cad-server` и `cargo clippy -p mcp-cad-server --all-targets --no-deps` проходят без регрессий.
- **Компонент**: `crates/mcp-cad-server/src/sse.rs`, `crates/mcp-cad-server/tests/`, `server.ts`, `src/cad/native_bridge.ts`

---

#### P6-T2 [M]: Перевод моделирования, DAG, CSG, пресетов и STL I/O в Web Studio на Rust API (отказ от `primitives.ts` и `csg_bsp.ts`)
- **Проблема**:
  `src/App.tsx` и модальные окна создания фич напрямую импортируют `createBoxMesh`, `createCylinderMesh`, `createSpurGearMesh`, `createLightbulbRevolveMesh`, `evaluateFeatureTree`, `exportMeshToStlBinary`, `parseStlBuffer` из `src/cad/primitives.ts` (4 147 строк), который в свою очередь тянет `src/cad/csg_bsp.ts` (449 строк). В результате интерактивное моделирование в браузере выполняется на устаревшей TS-копии ядра без улучшений топологии и CSG из Rust.
- **Что сделать**:
  1. Перевести все операции моделирования в `src/App.tsx` (создание примитивов, `cut_hole`, `cut_helical_groove`, булевы операции, правка параметров и переключение узлов DAG, трансформация, смена качества тесселяции, назначение материала) на вызовы Rust `/api/mcp` с последующей загрузкой геометрии из `GET /api/parts/:id/mesh`.
  2. Перевести все параметрические пресеты сцены (`v8_piston`, `spur_gear`, `hex_nut_m10`, `twist_drill`, `wheel_rim`, `lightbulb_e27`, сборочные пресеты) на декларативные пакеты команд Rust MCP (`batch_cad_operations` / `create_part` + `add_feature_primitive` / `revolve`), убрав TS-генераторы геометрии.
  3. Перевести браузерный импорт/экспорт STL на `POST /api/parts/import-stl-bytes` и `GET /api/stl/:partId`.
  4. Подключить подписку UI на `GET /api/events` для автоматического обновления сцены при мутациях.
- **Критерии приёмки**:
  - [ ] `src/App.tsx` и все компоненты `src/components/*` не содержат импортов из `src/cad/primitives.ts` и `src/cad/csg_bsp.ts`.
  - [ ] Все пресеты, правки DAG, булевы операции и STL import/export выполняются на Rust-сервере и корректно рендерятся в `CadViewport3D.tsx`.
- **Компонент**: `src/App.tsx`, `src/cad/native_bridge.ts`, `src/components/`

---

#### P6-T3 [M]: Перевод линейного/нелинейного МКЭ и тепловой карты напряжений во вьюпорте на Rust API (отказ от `fea_solver.ts`)
- **Проблема**:
  В `src/App.tsx:938, 2861` расчёт прочности вызывает `runLinearFeaSolver` из `src/cad/fea_solver.ts` (903 строки), который строит грубую регулярную `TET4`-сетку по габаритному боксу (игнорируя отверстия и криволинейную геометрию), тогда как в Rust уже реализован высокоточный решатель `TET10` + `fe_snap` с проверкой баланса реакций и сеточной сходимости.
- **Что сделать**:
  1. Заменить вызовы `runLinearFeaSolver` в `src/App.tsx` на асинхронный вызов Rust MCP `run_fea_analysis` с маппингом пресетов граничных условий из `src/cad/workbenches.ts` (`FEA_QUICK_LOAD_PRESETS`, включая пластину Кирша, консоль, вал и т.д.) в контракт Rust `fixed_faces` / `loads`.
  2. Загружать поверхностные поля `vertex_stress_mpa` и `vertex_displacements_m` из `GET /api/parts/:id/fea-field` для цветовой карты фон Мизеса и слайдера деформации `deformScale` в `CadViewport3D.tsx`.
  3. Отображать расширенную диагностику Rust `FeaReport` (порядок элементов `TET10`, баланс реакций, `confidence`, качество сетки) в правой панели инспектора.
- **Критерии приёмки**:
  - [ ] `src/App.tsx` больше не импортирует `src/cad/fea_solver.ts`.
  - [ ] Расчёт МКЭ и тепловая карта напряжений/деформаций во вьюпорте полностью работают поверх Rust `run_fea_analysis` + `/api/parts/:id/fea-field`.
- **Компонент**: `src/App.tsx`, `src/cad/workbenches.ts`, `src/cad/native_bridge.ts`, `src/components/CadRightSidebar.tsx`

---

#### P6-T4 [M]: Перевод интерактивной кинематики и анализа механизмов в Web Studio на Rust `f64` DAE-решатель (отказ от `kinematics.ts`)
- **Проблема**:
  `src/App.tsx:2158, 3161` использует покадровый шаг `stepKinematicsAssembly` из `src/cad/kinematics.ts` (2 629 строк), а `mcp_dispatcher.ts` дублирует `analyzeMechanism`, `checkInterference`, `sweepJoint` и `runPhysicsSimulationTrajectory` поверх захардкоженных формул по именам деталей вместо реального `f64` DAE-решателя в `crates/mcp-cad-physics`.
- **Что сделать**:
  1. Перевести кнопку Play / покадровый шаг кинематики в `src/App.tsx` на серверный `POST /api/physics/step` (либо предрасчёт и потоковое воспроизведение через `run_physics_simulation` + `GET /api/physics/trajectory`) с синхронизацией поз тел из Rust.
  2. Перевести создание шарниров (`create_joint`), настройку моторов (`set_joint_motor`), анализ степеней свободы (`analyze_mechanism`), проверку интерференции (`check_interference`) и развёртку хода (`sweep_joint`) на прямые вызовы Rust MCP.
- **Критерии приёмки**:
  - [ ] `src/App.tsx` и UI-компоненты не импортируют `src/cad/kinematics.ts`.
  - [ ] Интерактивное воспроизведение кинематических сборок (шестерни, кривошипно-шатунный механизм, призматический ход) и диагностика механизмов работают через Rust `mcp-cad-physics`.
- **Компонент**: `src/App.tsx`, `src/cad/native_bridge.ts`, `src/components/CadLeftSidebar.tsx`

---

#### P6-T5 [M]: Перевод CBO Query Optimizer и MCP Tool Runner на Rust MCP (отказ от `query_optimizer.ts` и `mcp_dispatcher.ts`)
- **Проблема**:
  Панель оптимизатора (`CadQueryOptimizerPanel.tsx`) вызывает TS-оптимизатор `src/cad/query_optimizer.ts` (979 строк), а панель MCP Tool Runner (`CadRightSidebar.tsx`) и `src/App.tsx:2906` работают через `src/cad/mcp_dispatcher.ts` (2 614 строк), который содержит только ~30 инструментов вместо 43 в Rust и имеет расхождения в схемах параметров/ответов.
- **Что сделать**:
  1. Перевести `CadQueryOptimizerPanel.tsx` на вызов Rust MCP `optimize_feature_tree` (используя уже реализованные в `crates/mcp-cad-core/src/query_optimizer.rs` правила `R1..R5` и `candidate_plans`), а демонстрационные сценарии `AI_UNOPTIMIZED_SCENARIOS` вынести в тонкий конфиг декларативных MCP-пакетов без вычислительной логики.
  2. Перевести `CadRightSidebar.tsx` (MCP Tool Runner) на динамическое получение списка и схем всех 43 инструментов через `tools/list` Rust-сервера (с опциональными UI-метаданными категорий/примеров параметров) и выполнение через `POST /api/mcp` с последующей синхронизацией сцены.
  3. Удалить прямой вызов `executeMcpToolOnEngineState` из `src/App.tsx` и `CadRightSidebar.tsx`.
- **Критерии приёмки**:
  - [ ] В MCP Tool Runner доступны и исполняются все 43 инструмента Rust-сервера без локального TS-диспетчера.
  - [ ] Query Optimizer в UI показывает реальные планы (`Naive` / `RBO` / `CBO`) и применяет оптимизацию DAG непосредственно на Rust-сервере.
- **Компонент**: `src/App.tsx`, `src/components/CadQueryOptimizerPanel.tsx`, `src/components/CadRightSidebar.tsx`, `src/cad/native_bridge.ts`

---

#### P6-T6 [M]: Полный перевод симуляции разрушения и пресса на Rust Coupled `HHT-α` (отказ от `destruction_engine.ts` и `press_simulation.ts`)
- **Проблема**:
  Хотя расчёт разрушения уже умеет вызываться на Rust-сервере через `bakeNativeCoupledSimulation` (`/api/coupled-sim/*`), в `src/App.tsx:1684, 2382, 2587` всё ещё подключены два тяжёлых TS-фолбэк-солвера — `src/cad/destruction_engine.ts` (2 886 строк) и `src/cad/press_simulation.ts` (2 648 строк, включая `buildDestructionCacheFromLivePhysics`), которые дублируют механику пресса, контакта и разрушения с принципиально более низкой точностью.
- **Что сделать**:
  1. Вынести чистые UI-утилиты (`formatCacheBytes`, `DEFAULT_DESTRUCTION_CONFIG`, `getPresetDestructionConfig`, `exportDestructionCacheSummaryJson`) в лёгкий клиентский модуль (`src/cad/destruction_ui_config.ts`).
  2. Убрать из `src/App.tsx` вызовы `bakeDestructionCacheSync`, `bakeDestructionCacheAsync` и `buildDestructionCacheFromLivePhysics`, оставив единый конвейер запекания и потокового воспроизведения через Rust `/api/coupled-sim/*` и Live Sync (`coupled-sim` / `coupled-progress`).
  3. При недоступности локального Rust-сервера явно отображать статус подключения и подсказку запуска `mcp-cad-server` в `CadDestructionPanel.tsx` вместо скрытого фолбэка на TS-аппроксимацию.
- **Критерии приёмки**:
  - [ ] `src/App.tsx`, `CadDestructionPanel.tsx` и `CadDestructionTimeline.tsx` не импортируют `src/cad/destruction_engine.ts` и `src/cad/press_simulation.ts`.
  - [ ] Запекание, отмена, стриминг кадров и воспроизведение разрушения/пресса работают исключительно на базе Rust Coupled `HHT-α`.
- **Компонент**: `src/App.tsx`, `src/components/CadDestructionPanel.tsx`, `src/components/CadDestructionTimeline.tsx`, `src/cad/`

---

#### P6-T7 [S]: Унификация каталога материалов и перевод `bench/run_benchmark.ts` на Rust MCP
- **Проблема**:
  1. `src/cad/materials.ts` (503 строки) дублирует физические свойства, валидацию и нормализацию материалов из `crates/mcp-cad-core/src/material.rs` (1 164 строки).
  2. Скрипт бенчмарка `bench/run_benchmark.ts:7` импортирует `executeMcpToolOnEngineState` из `src/cad/mcp_dispatcher.ts` и прогоняет задачи против TS-копии, блокируя удаление `mcp_dispatcher.ts`.
- **Что сделать**:
  1. Загружать физические характеристики и пользовательские материалы из Rust `MaterialRegistry` (через `GET /api/state`), сократив `src/cad/materials.ts` до тонкой PBR-таблицы отображения для Three.js (`colorHex`, `roughness`, `metalness`, UI-категория) и маппинга по каноническим ID.
  2. Перевести `bench/run_benchmark.ts` на выполнение задач через Rust `mcp-cad-server` (`POST /api/mcp` или `stdio` JSON-RPC) в паритете с `crates/mcp-cad-server/tests/bench_suite.rs`.
- **Критерии приёмки**:
  - [ ] `bench/run_benchmark.ts` не импортирует модули из `src/cad/` и успешно запускается против Rust `mcp-cad-server`.
  - [ ] Физические параметры материалов во всём UI поступают из Rust `MaterialRegistry` без расхождений с сервером.
- **Компонент**: `src/cad/materials.ts`, `bench/run_benchmark.ts`, `src/App.tsx`

---

#### P6-T8 [M]: Удаление дублирующих модулей `src/cad/*.ts`, консолидация тестов и актуализация документации
- **Проблема**:
  После перевода UI и бенчмарка на Rust-сервер в репозитории останутся ~17,3 тыс. строк неиспользуемого вычислительного TS-кода и ~6,4 тыс. строк тестов TS-движка, а также ряд открытых задач бэклога, относящихся исключительно к исправлению TS-дубликата.
- **Что сделать**:
  1. Удалить дублирующие вычислительные файлы: `src/cad/primitives.ts`, `src/cad/csg_bsp.ts`, `src/cad/fea_solver.ts`, `src/cad/kinematics.ts`, `src/cad/query_optimizer.ts`, `src/cad/mcp_dispatcher.ts`, `src/cad/destruction_engine.ts`, `src/cad/press_simulation.ts`.
  2. Проверить покрытие уникальных регрессионных сценариев в `crates/mcp-cad-*/tests/`, после чего удалить тесты удалённых TS-движков (`analyze_mechanism.test.ts`, `destruction_engine.test.ts`, `helix_primitive.test.ts`, `press_simulation.test.ts`) и сократить `src/cad/cad_engine.test.ts` (плюс `src/server/__tests__/server_security.test.ts`) до тестов тонкого клиентского слоя (`native_bridge`, `live_sync_adapter`, `coupled_sim_stream`, `rust_scene_sync`, `field_colormaps`, `orbit_camera`, `ortho_views`, `ui_formatters`, `workbenches`, `server_security`).
  3. Закрыть как `SUPERSEDED` (неактуальные после удаления TS-движка) задачи бэклога, касавшиеся исключительно TS-копии (`P5-T53`, `P5-T54`, `P5-T59`, `P5-T67`, `P5-T70`, `P5-T73`, `P5-T74`, `P5-T76`, `P5-T80`, `P5-T81`), обновив `package.json`, `docs/MIGRATION_TS_TO_RUST.md`, `PROJECT_CONTEXT.md` и `README.md`.
- **Критерии приёмки**:
  - [ ] В `src/cad/` не осталось вычислительных дубликатов Rust-движка; присутствуют только клиентский транспорт, адаптеры данных, Three.js-утилиты камеры/цветовых карт и UI-конфигурации.
  - [ ] `cargo test --workspace`, `cargo clippy --workspace --all-targets -- -D warnings`, `npm test`, `npm run lint` и `npm run build` проходят с 0 ошибок.
- **Компонент**: `src/cad/`, `src/server/__tests__/`, `package.json`, `TASKS.md`, `docs/MIGRATION_TS_TO_RUST.md`, `PROJECT_CONTEXT.md`, `README.md`

---

## 3. Архивный реестр выполненных задач (Completed Tasks P0–P5)

Все архитектурные решения и результаты этих задач интегрированы в [`PROJECT_CONTEXT.md`](PROJECT_CONTEXT.md) (раздел 5), а подробные протоколы верификации сохранены в [`docs/agent_tasks/`](docs/agent_tasks/).

| ID | Фаза | Краткое содержание выполненной задачи | Раздел в `PROJECT_CONTEXT.md` | Отчёт |
|---|---|---|---|---|
| **P0-T1** | P0 Foundation | Исправление ориентации торцевых крышек (`cylinder`, `cone`, `spur_gear`, `wheel_rim`) | §5.6 | [`P0-T1-report.md`](docs/agent_tasks/P0-T1-report.md) |
| **P0-T2** | P0 Foundation | Параметрический суит геометрических и топологических инвариантов всех примитивов (`primitive_invariants.rs`) | §5.6, §7 | [`P0-T2-report.md`](docs/agent_tasks/P0-T2-report.md) |
| **P0-T3** | P0 Foundation | Триаж каскадных и остаточных падений тестов после P0-T1 (`docs/TRIAGE_AFTER_P0T1.md`) | §5.6 | [`P0-T3-report.md`](docs/agent_tasks/P0-T3-report.md) |
| **P0-T4** | P0 Foundation | Контракт ошибок выполнения инструментов (`result.isError = true`) и адаптация теста `BUG-016` | §5.3 | [`P0-T4-report.md`](docs/agent_tasks/P0-T4-report.md) |
| **P0-T5** | P0 Foundation | Устранение игольчатых треугольников на крышках частичного `revolve` (Штейнер + Делоне + Папп) | §5.6 | [`P0-T5-report.md`](docs/agent_tasks/P0-T5-report.md) |
| **P0-T6** | P0 Foundation | Устранение игольчатых треугольников на конических фасках `polygon_prism` (2-к-1 разрежение колец) | §5.6 | [`P0-T6-report.md`](docs/agent_tasks/P0-T6-report.md) |
| **P0-T7** | P0 Foundation | Двухфазная постобработка качества BSP-CSG (`optimize_csg_mesh_quality`) и суит `csg_invariants.rs` | §5.6 | [`P0-T7-report.md`](docs/agent_tasks/P0-T7-report.md) |
| **P0-T8** | P0 Foundation | Настройка CI (`.github/workflows/ci.yml`), `rust-toolchain.toml` (`1.91`), `Dockerfile` и маркировка `qa/` | §2, §7 | [`P0-T8-report.md`](docs/agent_tasks/P0-T8-report.md) |
| **P0-T9** | P0 Foundation | Верификация эквивалентности (`validate_mesh`, `genus`, $\Delta V \le 1\%$) и правило `R4` в Query Optimizer | §5.6 | [`P0-T9-report.md`](docs/agent_tasks/P0-T9-report.md) |
| **P0-T10** | P0 Foundation | Качество сетки примитивов на краевых параметрах (снятие всех 5 `known_bug_*` в `primitive_invariants.rs`) | §5.6 | [`P0-T10-report.md`](docs/agent_tasks/P0-T10-report.md) |
| **P0-T11** | P0 Foundation | Запрет создания шарнира на детали без геометрии и самосоединения `part_a == part_b` в `create_joint` | §5.5 | [`P0-T11-report.md`](docs/agent_tasks/P0-T11-report.md) |
| **P0-T12** | P0 Foundation | Полное устранение предупреждений `cargo clippy --workspace --all-targets -- -D warnings` и блокирующий гейт CI | §7 | [`P0-T12-report.md`](docs/agent_tasks/P0-T12-report.md) |
| **P1-T1** | P1 Architecture | Инвентаризация и план миграции `TS -> Rust Single Source of Truth` (`docs/MIGRATION_TS_TO_RUST.md`) | §5.7 | [`P1-T1-report.md`](docs/agent_tasks/P1-T1-report.md) |
| **P1-T2** | P1 Architecture | Честный бенчмарк 15 задач против нативного Rust-сервера (`bench_suite.rs`, `docs/BENCH_BASELINE_RUST.md`) | §5.7 | [`P1-T2-report.md`](docs/agent_tasks/P1-T2-report.md) |
| **P1-T3** | P1 Architecture | ADR-0001 выбора ядра и спайки `spikes/manifold_rust` (`v0.19.2`) + `spikes/monstertruck_brep` (`v0.4.1`) | §5.7 | [`P1-T3-report.md`](docs/agent_tasks/P1-T3-report.md) |
| **P1-T4** | P1 Architecture | Пакет задач миграции геометрического ядра `P1-K1..P1-K6` (`agent_prompts/P1_kernel_migration.md`) | §5.7 | [`P1-T4-report.md`](docs/agent_tasks/P1-T4-report.md) |
| **P2-T1** | P2 Contract | Аудит единиц измерения во всех инструментах и константах ядра (`docs/UNITS.md`, `[DECISION-UNITS-1]`) | §5.1 | [`P2-T1-report.md`](docs/agent_tasks/P2-T1-report.md) |
| **P2-T2** | P2 Contract | Внедрение контракта единиц (`length_unit = "mm"`, инструмент №29 `set_units`, `units`, `warnings`) | §5.1 | [`P2-T2-report.md`](docs/agent_tasks/P2-T2-report.md) |
| **P2-T3** | P2 Contract | Структурированные ошибки `ErrorEnvelope` / `ErrorBody` (36 кодов, `param`, `hint`, `details`) | §5.3 | [`P2-T3-report.md`](docs/agent_tasks/P2-T3-report.md) |
| **P2-T4** | P2 Contract | Транзакционное сохранение и загрузка проектов (`save_project` №30, `load_project` №31, `schema_version = "1.0.0"`) | §5.5 | [`P2-T4-report.md`](docs/agent_tasks/P2-T4-report.md) |
| **P2-T5** | P2 Contract | Архитектура топологического именования граней (`docs/FACE_NAMING_DESIGN.md`, `[DECISION-FACES-1..4]`) | §5.2 | [`P2-T5-report.md`](docs/agent_tasks/P2-T5-report.md) |
| **P2-T6** | P2 Contract | Реализация `face_ids` и `faces: Vec<FaceInfo>` для примитивов и фильтрации `FaceSelector` в `query_part_geometry` | §4.1, §5.2 | [`P2-T6-report.md`](docs/agent_tasks/P2-T6-report.md) |
| **P2-T7** | P2 Contract | Сквозное сохранение именованных граней через BSP-CSG (`merge_csg_face_registries`), `cut_hole` и `transform_part` | §5.2 | [`P2-T7-report.md`](docs/agent_tasks/P2-T7-report.md) |
| **P2-T8** | P2 Contract | Граничные условия МКЭ (`fixed`, `loads`: сила, давление, момент) по именованным граням `FaceSelector` | §4.3, §5.2 | [`P2-T8-report.md`](docs/agent_tasks/P2-T8-report.md) |
| **P2-T9** | P2 Contract | Слой инженерных требований (`set_requirements` №32, `check_requirements` №33, `auto_check`, `Part::revision`) | §5.4 | [`P2-T9-report.md`](docs/agent_tasks/P2-T9-report.md) |
| **P2-T10** | P2 Contract | Руководство `docs/AGENT_GUIDE.md`, `initialize.instructions` и инструмент сводки №34 `get_scene_summary` | §5.8, §8 | [`P2-T10-report.md`](docs/agent_tasks/P2-T10-report.md) |
| **P2-T11** | P2 Contract | Строгая валидация конечности `target_velocity` и неотрицательности `max_force >= 0` в `set_joint_motor` | §5.3 | [`P2-T11-report.md`](docs/agent_tasks/P2-T11-report.md) |
| **P2-T12** | P2 Contract | Транзакционный откат `physics_world` в `batch_cad_operations` и сохранение `!part.is_fixed` | §5.5 | [`P2-T12-report.md`](docs/agent_tasks/P2-T12-report.md) |
| **P2-T13** | P2 Contract | Пользовательский `joint_id` в `create_joint`, `"through": true` в `cut_hole`, `inner_radius` в `revolve` и алиасы материалов | §4.2, §8 | [`P2-T13-report.md`](docs/agent_tasks/P2-T13-report.md) |
| **P2-T14** | P2 Contract | Учёт явных `segments`/`sectors`/`stacks` в `dag.rs` и связности/относительного допуска в `inspect_geometry` | §5.2 | [`P2-T14-report.md`](docs/agent_tasks/P2-T14-report.md) |
| **P2-T15** | P2 Contract | Защита от паники `f64::clamp` на малых колёсах (`safe_clamp`) и исправление оси мотора `Prismatic` (`LinX`) | §5.5, §5.6 | [`P2-T15-report.md`](docs/agent_tasks/P2-T15-report.md) |
| **P2-T16** | P2 Contract | Строгая валидация `fixed_faces` и `applied_forces` в `run_fea_analysis` и сварка вершин `weld_vertices` по 27 ячейкам | §5.3 | [`P2-T16-report.md`](docs/agent_tasks/P2-T16-report.md) |
| **P2-T17** | P2 Contract | Транзакционность `record.motor` при отказе `apply_motor` и запрет мотора на `CadJointType::Gear` | §5.5 | [`P2-T17-report.md`](docs/agent_tasks/P2-T17-report.md) |
| **P2-T18** | P2 Contract | Метод `PhysicsWorld::update_part_collider`: обновление коллайдера и массы детали без потери привязанных шарниров | §5.5 | [`P2-T18-report.md`](docs/agent_tasks/P2-T18-report.md) |
| **P2-T19** | P2 Contract | Транзакционный откат `modify_feature` при ошибке `rebuild()` и авто-выравнивание `start_z` по `min_z` в `cut_helical_groove` | §4.2, §5.5 | [`P2-T19-report.md`](docs/agent_tasks/P2-T19-report.md) |
| **P2-T20** | P2 Contract | Синхронизация аналитической модели стоимости `estimate_dag_cost` с явными `segments` и углом дуги `angle_deg` | §5.6 | [`P2-T20-report.md`](docs/agent_tasks/P2-T20-report.md) |
| **P2-T21** | P2 Contract | Проброс `wheel_rim_diameter_m` в `check_scale_sanity` при `modify_feature` и вывод `limits` шарниров в `get_scene_summary` | §5.1, §8 | [`P2-T21-report.md`](docs/agent_tasks/P2-T21-report.md) |
| **P2-T22** | P2 Contract | Валидация `teeth_a`/`teeth_b`, `ratio` и осей `axis_a`/`axis_b` для `Gear` и `step_size_ms > 0` в `run_physics_simulation` | §5.3 | [`P2-T22-report.md`](docs/agent_tasks/P2-T22-report.md) |
| **P2-T23** | P2 Contract | Защита зарезервированных ID `"ground"`/`"world"`, нормализация регистра в `create_joint` и устранение sliver на малом ободе | §4.3, §5.6 | [`P2-T23-report.md`](docs/agent_tasks/P2-T23-report.md) |
| **P2-T24** | P2 Contract | Предотвращение ложного устаревания (`STALE`) результатов FEA (`part.revision`) при вызове `export_stl` и `tessellate_part` | §5.4 | [`P2-T24-report.md`](docs/agent_tasks/P2-T24-report.md) |
| **P2-T25** | P2 Contract | Точный радиус $N$-угольника и учёт `rotation_deg` в `estimate_primitive_aabb`, очистка `seen_holes` на барьерах в `R2`/`R3` | §5.6 | [`P2-T25-report.md`](docs/agent_tasks/P2-T25-report.md) |
| **P2-T26** | P2 Contract | Вывод `revision`, `bounding_box`, `volume`, `warnings` и учёт `length_unit` в `boolean_*` и `limits`/`axis`/`ratio` в `load_project` | §5.1, §8 | [`P2-T26-report.md`](docs/agent_tasks/P2-T26-report.md) |
| **P2-T27** | P2 Contract | Вывод `fea_revision`/`stale` в `get_simulation_metrics_json` и защита от холостого инкремента `part.revision` в `optimize_feature_tree` | §5.4 | [`P2-T27-report.md`](docs/agent_tasks/P2-T27-report.md) |
| **P2-T28** | P2 Contract | Остановка поиска соосного отверстия на барьерных узлах в `R4`, проталкивание сдвига в `AddSpurGear`/`AddWheelRim` в `R1` и соосность в `R5` | §5.6 | [`P2-T28-report.md`](docs/agent_tasks/P2-T28-report.md) |
| **P2-T29** | P2 Contract | Поддержка `length_unit` в `list_parts` и вывод `axis`/`axis_a`/`axis_b` для `CadJointType::Gear` в `get_scene_summary` | §5.1, §8 | [`P2-T29-report.md`](docs/agent_tasks/P2-T29-report.md) |
| **P2-T30** | P2 Contract | Поддержка `file_path`/`part_id`/`is_fixed` и регистрация в `physics_world` в `import_stl`, учёт `resp["length_unit"]` в `auto_check` | §5.1, §5.5 | [`P2-T30-report.md`](docs/agent_tasks/P2-T30-report.md) |
| **P2-T31** | P2 Contract | Разбиение вычитаний по барьерным узлах в `R3`, оценка AABB для `AddSpurGear`/`AddWheelRim` и ветка `BspUnionJoin` в `estimate_dag_cost` | §5.6 | [`P2-T31-report.md`](docs/agent_tasks/P2-T31-report.md) |
| **P2-T32** | P2 Contract | Схема `length_unit` и `part_id`/`revision` в `get_feature_tree` и `validate_mesh`, масштабирование `gravity` в `get_simulation_metrics_json` | §5.1, §8 | [`P2-T32-report.md`](docs/agent_tasks/P2-T32-report.md) |
| **P2-T33** | P2 Contract | Узел `FeatureOp::ImportedMesh` и `ensure_imported_mesh_in_dag()` для трансформации и CSG на импортированных STL-деталях | §4.2, §5.5 | [`P2-T33-report.md`](docs/agent_tasks/P2-T33-report.md) |
| **P2-T34** | P2 Contract | Масштабирование вершин и метаданных граней меш-операндов (`Boolean*Mesh`, `ImportedMesh`) в `get_feature_tree` | §5.1 | [`P2-T34-report.md`](docs/agent_tasks/P2-T34-report.md) |
| **P2-T35** | P2 Contract | Вывод `part_id`, `bounding_box`, `volume` (`depth`/`through` в `cut_hole`, `feature_id` в `modify_feature`) во всех мутациях DAG | §8 | [`P2-T35-report.md`](docs/agent_tasks/P2-T35-report.md) |
| **P2-T36** | P2 Contract | Масштабирование `logical_plan.dag`, `physical_plan.dag` и `candidate_plans[i].dag` в `optimize_feature_tree`, `part_id`/`deleted_part_id` в `delete_part` и точность `f64` в `PhysicsWorld::gravity()` | §5.1, §8 | [`P2-T36-report.md`](docs/agent_tasks/P2-T36-report.md) |
| **P2-T37** | P2 Contract / Antigravity UX | Автономный запуск нативного 3D-окна WGPU в `open_preview_window` из `stdio`-сессии (фоновый спавн `--stl`) без отказа `"status": "headless"` | §5.8, §8 | [`P2-T37-report.md`](docs/agent_tasks/P2-T37-report.md) |
| **P2-T38** | P2 Contract / Antigravity UX | Разделение фатальных ошибок топологии (`FAIL`) и предупреждений о микро-гранях (`warnings` / `sliver_triangles`) в `validate_mesh`, добавление `strict_slivers`, `is_valid_solid` и `fea_ready` | §5.6, §8 | [`P2-T38-report.md`](docs/agent_tasks/P2-T38-report.md) |
| **P2-T39** | P2 Contract / Antigravity UX | Устранение геометрической неопределённости в `initialize.instructions`, `AGENT_GUIDE.md`, `SKILL.md` и `tools/mod.rs` (таблица привязок примитивов, авто-`csg_union` в DAG, спец-инструменты и `GUI vs Headless`) | §4.1, §5.8 | [`P2-T39-report.md`](docs/agent_tasks/P2-T39-report.md) |
| **P2-T40** | P2 Contract | Сохранение `scope: "scene"` / `part_id: null` в `check_requirements` при 1 детали в сцене и вызов `attach_auto_check_if_enabled` в `delete_part` | §5.4, §8 | [`P2-T40-report.md`](docs/agent_tasks/P2-T40-report.md) |
| **P3-T1** | P3 Calculation | Базовая точность FEA: эталонные задачи (`fea_benchmarks.rs`, `docs/FEA_ACCURACY.md`: осевое растяжение, консоль, пластина Кирша/Петерсона, цилиндр Ламе, трещотка регрессии) | §7 | [`P3-T1-report.md`](docs/agent_tasks/P3-T1-report.md) |
| **P3-T2** | P3 Calculation | Предполётная проверка `validate_mesh` (`MESH_INVALID`), баланс реакций опор ($\sum R + \sum F$), зона сингулярности заделки, блок `diagnostics` и поле `confidence` в `FeaReport` / `run_fea_analysis` | §4.3, §7, §8 | [`P3-T2-report.md`](docs/agent_tasks/P3-T2-report.md) |
| **P3-T3** | P3 Calculation | Оценка сеточной сходимости в результате FEA (`convergence_study: true`, `levels`, `max_seconds`, `accuracy`, экстраполяция Ричардсона, детекция насыщения сетки 60 ячеек и ступенчатого концентратора на криволинейной границе) | §4.3, §7, §8 | [`P3-T3-report.md`](docs/agent_tasks/P3-T3-report.md) |
| **P3-T4** | P3 Calculation | Квадратичный 10-узловой тетраэдр `TET10` (`Tet10Element`, 4-точечная квадратура Гаусса 2-го порядка, `to_tet10()`, `element_order: 1 \| 2` в `run_fea_analysis`, снижение ошибки прогиба консоли на `Medium` с `20.14%` до `0.25%`) | §4.3, §7, §8 | [`P3-T4-report.md`](docs/agent_tasks/P3-T4-report.md) |
| **P3-T5** | P3 Calculation | Архитектурное решение `ADR-0002` и прототип `spikes/fe_snap/` (снаппинг граничных узлов МКЭ на CAD-поверхность с барьером $J_s \ge 0.06$ и квадратичным проецированием `TET10`) | §4.3 | [`P3-T5-report.md`](docs/agent_tasks/P3-T5-report.md) |
| **P3-T6** | P3 Calculation | Извлечение пиковых динамических нагрузок, моментов заделки и ускорений из симуляции (`get_part_load_cases` №35, `extract_part_load_case`, баланс Даламбера и III закон Ньютона в локальной СК детали) | §4.4, §7, §8 | [`P3-T6-report.md`](docs/agent_tasks/P3-T6-report.md) |
| **P3-T7** | P3 Calculation | Квазистатический расчёт прочности по нагрузкам из симуляции (`run_fea_from_simulation` №36: распределение сил и моментов шарниров парой сил, объёмные силы инерции Даламбера, минимальная 6-DOF опора `3-2-1`, блок `source`) | §4.3, §7, §8 | [`P3-T7-report.md`](docs/agent_tasks/P3-T7-report.md) |
| **P3-T8** | P3 Calculation | Аналитическая проверка прочности зубьев шестерён по Льюису (с фактором Барта $K_v$) и контактных напряжений питтинга по Герцу / AGMA (`check_gear_strength` №37) | §7, §8 | [`P3-T8-report.md`](docs/agent_tasks/P3-T8-report.md) |
| **P3-T9** | P3 Calculation | Анализ степеней свободы и заклинивания механизма по формуле Чебышёва–Грюблера–Кутцбаха и SVD матрицы Якоби связей (`analyze_mechanism` №38, требование `mechanism_dof`) | §4.4, §5.4, §7, §8 | [`P3-T9-report.md`](docs/agent_tasks/P3-T9-report.md) |
| **P3-T10** | P3 Calculation | Детекция статической интерференции и зазоров (`check_interference` №39, требование `no_interference`) и пошаговая развёртка хода шарниров (`sweep_joint` №40) | §4.3, §5.4, §7, §8 | [`P3-T10-report.md`](docs/agent_tasks/P3-T10-report.md) |
| **P3-T11** | P3 Calculation | Водонепроницаемость (`is_watertight = true`, `genus = 1`) и полное устранение игольчатых граней (`0.00% < 5°`) в `cut_helical_groove` на гайке М10 (`T08_hex_nut_m10`) и спиральном сверле с конической вершиной | §4.2, §5.6, §7 | [`P3-T11-report.md`](docs/agent_tasks/P3-T11-report.md) |
| **P3-T12** | P3 Calculation | Устранение открытых рёбер BSP-CSG на составной фланцевой втулке (`union + difference`) и учёт `connected_components` в формуле рода Эйлера–Пуанкаре $g = (2k - \chi)/2$ (`diagnostics.rs`) | §5.6, §7 | [`P3-T12-report.md`](docs/agent_tasks/P3-T12-report.md) |
| **P3-T13** | P3 Calculation | Аудит и подтверждение отсутствия предупреждений `cargo clippy --workspace --all-targets -- -D warnings` на `rustc 1.91.1` в `mcp-cad-core` и `mcp-cad-server` (`EarClippedTriangle`, `metrics.rs`, `cad.rs`, `physics.rs`) | §7 | [`P3-T13-report.md`](docs/agent_tasks/P3-T13-report.md) |
| **P3-T14** | P3 Calculation | Проверка и подтверждение синхронизации длины (`1569` симв.) и всех обязательных токенов `P2-T10`/`P2-T39` в `AGENT_INSTRUCTIONS` (`protocol.rs:173`) с прохождением `test_mcp_initialize` и `test_mcp_p2_t10_initialize_instructions_and_tool_descriptions_contract` | §5.8, §7 | [`P3-T14-report.md`](docs/agent_tasks/P3-T14-report.md) |
| **P3-T15** | P3 Calculation | Атрибуция избыточных связей по шарнирам (`redundant_joint_ids` через leave-one-joint-out SVD), диагностика упоров `limits` (`joints_at_limits`, `motor_blocked`, двусторонняя блокировка при нулевом диапазоне `[c, c]`) и синхронизация TS-зеркала/схемы в `analyze_mechanism` | §4.3, §7, §8 | [`P3-T15-report.md`](docs/agent_tasks/P3-T15-report.md) |
| **P3-T16** | P3 Calculation | Итеративный многотельный решатель замкнутых кинематических цепей (`ClosedLoopSolver` с SVD и continuation sub-stepping) и детекция геометрического заклинивания (`lockup_step`, `lockup_value`, `max_closure_residual`) в `sweep_joint` с зеркалом в TypeScript | §4.3, §7, §8 | [`P3-T16-report.md`](docs/agent_tasks/P3-T16-report.md) |
| **P3-T17** | P3 Calculation | Поддержка смещённых с оси `Z` и наклонённых/повёрнутых заготовок в `cut_helical_groove` (и смежных соосных операциях `try_cut_coaxial_through_bore`, `try_union_coaxial_cone`) через локальную СК симметрии (`detect_coaxial_workpiece_frame`, `execute_coaxial_in_local_frame`, `apply_rot_and_shift`, `default_helical_start_z`) | §5.6, §7, §8 | [`P3-T17-report.md`](docs/agent_tasks/P3-T17-report.md) |
| **P3-T18** | P3 Calculation | Актуализация инициализации `TriangleMesh::new(vertices, indices)` в изолированном спайке `spikes/manifold_rust/src/main.rs:170` после добавления полей `face_ids` и `faces` (`P2-T6`) | §5.7, §7 | [`P3-T18-report.md`](docs/agent_tasks/P3-T18-report.md) |
| **P3-T19** | P3 Calculation | Актуализация проверки `min_clearance_step` в `test_p3_t10_sweep_joint_hinged_arm_hitting_fixed_wall` (`Some(78)` на `[0°, 90°]`, `Some(27)` на `[0°, 60°]`) и синхронизация `&& interferingPairs.length === 0` в TS-ветке `sweepJoint` | §4.3, §7 | [`P3-T19-report.md`](docs/agent_tasks/P3-T19-report.md) |
| **P3-T20** | P3 Contract | Актуализация контрактного теста `test_mcp_open_preview_window` (`status: "empty"` на пустой сцене/детали без фич, контролируемый headless-сценарий при `MCP_CAD_DISABLE_GUI_SPAWN=1` и cleanup временного STL) | §7, §8 | [`P3-T20-report.md`](docs/agent_tasks/P3-T20-report.md) |
| **P3-T21** | P3 Calculation | Актуализация инициализации `TriangleMesh::new(vertices, indices)` в изолированном спайке `spikes/monstertruck_brep/src/main.rs:60` после добавления полей `face_ids` и `faces` (`P2-T6`) | §5.7, §7 | [`P3-T21-report.md`](docs/agent_tasks/P3-T21-report.md) |
| **P3-T22** | P0 Hygiene | Восстановление `rust-toolchain.toml` (`1.91`), актуализация `.github/workflows/ci.yml`, восстановление и адаптация `src/cad/cad_engine.test.ts` (`37/37` + `15/15` в `analyze_mechanism.test.ts`), добавление `npm test` в `package.json` и синхронизация `README.md` / `PROJECT_CONTEXT.md` | §2, §7 | [`P3-T22-report.md`](docs/agent_tasks/P3-T22-report.md) |
| **P3-T23** | P3 Testing | Общий потокобезопасный `OffscreenRenderer::shared()` (`WGPU_INIT_LOCK` + `render_lock`), автоотключение GUI-спавна и временный STL для тестовых бинарников в `open_preview_window`, RAII-изоляция `qa_wide_scan` во временный каталог (`QaDirGuard`), снятие `-- --test-threads=1` в CI и `README.md` (`135/135 PASS` многопоточно) | §7 | [`P3-T23-report.md`](docs/agent_tasks/P3-T23-report.md) |
| **P3-T24** | P2 Docs / CI | Синхронизация счётчиков и таблиц инструментов (`40` Rust / `31` TS) в `README.md`, `docs/{CLAUDE_DESKTOP_SETUP,ANTIGRAVITY_SETUP,ARCHITECTURE,MCP_API_REFERENCE}.md`, TS/UI (`native_bridge.ts`, `workbenches.ts`, `App.tsx`, `CadRightSidebar.tsx`) и скриптах запуска, обновление `BUG-021`, синхронизация и фиксация `package-lock.json` для `npm ci` (`cache: "npm"` в CI) | §7, §8 | [`P3-T24-report.md`](docs/agent_tasks/P3-T24-report.md) |
| **P4-T0** | P4 Blueprints | 41-й MCP-инструмент `apply_recipe` (`flanged_bushing`, `stepped_shaft`, `gear_transmission`) с транзакционным откатом, `validate_mesh`, `length_unit`, `auto_check` и полной синхронизацией счётчиков/документации (`41` Rust / `31` TS) | §7, §8 | [`P4-T0-report.md`](docs/agent_tasks/P4-T0-report.md) |
| **P4-T1** | P4 Physics DAE | Архитектурное решение `ADR-004` (`docs/DECISIONS.md`) и прототип собственного многотельного решателя DAE/LCP в `f64` (`dae_prototype.rs`: `DirectKktIndex2Projection` vs `PgsBaumgarte` vs `Rapier3D` на 4 эталонах против аналитики) | §4.4, §5.7 | [`P4-T1-report.md`](docs/agent_tasks/P4-T1-report.md) |
| **P4-T2** | P4 Physics DAE | Собственная модель твёрдого тела `RigidBody` (`f64`), точный тензор инерции `MassProperties` из замкнутой сетки `Part` с учётом полостей и геометрические коллайдеры `ColliderShape` (`BodyRegistry`, `ColliderRegistry`, `0` импортов `rapier3d` в `rigid_body.rs`) | §4.3, §5.5, §7 | [`P4-T2-report.md`](docs/agent_tasks/P4-T2-report.md) |
| **P4-T3** | P4 Physics DAE | Собственный многотельный решатель ограничений и динамики в `f64` (`solver.rs`: Ньютон–Эйлер + KKT/Box-LCP, моторы, упоры `limits`, замкнутые контуры $\Phi(q)=0$ и связанное ограничение `Gear` с передачей момента; `0` импортов `rapier3d` в `solver.rs`, `joint.rs`, `simulator.rs`) | §4.3, §5.5, §7 | [`P4-T3-report.md`](docs/agent_tasks/P4-T3-report.md) |
| **P4-T4** | P4 Physics DAE | Собственный `f64`-конвейер коллизий (`collision.rs`: Sweep-and-Prune AABB, `TriMeshBvh`, аналитика + GJK/EPA + планарное клиппирование для всех 6 `ColliderType`) и изотропный конусный контактный решатель Кулона $\|\boldsymbol{\gamma}_t\|_2 \le \mu\gamma_n$ с событиями `CollisionRecord` | §4.3, §5.5, §7 | [`P4-T4-report.md`](docs/agent_tasks/P4-T4-report.md) |
| **P4-T5** | P4 Physics DAE | Прямое извлечение точных реакций шарниров $\boldsymbol{\lambda}$ из KKT-решателя `f64` (`Pinned KKT Re-solve` для `MotorConfig` и `limits`, точный перенос реакций на `part_b` для `Prismatic` и `Gear`, удаление 280-строчного декодера импульсов `Rapier3D`) | §4.3, §4.4, §7 | [`P4-T5-report.md`](docs/agent_tasks/P4-T5-report.md) |
| **P4-T6** | P4 Physics DAE | Полное удаление `rapier3d` из `Cargo.toml`/`Cargo.lock`, методы `part_body_handle`/`joint_handle` в `PhysicsWorld`, очистка `f32`-приведений в `mcp-cad-server` и синхронизация UI веб-студии (`src/`) с `f64` DAE-решателем | §3, §4.3, §7 | [`P4-T6-report.md`](docs/agent_tasks/P4-T6-report.md) |
| **P4-T7** | P4 Physics Verification | Неявный среднеточечный Lie–Poisson предиктор для $SO(3)$-вращения (`solver.rs`), эталонная верификация `f64` DAE-решателя (`344/344` Rust, `53/53` TS, `0` warnings `clippy`) и финальная синхронизация всей проектной документации (`PRD.md`, `PROJECT_CONTEXT.md`, `ARCHITECTURE.md`, `PROGRESS.md`, `MCP_API_REFERENCE.md`, `README.md`, `CHANGELOG.md`) | §2, §4.3, §7 | [`P4-T7-report.md`](docs/agent_tasks/P4-T7-report.md) |
| **P4-T8** | P4 Physics DAE | Защита `ClosedLoopSolver` (`simulator.rs`, `rotation_vector`) от `NaN` в `Rotation3::scaled_axis()` при $\operatorname{tr}(R) > 3.0$ и $\operatorname{tr}(R) < -1.0$ через `atan2(sin_t, cos_t)` с `clamp(-1.0, 1.0)` и unit-тесты `simulator::tests` | §4.3, §7 | [`P4-T8-report.md`](docs/agent_tasks/P4-T8-report.md) |
| **P4-T9** | P4 Core Hygiene | Синхронизация `Part::mesh()` (`&self.mesh`), инвалидация кэша в `Part::mesh_mut()`, проверка `*cached == self.mesh` в `Part::tessellate()` и упрощение `MassProperties::from_part` | §5.5, §7 | [`P4-T9-report.md`](docs/agent_tasks/P4-T9-report.md) |
| **P4-T10** | P4 Testing | Стабилизация `test_p3_t10_benchmark_check_interference_10_parts_45_pairs` (`physics_tests.rs`): замена wall-clock порога `< 250.0 ms` на детерминированные структурные/аналитические проверки broad-phase/CSG, `std::hint::black_box` и защитный предел `< 5000.0 ms` | §7 | [`P4-T10-report.md`](docs/agent_tasks/P4-T10-report.md) |
| **P5-T1** | P5 High-Accuracy FEM | Архитектурное решение `ADR-005` (`docs/DECISIONS.md`) и расширение модели материалов (`material.rs`, `materials.ts`, `cad.ts`, `define_material`) параметрами $J_2$-пластичности, упрочнения, разрушения, трения, валидацией инвариантов, обратной совместимостью сериализации и пресетом `borosilicate_glass` | §3, §8 | [`P5-T1-report.md`](docs/agent_tasks/P5-T1-report.md) |
| **P5-T2** | P5 High-Accuracy FEM | Гранично-согласованная сетка `TET10` (`conforming_mesh.rs`: 2:1 octree без висячих узлов, `fe_snap` с барьером $J_s \ge 0.06$, проецирование серединных узлов `TET10` с контролем $\det J > 0$ в точках Гаусса, 6-точечное интегрирование давления на гранях `T6`, локальное сгущение и `accuracy_mode = "high"` в `run_fea_analysis`/`run_fea_from_simulation`): Кирш/Петерсон `3.04%`, Ламе `7.75%`, шестерня RMS `-74.2%` | §4.3, §5.7 | [`P5-T2-report.md`](docs/agent_tasks/P5-T2-report.md) |
| **P5-T3** | P5 High-Accuracy FEM | Нелинейный упруго-пластический Co-Rotated FEM решатель (`elasticity.rs`, `element.rs`, `solver.rs`, `result.rs`, `lib.rs`): $J_2$ фон Мизеса `Radial Return Mapping` (`Linear`/`PowerLaw`/`Saturation`), согласованный касательный модуль $\mathbf{C}^{\text{ep}}$, полярное разложение $\mathbf{F}=\mathbf{R}\mathbf{U}$ на $SO(3)$ для `TET4`/`TET10`, инкрементальный Ньютон–Рафсон с line search, плавным снятием реакций `springback` и адаптивной бисекцией: поворот $90^\circ$/$180^\circ$ `0.000e0 Pa`, одноосный цикл `0.000%`, пластический шарнир $M_p/M_y = 1.5671$ (`4.47%`) и `springback` `0.25%` | §4.3, §7 | [`P5-T3-report.md`](docs/agent_tasks/P5-T3-report.md) |
| **P5-T4** | P5 High-Accuracy FEM | Физический контакт деформируемых тел `Augmented Lagrangian` / `Mortar` с трением Кулона (`collision.rs`, `solver.rs`, `boundary.rs`, `contact.rs`): пятно контакта Герца ($p_0$ `2.84%`, $a$ `1.11%`), `stick`/`slip` Кулона (`0.000%`/`0.005%`), эвольвентное зацепление шестерён с проникновением `1.677e-8 м`, `TET10` Mortar (`0.000%`) | §4.3, §7 | [`P5-T4-report.md`](docs/agent_tasks/P5-T4-report.md) |
| **P5-T5** | P5 High-Accuracy FEM | Локальное разрушение на базе МКЭ (`damage.rs`, `fracture.rs`, `contact.rs`, `rigid_body.rs`, `simulator.rs`): регуляризация Бажанта $G_f/h_e$, Райс–Трейси + Бао–Вежбицкий ($-1/3$) и Ренкин ($\sigma_1$), `ElementErosion` и `FaceSplitting`, выделение 2-многообразных осколков с сохранением массы/импульса $\le 1.8\times 10^{-15}$ и спавном в `PhysicsWorld` | §4.3, §7 | [`P5-T5-report.md`](docs/agent_tasks/P5-T5-report.md) |
| **P5-T6** | P5 High-Accuracy FEM | Неявный динамический интегратор `HHT-α` (`sparse_solver.rs`, `dynamics.rs`, `simulator.rs`, `coupled_sim.rs`, `sse.rs`): `Consistent`/`HRZ Lumped` массы для `TET4`/`TET10`, `rayon` сборка, `RCM SparseLdlt` + `IC(0)-PCG`/`SSOR-PCG`, адаптивная бисекция, 100 периодов без CFL ($\le 0.5\%$), MCP-инструменты №42 `bake_coupled_simulation` и №43 `query_simulation_frame`, HTTP/SSE кэш кадров и отмена джоб | §4.3, §7, §8 | [`P5-T6-report.md`](docs/agent_tasks/P5-T6-report.md) |
| **P5-T7** | P5 High-Accuracy FEM | Визуализация реальных деформаций (`1×`/`5×`/`20×`), вершинных карт $\sigma_{vM}$ (с маркером $\sigma_y$) / $\bar{\varepsilon}_p$ / $D$, локальных сколов, 4-серийного баланса энергий ($E_k, E_e, E_p, E_f$), журнала физических событий и индикатора решателя (`Rust FEM f64` vs `Web Local Preview`) в 3D-вьюпорте, таймлайне и `mcp-cad-viewer` | §4.3, §7 | [`P5-T7-report.md`](docs/agent_tasks/P5-T7-report.md) |
| **P5-T8** | P5 Verification | Единый верификационный пакет точности Фазы 5 (`phase5_verification_suite.rs`: 5/5 PASS; `physics_tests::test_p5_t8_*`: 1/1 PASS — цикл `0.0000%`, шарнир `4.24%`, Герц `2.84%`/`1.11%`, зуб ISO 6336-3 `1.89%`/`Δxy = 0.10 мм`, 3-режимное столкновение шестерён + `HHT-α` + `f64` DAE) и отчёт `docs/PHYSICS_FEA_ACCURACY.md` | §3, §4.3, §7 | [`P5-T8-report.md`](docs/agent_tasks/P5-T8-report.md) |
| **P5-T9** | P5 Headless / Viewer | Реальный Pure-Rust программный CPU-растеризатор (`software.rs`, `OffscreenBackend::Wgpu \| SoftwareCpu` в `offscreen.rs`, `ADR-003`) с автоматическим переключением при отсутствии GPU и Vulkan Lavapipe (`mcp-cad-viewer`: `14/14 PASS`) | §4.3, §7 | [`P5-T9-report.md`](docs/agent_tasks/P5-T9-report.md) |
| **P5-T10** | P5 Contract Hygiene | Динамическая синхронизация `UNKNOWN_MATERIAL` / `MATERIAL_NOT_FOUND` (`builtin_material_ids()` на базе `OnceLock` + `MaterialRegistry::new()`) и распознавание сообщений `not found in registry` от `create_part` / `import_stl` / `load_project` (`error::tests`: `21/21 PASS`) | §5.3, §7 | [`P5-T10-report.md`](docs/agent_tasks/P5-T10-report.md) |
| **P5-T11** | P5 Materials Parity | Разделение сталей `steel_structural_aisi1020` ($\sigma_y = 250\text{ МПа}$) и `steel_carbon_aisi1045` / `steel_1045` ($\sigma_y = 350\text{ МПа}$) на 10 канонических пресетов в Rust и TypeScript с двусторонними кросс-тестами паритета | §3, §7 | [`P5-T11-report.md`](docs/agent_tasks/P5-T11-report.md) |
| **P5-T12** | P5 High-Accuracy FEM | Согласованное поверхностное интегрирование распределённой силы `T3`/`T6` (`t6_consistent_area_weights`, `integrate_conforming_surface_force`) в `AabbFaceForce` и `SurfaceTrianglesForce` (`boundary.rs`: однородность `< 1e-6`) | §4.3, §7 | [`P5-T12-report.md`](docs/agent_tasks/P5-T12-report.md) |
| **P5-T13** | P5 High-Accuracy FEM | Адаптивная бисекция шага с откатом `SessionSnapshot` и поддержка `FractureTopologyMode::FaceSplitting` в многотельном контактном решателе (`contact.rs`, `fracture.rs`) с нулевой потерей массы | §4.3, §7 | [`P5-T13-report.md`](docs/agent_tasks/P5-T13-report.md) |
| **P5-T14** | P5 High-Accuracy FEM | Автоматическая передача шарниров и моторов (`Revolute`, `Prismatic`, `Fixed`, `Gear`) из `PhysicsWorld` в динамический интегратор `HHT-α` и `bake_coupled_simulation` (`dynamics.rs`, `solver.rs`, `coupled_sim.rs`) | §4.3, §4.4, §7 | [`P5-T14-report.md`](docs/agent_tasks/P5-T14-report.md) |
| **P5-T15** | P5 Viewer / Bridge | Передача полной внешней поверхностной сетки МКЭ (`surface_positions_m`, `surface_reference_positions_m`, `surface_indices`, `surface_node_indices`) и кэшированной геометрии отделившихся фрагментов (`GET /api/coupled-sim/fragments/:sim_id`) из `query_simulation_frame` во фронтенд-рендерер (`coupled_sim.rs`, `sse.rs`, `field_colormaps.ts`, `CadViewport3D.tsx`) | §4.3, §7, §8 | [`P5-T15-report.md`](docs/agent_tasks/P5-T15-report.md) |
| **P5-T16** | P5 Core Geometry | Гладкая трохоидальная/круговая корневая галтель по ISO 53 ($\rho_{fP} = 0.38\,m$) в `create_spur_gear_with_settings` (`primitives.rs`: верификация `TET10 + fe_snap` против ISO 6336-3 с ошибкой `4.02% <= 8.0%`) | §4.1, §4.3, §7 | [`P5-T16-report.md`](docs/agent_tasks/P5-T16-report.md) |
| **P5-T17** | P5 Contract / Tests | Актуализация `test_save_and_load_roundtrip` (`project.rs:682`, динамический подсчёт `MaterialRegistry::new().list().len() + 1 == 11`) и `unit_keywords` (`"pascal"`, `"j/m²"`, `"j/m^2"` в `mcp_contract_tests.rs`, `152/152 PASS` в `mcp-cad-server`) | §7 | [`P5-T17-report.md`](docs/agent_tasks/P5-T17-report.md) |
| **P5-T18** | P5 Contract Hygiene | Валидация неизвестных `material` и `mating_material` в `check_gear_strength` (`tools/cad.rs`) с возвратом `UNKNOWN_MATERIAL` при отсутствии полного переопределения механических свойств | §5.3, §7, §8 | [`P5-T18-report.md`](docs/agent_tasks/P5-T18-report.md) |
| **P5-T19** | P5 Contract / Docs | Актуализация перечня всех 10 встроенных материалов в схеме `create_part` (`tools/mod.rs:26, 36`) и `docs/MCP_API_REFERENCE.md` (добавлены `steel_carbon_aisi1045` и `borosilicate_glass`, исправлен алиас `steel_1020`) | §3, §8 | [`P5-T19-report.md`](docs/agent_tasks/P5-T19-report.md) |
| **P5-T20** | P5 Web UI | Подсветка активного материала в `CadLeftSidebar.tsx:501` с учётом алиасов и канонических Rust-ID через `activeMaterial?.id === mat.id` | §3, §7 | [`P5-T20-report.md`](docs/agent_tasks/P5-T20-report.md) |
| **P5-T21** | P5 High-Accuracy FEM | Согласованное `T3`/`T6`-интегрирование линейного поля усилий в `NeumannLoad::SurfaceTrianglesMoment` (`boundary.rs`: `t6_consistent_area_and_first_moments` + `T6_DUNAVANT_GP6`, $3\times 3$ тензор инерции, `integrate_conforming_surface_moment`, статика `< 1e-12`, чистый изгиб и кручение `TET4`/`TET10`) | §4.3, §7 | [`P5-T21-report.md`](docs/agent_tasks/P5-T21-report.md) |
| **P5-T22** | P5 High-Accuracy FEM | Ограничение повторного невыровненного расщепления граней и односторонний Augmented Lagrangian самоконтакт берегов внутренних трещин в `FractureTopologyMode::FaceSplitting` (`fracture.rs`, `contact.rs`, `local_fracture_tests.rs`: нулевое растяжение, равновесие по III закону Ньютона, смыкание без взаимопроникновения при одно- и многотельном изгибе/сжатии, `mass_eroded_kg == 0.0`, стабилизация `Benchmark 5(c)`) | §4.3, §7 | [`P5-T22-report.md`](docs/agent_tasks/P5-T22-report.md) |
| **P5-T23** | P5 High-Accuracy FEM | Подавление нефизического контактного удара в $t=0$ на грубых беззазорных сетках (`InitialContactOverlapMode::Offset \| RampIn \| Strict`, диагностическое событие `"initial_contact_overlap"`), симметризованная геометрическая жёсткость вращающихся `Revolute` RBE2-ступиц и автоактивация `include_geometric_stiffness` (`dynamics.rs`, `lib.rs`, `dynamic_hht_tests.rs`: беззазорная пара `create_spur_gear`, конечные разности $K_{\text{eff},\theta\theta}$, высоконапряжённая ступица $\sigma_{vM}/E > 3\%$) | §4.3, §7 | [`P5-T23-report.md`](docs/agent_tasks/P5-T23-report.md) |
| **P5-T24** | P5 Contract / Docs | Синхронизация единиц всех конститутивных параметров Фазы 5 в верхнеуровневом `description` инструмента `define_material` и добавление опционального алиаса `hardening_modulus_gpa` (`tools/mod.rs`, `tools/cad.rs`, `docs/MCP_API_REFERENCE.md`, `SKILL.md`: возврат `properties.hardening_modulus_gpa`, unit- и JSON-RPC контрактные тесты) | §7, §8 | [`P5-T24-report.md`](docs/agent_tasks/P5-T24-report.md) |
| **P5-T25** | P5 Contract / Docs | Документирование `youngs_modulus_gpa` (`GPa`) и `poissons_ratio` (безразмерный в `(-1.0, 0.5)`) в JSON-схеме и `description` инструмента `check_gear_strength` (`tools/mod.rs`) и `docs/MCP_API_REFERENCE.md` §37 + контрактные тесты в `mcp_contract_tests.rs` и `src/cad/cad_engine.test.ts` | §7, §8 | [`P5-T25-report.md`](docs/agent_tasks/P5-T25-report.md) |
| **P5-T26** | P5 Contract Hygiene | Валидация пустых/пробельных `name` и `part_id` (и алиаса `id` / нестроковых значений) в `cad::create_part` (`tools/cad.rs`), уточнение схемы `tools/mod.rs` и документирование `part_id` в `docs/MCP_API_REFERENCE.md` §1 + unit- и контрактные тесты в `cad.rs`, `mcp_contract_tests.rs` и `src/cad/cad_engine.test.ts` | §7, §8 | [`P5-T26-report.md`](docs/agent_tasks/P5-T26-report.md) |
| **P5-T27** | P5 Docs | Документирование всех 7 параметров Фазы 5 инструмента `define_material` (`ultimate_strength_pa`/`mpa`, `hardening_modulus_pa`, `fracture_strain`, `fracture_energy_j_m2`, `friction_coeff`, `failure_mode`), значений по умолчанию, инвариантов валидации и полного JSON-ответа с `units` в `docs/MCP_API_REFERENCE.md` + контрактный тест синхронизации с Rust | §7, §8 | [`P5-T27-report.md`](docs/agent_tasks/P5-T27-report.md) |
| **P5-T28** | P5 Web UI / TS | Разрешение алиасов материалов и канонических Rust-ID через `getMaterialById` для FEM-поверхностей в `CadViewport3D.tsx:1106` и в `run_fea_analysis` / `get_fea_heatmap_image` в `mcp_dispatcher.ts` | §3, §7 | [`P5-T28-report.md`](docs/agent_tasks/P5-T28-report.md) |
| **P5-T29** | P5 TS Dispatcher | Учёт переданного `params.material` при расчёте плотности `density = getDensity(matId)` в `import_stl` (`src/cad/mcp_dispatcher.ts:1990`) | §5.1, §7 | [`P5-T29-report.md`](docs/agent_tasks/P5-T29-report.md) |
| **P5-T30** | P5 TS Tests / Dispatcher | Согласование единиц `limits` призматического шарнира в тесте `P2-T15` с Rust-контрактом по умолчанию `'mm'`, валидация и возврат `length_unit` в `create_joint` (`src/cad/mcp_dispatcher.ts`) | §5.1, §7, §8 | [`P5-T30-report.md`](docs/agent_tasks/P5-T30-report.md) |
| **P5-T31** | P5 TS Materials / Dispatcher | Строгая валидация неизвестного `failure_mode`, поддержка канонических Rust-ключей `young_modulus_gpa`/`poisson_ratio` в `normalizeMaterialSpec` (`src/cad/materials.ts`) и отказ от truthiness-проверки `0` в TS `define_material` | §3, §5.3, §7 | [`P5-T31-report.md`](docs/agent_tasks/P5-T31-report.md) |
| **P5-T32** | P5 Docs | Добавление якорных ссылок `42. bake_coupled_simulation` и `43. query_simulation_frame` в оглавление `docs/MCP_API_REFERENCE.md` и контрактный тест всех 43 пунктов оглавления | §7, §8 | [`P5-T32-report.md`](docs/agent_tasks/P5-T32-report.md) |
| **P5-T33** | P5 Web UI / STL | Учёт фактической плотности материала через `getMaterialById` в `resolveNativeStlMaterialSpec` / `handleLoadNativeStlUrl` и неразрушающая гидратация MCP `import_stl` через `hydrateImportedStlPartInScene` (`src/cad/native_bridge.ts`, `src/App.tsx`) | §5.1, §5.5, §7 | [`P5-T33-report.md`](docs/agent_tasks/P5-T33-report.md) |
| **P5-T34** | P5 Docs | Актуализация раздела `### 11. create_joint` в `docs/MCP_API_REFERENCE.md` (единицы `anchor_a`/`anchor_b`/`limits`, параметры `length_unit`/`limits_unit`, знак `ratio = teeth_a / teeth_b`, ответ с `length_unit` + `units`) + контрактный тест | §5.1, §7, §8 | [`P5-T34-report.md`](docs/agent_tasks/P5-T34-report.md) |
| **P5-T35** | P5 TS Kinematics | Устранение эвристики `> 1.0 ? 1e-3 : 1.0` для призматических `joint.limits` в `src/cad/kinematics.ts` и `src/cad/press_simulation.ts` (корректная симуляция ходов `> 1.0 м` в метрах СИ) | §4.3, §7 | [`P5-T35-report.md`](docs/agent_tasks/P5-T35-report.md) |
| **P5-T36** | P5 TS Dispatcher | Масштабирование `anchor_a`/`anchor_b`/`anchor` по `length_unit` (`kToM`), валидация 3-векторов, сохранение отдельного поля `anchorB` и глубокое клонирование `anchorB`/`limits` в TS `create_joint` (`src/cad/mcp_dispatcher.ts`) в паритете с Rust `physics.rs` | §5.1, §7, §8 | [`P5-T36-report.md`](docs/agent_tasks/P5-T36-report.md) |
| **P5-T37** | P5 TS Dispatcher | Отклонение явных пустых/пробельных/нестроковых `id` и `material_id` в TS `define_material` (`src/cad/mcp_dispatcher.ts:1304-1324`) вместо молчаливой генерации `mat_<timestamp>` в паритете с Rust `cad.rs` | §5.3, §7 | [`P5-T37-report.md`](docs/agent_tasks/P5-T37-report.md) |
| **P5-T38** | P5 Live Sync | Проброс 5 нелинейных параметров Фазы 5 (`ultimate_strength_pa`, `hardening_modulus_pa`, `fracture_strain`, `fracture_energy_j_m2`, `friction_coeff`) в `LiveMaterialInfo` (`live_sync.rs`, `live_sync_adapter.ts`) с обратной совместимостью и unit-тестами в Rust и TS | §3, §7 | [`P5-T38-report.md`](docs/agent_tasks/P5-T38-report.md) |
| **P5-T39** | P5 Docs | Актуализация таблиц параметров `### 42. bake_coupled_simulation` (29 выделенных строк) и `### 43. query_simulation_frame` (7 строк), выходных полей и поведения `async_mode`/`wait_timeout_ms` в `docs/MCP_API_REFERENCE.md` + контрактный тест синхронизации с `mod.rs` | §7, §8 | [`P5-T39-report.md`](docs/agent_tasks/P5-T39-report.md) |
| **P5-T40** | P5 Docs | Исправление двух битых групповых якорей оглавления (`Группа 2` и `Группа 5`) и добавление подпункта `Контракт единиц измерения ([DECISION-UNITS-1])` в `docs/MCP_API_REFERENCE.md` + расширение тестов на 100% всех 54 якорных ссылок | §7, §8 | [`P5-T40-report.md`](docs/agent_tasks/P5-T40-report.md) |
| **P5-T41** | P5 TS Core | Пересчёт `mass` и `inertiaTensor` по новой `density` (`rescaleMeshForDensity`) и прогон последующих узлов DAG (`transform`, `cut_hole`) для деталей с `stl_import` в `evaluateFeatureTree` (`src/cad/primitives.ts`), сохранение `TypedArray`-буферов `params.mesh`/`tool_mesh` в `cloneEngineState` (`src/cad/mcp_dispatcher.ts`) | §4.2, §5.1, §7 | [`P5-T41-report.md`](docs/agent_tasks/P5-T41-report.md) |
| **P5-T42** | P5 Web UI | Компактная сводка бинарного буфера `params.mesh`/`params.tool_mesh` (`<T>Δ · <V>V`) в инспекторе узла DAG без `JSON.stringify` (`src/cad/dag_inspector.ts`, `src/components/CadLeftSidebar.tsx`) и актуализация счётчика `(41 Rust)` → `({RUST_MCP_TOOLS_COUNT} Rust)` = `(43 Rust)` в `src/components/CadRightSidebar.tsx` | §3, §7 | [`P5-T42-report.md`](docs/agent_tasks/P5-T42-report.md) |
| **P5-T43** | P5 Contract / Rust | Добавление `limits_unit` (`enum: ["deg", "rad"]`) в JSON-схему и `description` инструмента `create_joint`, исправление формулы `ratio` на `omega_b = -ratio * omega_a` (`mod.rs`, `error.rs`), строгая регистронезависимая валидация `limits_unit` (`physics.rs`), синхронизация `docs/MCP_API_REFERENCE.md` §11 и контрактный тест `test_mcp_p5_t43_create_joint_limits_unit_and_ratio_contract` (`81/81` `--lib`, `65/65` `mcp_contract_tests`, `0` clippy warnings в изменённых файлах) | §5.3, §7, §8 | [`P5-T43-report.md`](docs/agent_tasks/P5-T43-report.md) |
| **P5-T44** | P5 TS Dispatcher | Строгая валидация `limits_unit` (`'deg' \| 'rad'`), расчёт и валидация `gearRatio = teeth_a / teeth_b` (и `ratio`/`gear_ratio`/дефолт `1.0`), поддержка `axis_a`/`axis_b` с `KinematicJoint.axisB` в TS `create_joint`, `kinematics.ts` и `rust_scene_sync.ts` в паритете с Rust `physics.rs` | §4.3, §7, §8 | [`P5-T44-report.md`](docs/agent_tasks/P5-T44-report.md) |
| **P5-T45** | P5 Rust Scene Sync | Передача `limits_unit: 'rad'` и защитное копирование конечных `joint.limits` для вращательных шарниров (`joint.type === 'revolute'`) в `buildRustSceneSyncPlan` (`src/cad/rust_scene_sync.ts`) + unit-тест в `src/cad/__tests__/rust_scene_sync.test.ts` | §5.1, §7 | [`P5-T45-report.md`](docs/agent_tasks/P5-T45-report.md) |
| **P5-T46** | P5 TS Kinematics | Зажим угла и обнуление угловой скорости на упорах `joint.limits` (вкл. нулевой ход `[c, c]`, обратный порядок `[max, min]` и защиту от `NaN`/`-0`) для вращательных шарниров (`joint.type === 'revolute'`) в `stepKinematicsAssembly` (`src/cad/kinematics.ts`) + unit-тест в `src/cad/cad_engine.test.ts` | §4.3, §7 | [`P5-T46-report.md`](docs/agent_tasks/P5-T46-report.md) |
| **P5-T47** | P5 TS Tests / Press | Уточнение расчёта `clearanceToBase`/`maxStrokeM` в `detectPressAssembly` (`src/cad/press_simulation.ts`: вычитание `initialGapM` без двойного учёта, граница `specimenCompLimitM` и валидация конечности `limits`) и согласование тестовой сборки `verifies P5-T35` + новый тест `verifies P5-T47` (`137/137 PASS` по всем 12 TS-сьютам) | §4.3, §7 | [`P5-T47-report.md`](docs/agent_tasks/P5-T47-report.md) |
| **P5-T48** | P5 TS Dispatcher | Паритет валидации `joint_type` (5 типов, регистронезависимо), регистронезависимых `ground`/`world` для `part_a` и `part_b`, запрета самосоединения `part_a == part_b` и дублирующего `joint_id` (`JOINT_ALREADY_EXISTS`) с бесколлизионной автогенерацией ID в TS `create_joint` (`src/cad/mcp_dispatcher.ts`) + тест `verifies P5-T48` (`138/138 PASS` по всем 12 TS-сьютам) | §5.3, §7, §8 | [`P5-T48-report.md`](docs/agent_tasks/P5-T48-report.md) |
| **P5-T49** | P5 Rust Scene Sync | Учёт `joint.anchorB`, локальных трансформаций деталей (`scale -> RPY -> syncedPositions`) и зазорных сдвигов `syncedPositions` при формировании мировых `anchor_a`/`anchor_b` для не-grounded, смещённых и grounded-шарниров в `buildRustSceneSyncPlan` (`src/cad/rust_scene_sync.ts`) + тест `P5-T49` в `rust_scene_sync.test.ts` (`10/10` и `139/139 PASS` по всем 12 TS-сьютам) | §5.1, §7 | [`P5-T49-report.md`](docs/agent_tasks/P5-T49-report.md) |
| **P5-T50** | P5 TS Dispatcher | Отклонение явных пустых/пробельных/нестроковых `part_id`/`id`/`name` и регистронезависимых зарезервированных ID `"ground"`/`"world"` (с обрезкой пробелов и без обхода `\|\|`) в TS `create_part` и `import_stl` (`src/cad/mcp_dispatcher.ts`) в паритете с Rust `cad.rs` + тест `verifies P5-T50` (`4/4` целевых и `140/140 PASS` по всем 12 TS-сьютам) | §5.3, §7 | [`P5-T50-report.md`](docs/agent_tasks/P5-T50-report.md) |
| **P5-T51** | P5 Contract / Rust | Строгая валидация явных отрицательных/нечисловых/нецелых параметров (`frame_index`, `time_s`, `contact_friction`, `max_frames`, `dt_ms`, `dt_min_ms`, `dt_max_ms`, `output_fps`, `hht_alpha`, `wait_timeout_ms`, `duration_s`) в `coupled_sim.rs`, маршрутизация `FRAME_OUT_OF_RANGE` в `error.rs`, масштабирование `fixed_faces[].tolerance`/`loads[].tolerance` по `length_unit` с документированием в `mod.rs` и `MCP_API_REFERENCE.md` §42, синхронизация док-комментария `CoupledAccuracyLevel::Ultra` + unit- и JSON-RPC тесты (`86/86` `--lib`, `66/66` `mcp_contract_tests`, `0` новых предупреждений `clippy`) | §5.3, §7, §8 | [`P5-T51-report.md`](docs/agent_tasks/P5-T51-report.md) |
| **P5-T52** | P5 Docs | Исправление двух битых GFM-якорей навигации (`README.md:16-17`), актуализация бейджа и счётчиков тестов (`README.md:9, 326-327`), замена битой ссылки `agent_prompts/P1_kernel_migration.md` в `PROJECT_CONTEXT.md:254` на `docs/agent_tasks/P1-T4-report.md` и автоматический тест проверки якорей и ссылок 17 ключевых Markdown-документов (`src/cad/cad_engine.test.ts`: `3/3` целевых и `141/141 PASS` по всем 12 TS-сьютам) | §5.7, §7 | [`P5-T52-report.md`](docs/agent_tasks/P5-T52-report.md) |
| **P5-T53** | P5 TS Core / UI | Сохранение исходного `params.mesh` через `buildUploadedStlPart` в `handleImportStlFile` (`src/cad/native_bridge.ts`, `src/App.tsx`), дозаполнение `node_stl.params.mesh` (`backfillRootStlBaseMesh`) до мутации в `transform_part`/`cut_hole`/`cut_helical_groove` и проброс `part.mesh` в `evaluateFeatureTree` (`cut_hole`/`cut_helical_groove`/`modify_feature`, `src/cad/mcp_dispatcher.ts`) + тест `verifies P5-T53` (`165/165 PASS` по всем 15 TS-сьютам) | §4.2, §5.5, §7 | [`P5-T53-report.md`](docs/agent_tasks/P5-T53-report.md) |
| **P5-T54** | P5 TS Core | Выделение `src/cad/mesh_metrics.ts` (ациклический граф `mesh_metrics -> csg_bsp -> primitives`), поддержка повторного вычисления `boolean_union`/`boolean_difference`/`boolean_intersection` по `params.tool_mesh` в `evaluateFeatureTree` (`src/cad/primitives.ts`), пересчёт плотности на пустых операндах в `src/cad/csg_bsp.ts` и `backfillRootStlBaseMesh` в булевых обработчиках `src/cad/mcp_dispatcher.ts` + тест `verifies P5-T54` (`166/166 PASS` по всем 15 TS-сьютам) | §4.2, §5.1, §7 | [`P5-T54-report.md`](docs/agent_tasks/P5-T54-report.md) |
| **P5-T55** | P5 Rust Hygiene | Устранение всех `15` активных предупреждений `cargo clippy -p mcp-cad-fea --all-targets` без `#[allow(...)]` в `contact.rs`, `lib.rs`, `dynamics.rs` и `sparse_solver.rs` (`SelfContactSearchParams`, `TrialKinematicsRef`, `#[derive(Default)]` для `InitialContactOverlapMode`, анализ и замена `is_stale_prev_step` на `MAX_CACHED_LDLT_REUSE = 8`, слияние `pass_weight`, идиоматические итераторы и срезы; `clippy -- -D warnings`: `0` предупреждений, `mcp-cad-fea`: `81/81 PASS`) | §7 | [`P5-T55-report.md`](docs/agent_tasks/P5-T55-report.md) |
| **P5-T56** | P5 High-Accuracy FEM | Перевод `compute_consistent_face_moments` (`crates/mcp-cad-fea/src/boundary.rs`) на `t6_consistent_area_and_first_moments` (`T6_DUNAVANT_GP6` для криволинейных граней) и `t3_consistent_area_and_first_moments`, фильтрация по нормали для плоских и криволинейных граней, одношаговая полировка дискретной статики в `distribute_force_and_moment_with_moments` и unit-тест `test_p5_t56_compute_consistent_face_moments_curved_tet10_cylinder_and_sphere` (`< 1e-12` по силе и 3D-моменту, `clippy -- -D warnings`: `0` предупреждений, `mcp-cad-fea --lib`: `33/33 PASS`, `P3-T7`: без регрессии) | §4.3, §7 | [`P5-T56-report.md`](docs/agent_tasks/P5-T56-report.md) |
| **P5-T57** | P5 High-Accuracy FEM | Поддержка квадратичных сеток `TET10` (6-узловые грани `T6`, дублирование серединных узлов, 4-субтреугольные стэнсилы с весами `1/24` и `1/8` и гладкой нормалью родительской грани) и динамического интегратора `HHT-α` (`dynamics.rs`: внешний цикл Augmented Lagrangian самоконтакта трещин, адаптивная бисекция, `mass_eroded_kg == 0.0`) для `FractureTopologyMode::FaceSplitting` (`contact.rs`, `fracture.rs`, `dynamics.rs`, `local_fracture_tests.rs`, `dynamic_hht_tests.rs`: `clippy -- -D warnings`: `0` предупреждений, `mcp-cad-fea --lib`: `35/35`, `dynamic_hht_tests`: `11/11`, `local_fracture_tests`: `10/10 PASS`) | §4.3, §7 | [`P5-T57-report.md`](docs/agent_tasks/P5-T57-report.md) |
| **P5-T58** | P5 Contract / Sim | Проброс опциональных параметров `initial_overlap_mode` (`"offset" \| "ramp_in" \| "strict"`, по умолчанию `"offset"`) и `initial_overlap_ramp_ms` (мс, `> 0`) в MCP-инструмент `bake_coupled_simulation` (`coupled_sim.rs`, `mod.rs`) со строгой валидацией `INVALID_ARGUMENT`, синхронизацией таблицы параметров `docs/MCP_API_REFERENCE.md` §42 (31 свойство), unit-тестом `test_p5_t58_initial_overlap_mode_and_ramp_ms_parsing_and_validation` и JSON-RPC контрактным тестом `test_mcp_p5_t58_bake_coupled_simulation_initial_overlap_mode_contract` (`90/90` `--lib`, `67/67` `mcp_contract_tests`, `166/166` TS suites) | §5.3, §7, §8 | [`P5-T58-report.md`](docs/agent_tasks/P5-T58-report.md) |
| **P5-T59** | P5 TS Materials / Dispatcher | Поддержка алиаса `hardening_modulus_gpa` (с приоритетом `hardeningModulusPa` → `hardening_modulus_pa` → `hardening_modulus_gpa` и строгим отклонением нечисловых/отрицательных значений) в `normalizeMaterialSpec` (`src/cad/materials.ts`), возврат `hardening_modulus_gpa` и `ultimate_strength_mpa` в TS `define_material` (`src/cad/mcp_dispatcher.ts`) в паритете с Rust `cad.rs` + тест `verifies P5-T59` (`6/6` целевых PASS) | §5.1, §7 | [`P5-T59-report.md`](docs/agent_tasks/P5-T59-report.md) |
| **P5-T60** | P5 Contract Hygiene | Строгая валидация типов ненулевых (`!is_null()`) опциональных параметров Фазы 5 (`failure_mode`, `ultimate_strength_pa`/`mpa`, `hardening_modulus_pa`/`gpa`, `fracture_strain`, `fracture_energy_j_m2`, `friction_coeff`) и `name` в Rust `define_material` (`parse_opt_f64_strict` / `parse_opt_str_strict`, отказ пустых/пробельных `name`, строгий разбор затенённых алиасов до приоритезации, обёртывание ошибки `failure_mode` с `param = "failure_mode"`), синхронизация `docs/MCP_API_REFERENCE.md` §25 и unit-/JSON-RPC контрактные тесты (`92/92` `--lib`, `68/68` `mcp_contract_tests`, `0` предупреждений `clippy` в изменённом коде) | §5.3, §7, §8 | [`P5-T60-report.md`](docs/agent_tasks/P5-T60-report.md) |
| **P5-T61** | P5 Rust Hygiene | Замена сложного типа `Vec<(String, [f64; 3], Option<f64>)>` в `loads_by_part` (`crates/mcp-cad-server/src/tools/coupled_sim.rs`) на именованную структуру `PartFaceLoadSpec { face, force, tolerance_m }`, устранение предупреждения `clippy::type_complexity` (`0` предупреждений в `coupled_sim.rs`, `92/92` `--lib`, `68/68` `mcp_contract_tests`) | §7 | [`P5-T61-report.md`](docs/agent_tasks/P5-T61-report.md) |
| **P5-T62** | P5 Contract Hygiene | Строгая валидация типов и диапазонов параметров в Rust `check_gear_strength` (`parse_opt_f64_aliases_strict`, `parse_opt_u64_strict`, `parse_gear_manufacturing_method`, отклонение `torque <= 0`, `power <= 0`, `pressure_angle_deg` вне `(0, 90)`, `mating_teeth < 3`, неположительных `allowable_*` и неизвестного `manufacturing_method`), защита `pressure_angle_deg` от правила `angle_deg` в `error.rs`, синхронизация `mod.rs`/`MCP_API_REFERENCE.md` §37 и unit-/JSON-RPC тесты (`93/93` `--lib`, `68/68` `mcp_contract_tests`, `0` новых предупреждений `clippy`) | §5.3, §7, §8 | [`P5-T62-report.md`](docs/agent_tasks/P5-T62-report.md) |
| **P5-T63** | P5 Core / Server | Пропуск отключённых узлов (`!node.enabled`) при чтении `AddSpurGear` в `check_gear_strength` (`crates/mcp-cad-server/src/tools/cad.rs`), динамический текст допущения коэффициента Барта $K_v$ в `GearStrengthReport::assumptions` по фактическому `manufacturing_method` и `speed_rpm` (`crates/mcp-cad-core/src/gear_strength.rs`), синхронизация примера ответа `MCP_API_REFERENCE.md` §37 и unit-тесты (`mcp-cad-core`: `146/146`, `mcp-cad-server --lib`: `94/94`, `mcp_contract_tests`: `68/68`, `0` новых предупреждений `clippy`) | §5.3, §7 | [`P5-T63-report.md`](docs/agent_tasks/P5-T63-report.md) |
| **P5-T64** | P5 Contract Hygiene | Ранняя строгая валидация `filepath`/`file_path`, `name`, `part_id`/`id`, `material` и `is_fixed` до `resolve_workspace_path` / `import_stl_file` в Rust `import_stl` (`parse_opt_bool_strict`, `resolve_optional_part_id`, проверка `PART_ALREADY_EXISTS` и `UNKNOWN_MATERIAL` до файлового I/O) и строгая проверка булева типа `is_fixed` в `create_part` (`cad.rs`, `mod.rs`, `MCP_API_REFERENCE.md` §1/§18, unit- и JSON-RPC контрактные тесты: `95/95` `--lib`, `69/69` `mcp_contract_tests`, `0` новых предупреждений `clippy`) | §5.3, §7, §8 | [`P5-T64-report.md`](docs/agent_tasks/P5-T64-report.md) |
| **P5-T65** | P5 Live Sync | Сравнение линейных и нелинейных параметров Фазы 5 в `mapRustMaterialToWebStudio`, upsert-обновление `workingMaterials`/`materials` через `upsertMaterialsList` и пересчёт плотности кэшированных STL через `rescaleMeshForDensity` в `applyLiveSnapshot` (`src/cad/live_sync_adapter.ts`, `src/App.tsx`, `src/cad/__tests__/live_sync_adapter.test.ts`: `11/11` Live Sync тестов PASS, `npm run build` PASS, живой браузерный тест Playwright `POST /api/live-sync/push` PASS) | §3, §7 | [`P5-T65-report.md`](docs/agent_tasks/P5-T65-report.md) |
| **P5-T66** | P5 Web UI / Docs | Динамическая интерполяция `${RUST_MCP_TOOLS_COUNT} Rust / ${TS_MCP_TOOLS_COUNT} TS` в `ENGINEERING_WORKBENCHES[optimizer].subtitle` (`src/cad/workbenches.ts`, устранение зашитого счётчика), усиление проверки `BUG-021` (`src/cad/cad_engine.test.ts:1222`) и unit-тесты `P5-T66` в `cad_engine.test.ts` и `ui_formatters.test.ts` (`15/15` + `1/1` целевых PASS, `vite build` PASS, живой браузер Playwright `1440×900` PASS) | §7, §8 | [`P5-T66-report.md`](docs/agent_tasks/P5-T66-report.md) |
| **P5-T67** | P5 TS Core | Вынос общего безопасного helper `cloneDagNodeParams` в `src/cad/dag_inspector.ts` (с сохранением `ArrayBuffer.isView` и `MeshGeometryData` и глубоким клонированием обычных массивов/объектов), замена `JSON.parse(JSON.stringify(...))` в `cloneDag` (`src/cad/query_optimizer.ts`), дедупликация в `src/cad/mcp_dispatcher.ts` и unit-тесты в `dag_inspector.test.ts` (`7/7` PASS) и `cad_engine.test.ts` (`4/4` целевых PASS, `npm test` `169/173`, `npm run build` PASS); заведены выявленные задачи `P5-T112` и `P5-T113` | §4.2, §7 | [`P5-T67-report.md`](docs/agent_tasks/P5-T67-report.md) |
| **TS-FIX-01** | TS Suite | Синхронизация числа пресетов МКЭ (5) и импортов типов в `src/cad/{cad_engine.test.ts, primitives.ts}` | §7 | — |
