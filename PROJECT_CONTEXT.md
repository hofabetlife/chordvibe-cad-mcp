# PROJECT_CONTEXT: MCP-CAD Engine

> **Единый источник правды (Single Source of Truth) для инженеров и ИИ-агентов проекта.**  
> Любая разработка, рефакторинг, добавление инструментов и написание документации должны строго соответствовать архитектурным решениям, геометрическим инвариантам и контрактам, зафиксированным в этом документе.

---

## 1. Обзор проекта и Видение

**MCP-CAD Engine** — автономная инженерная 3D CAD/CAE система на языке **Rust**, спроектированная для управления искусственным интеллектом (LLM / AI Agents) через протокол **Model Context Protocol (MCP)** (`2024-11-05`, JSON-RPC 2.0).

Система реализует замкнутый верифицируемый цикл инженерного проектирования ИИ-агента:
$$\text{Требования (Requirements)} \longrightarrow \text{Проектирование (Solid DAG)} \longrightarrow \text{Топологический аудит (Mesh Validation)} \longrightarrow \text{Анализ прочности (FEA) и Кинематики (f64 DAE)} \longrightarrow \text{Визуальный контроль (WGPU) и Экспорт (STL / Project JSON)}$$

### Ключевые возможности
1. **Параметрическое твердотельное моделирование (Solid Modeling DAG & CBO)**: Дерево построения деталей (`FeatureTree`) с поддержкой 8 аналитических и машиностроительных примитивов (`box`, `cylinder`, `sphere`, `cone`, `polygon_prism`, `spur_gear`, `revolve`, `wheel_rim`), вырезов (`cut_hole` со шпоночным пазом и режимом `through: true`, `cut_helical_groove` со спиральным и резьбовым профилем ISO 68-1), булевых операций CSG (`union`, `difference`, `intersection`), пространственных трансформаций (`transform_part` с выравниванием по именованным граням), редактирования истории (`modify_feature`) и стоимостного оптимизатора запросов (**Cost-Based CAD Query Optimizer**, правила `R1`–`R5`).
2. **Топологическое именование граней (`FaceInfo`) и семантические селекторы (`FaceSelector`)**: Каждый треугольник сетки несёт идентификатор логической грани `face_id`, сохраняющийся при трансформациях и булевых операциях CSG. ИИ-агент обращается к поверхностям детали по смыслу (`"cap_top"`, `"cap_bottom"`, `"hole_wall:feat_1"`, `{"where": {"kind": "cylinder", "radius": 5.0}}`), а не по «сырым» координатам.
3. **Слой инженерных требований и самопроверки (`Requirements Layer`)**: Декларативное задание ограничений (`bbox_max`, `bbox_min`, `mass_max`, `mesh_valid`, `min_safety_factor`, `no_interference`, `mechanism_dof`) через `set_requirements` (`auto_check: true`) и проверка запасов через `check_requirements` с отслеживанием актуальности расчётов МКЭ по ревизии детали (`part.revision`).
4. **МКЭ-анализ прочности, пластичности, контакта, локального разрушения и неявной динамики (`mcp-cad-fea`, `ADR-005`)**: Воксельная тетраэдризация (`TET4`) и гранично-согласованная квадратичная сетка `TET10 + fe_snap` (2:1-сбалансированное октодерево, барьер качества $J_s \ge 0.06$, `accuracy_mode = "high"`), линейная упругость и нелинейный Co-Rotated FEM с $J_2$-пластичностью фон Мизеса (`Radial Return Mapping`, `Linear`/`PowerLaw`/`Saturation`), деформируемый контакт `Augmented Lagrangian` / `Mortar` с трением Кулона, локальное разрушение (повреждаемость $D \in [0, 1]$ с регуляризацией Бажанта по $G_f/h_e$, `ElementErosion`/`FaceSplitting`, выделение 2-многообразных осколков) и неявный интегратор `HHT-α` с серверным кэшированием кадров (`bake_coupled_simulation`, `query_simulation_frame`). Полная верификация точности зафиксирована в [`docs/PHYSICS_FEA_ACCURACY.md`](docs/PHYSICS_FEA_ACCURACY.md).
5. **Кинематика и динамика механизмов (`f64` Index-2 DAE)**: Твёрдые тела (`RigidBody`) и коллайдеры (`ColliderShape`) в двойной точности `f64` с двухпроходным пересчётом массы, ЦМ и $3\times 3$ тензора инерции напрямую по замкнутой сетке `Part` с учётом полостей и отверстий (`MassProperties::from_part`); собственный многотельный KKT/Active-Set Box-LCP решатель (`MultiBodySolver`, `ADR-004`) для 5 типов сочленений (`Revolute`, `Prismatic`, `Spherical`, `Fixed`, `Gear` со связанной передачей момента), приводов (`set_joint_motor`), статических якорей `"ground"` / `"world"`, конвейера коллизий с трением Кулона и прямого извлечения реакций $\boldsymbol{\lambda}$ в МКЭ.
6. **WGPU 3D Viewport & Headless Offscreen Render**: Оффскрин-рендеринг сцены и тепловых карт МКЭ в PNG/Base64 (`capture_viewport`, `get_fea_heatmap_image`), работающий на любой платформе (включая headless-контейнеры через программный Vulkan Lavapipe и CPU-fallback), а также нативное интерактивное 3D-окно (`winit` + `wgpu`, `open_preview_window`, `--gui`, `--stl`).
7. **Двойной транспорт MCP и персистентность**: Поддержка `stdio` (для локального запуска в Google Antigravity, Claude Desktop, Cursor) и `HTTP/SSE` (Axum), плюс транзакционное сохранение/загрузка проектов (`save_project` / `load_project`, `schema_version = "1.0.0"`).

---

## 2. Целевая платформа и технологический стек

- **Операционная система**: Windows 10/11 x64 (целевая десктопная платформа) и Linux x86_64 (облачная среда разработки, CI и контейнеры).
- **Язык и тулчейн**: **Rust `1.91`** (зафиксирован в `rust-toolchain.toml` и `Dockerfile` на базе `rust:1.91-bookworm`, Edition 2021) + TypeScript/React (Vite) для веб-интерфейса предпросмотра на порту `3000`.
- **Философия зависимостей**: **Pure Rust (Zero C++ dependency)**. Сборка не требует MSVC C++ SDK, CMake, Clang или внешних системных DLL. Все геометрические, топологические, конечно-элементные, физические и графические вычисления выполняются на чистом Rust.

---

## 3. Архитектура Cargo Workspace

Проект организован как Cargo Workspace из 5 модульных крейтов:

```text
mcp-cad/
├── Cargo.toml                    # Корневой манифест workspace
├── rust-toolchain.toml           # Фиксация компилятора Rust 1.91 (clippy, rustfmt)
├── .github/workflows/ci.yml      # GitHub Actions CI (rust, clippy, web)
├── PROJECT_CONTEXT.md            # Единый источник правды (архитектура и принятые решения)
├── TASKS.md                      # Актуальный бэклог задач и сводный реестр выполненных фаз
├── docs/
│   ├── AGENT_GUIDE.md            # Операционное руководство для ИИ-агента (<= 2 стр.)
│   ├── MCP_API_REFERENCE.md      # Полный справочник схем и примеров всех 45 MCP-инструментов
│   ├── UNITS.md                  # Аудит и спецификация контракта единиц измерения [DECISION-UNITS-1]
│   ├── FACE_NAMING_DESIGN.md     # Архитектура топологического именования граней [DECISION-FACES-1..4]
│   ├── FEA_ACCURACY.md           # Матрица базовой точности МКЭ на 4 аналитических эталонах (P3-T1, P3-T4)
│   ├── PHYSICS_FEA_ACCURACY.md   # Сводный отчёт точности Фазы 5: пластичность, Герц, ISO 6336, разрушение, HHT-α (P5-T8)
│   ├── DECISIONS.md              # Архитектурные решения уровня сервера, физики и МКЭ (ADR-001..005)
│   ├── MIGRATION_TS_TO_RUST.md   # План консолидации TS-клиента вокруг единого Rust-бэкенда
│   ├── BENCH_BASELINE_RUST.md    # Базовая линия 15 задач бенчмарка против нативного Rust-сервера
│   ├── adr/0001-geometry-kernel.md # ADR выбора геометрического ядра (manifold-rust + monstertruck)
│   ├── adr/0002-fe-mesher.md        # ADR выбора генератора сетки МКЭ (fe_snap + TET10, P3-T5)
│   └── agent_tasks/              # Детальные отчёты о выполнении задач P0-T1..T12, P1-T1..T4, P2-T1..T40, P3-T1..T24, P4-T0..T10, P5-T1..T56
├── spikes/
│   ├── manifold_rust/            # Прототип ядра manifold-rust v0.19.2 (Pure Rust CSG + face_id)
│   ├── monstertruck_brep/        # Прототип B-Rep ядра monstertruck v0.4.1 (fillet + ISO 10303-21 STEP)
│   └── fe_snap/                  # Прототип boundary-conforming мешера (P3-T5: line-search + TET10)
└── crates/
    ├── mcp-cad-core/             # Геометрическое ядро, примитивы, CSG, DAG, CBO, топология, STL
    ├── mcp-cad-physics/          # Собственный f64 DAE/KKT-решатель динамики, коллизий, шарниров и реакций
    ├── mcp-cad-fea/              # Гранично-согласованный TET10+fe_snap, Co-Rotated J2, AL/Mortar контакт, разрушение, HHT-α
    ├── mcp-cad-viewer/           # Рендеринг WGPU/Winit, шейдеры, offscreen PNG/Base64 + CPU fallback
    └── mcp-cad-server/           # MCP-сервер (stdio/SSE), состояние сцены, диспетчер 45 инструментов + покадровый кэш HHT-α
```

### Граф зависимостей между крейтами

```mermaid
graph TD
    CORE[crates/mcp-cad-core]
    PHYSICS[crates/mcp-cad-physics]
    FEA[crates/mcp-cad-fea]
    VIEWER[crates/mcp-cad-viewer]
    SERVER[crates/mcp-cad-server]

    PHYSICS --> CORE
    FEA --> CORE
    VIEWER --> CORE
    SERVER --> CORE
    SERVER --> PHYSICS
    SERVER --> FEA
    SERVER --> VIEWER
```

---

## 4. Спецификация подсистем, систем координат и семантики DAG

### 4.1. Система координат примитивов и привязки (`crates/mcp-cad-core/src/primitives.rs`)

Во всём движке принята правая система координат с вертикальной осью **$Z$ ($Z$-up)** для всех тел вращения, призм, шестерён и резьбовых/винтовых элементов.

- **Локальный центр (`origin`)**: каждый примитив строится центрированным относительно локального начала координат $[0, 0, 0]$.
- **Порядок пространственной привязки (`position` и `rotation_deg`)**: если в `add_feature_primitive` (или `modify_feature`) переданы опциональные параметры `rotation_deg: [rx, ry, rz]` (углы Эйлера Roll-Pitch-Yaw в градусах) и `position: [px, py, pz]` (в активном `length_unit`), сетка примитива сначала поворачивается вокруг $[0, 0, 0]$, а затем переносится на вектор `position`.

#### Сводная таблица привязок, осей и канонических граней всех 8 примитивов

| `primitive_type` | Обязательные и ключевые параметры | Ориентация оси и положение `origin` $[0,0,0]$ | Диапазон локальных координат ($X, Y, Z$) | Канонические имена граней (`role` / `aliases`) |
|---|---|---|---|---|
| **`box`** | `width` ($w$), `height` ($h$), `depth` ($d$) | Центрирован в $[0,0,0]$: `width` вдоль $X$, `height` вдоль $Y$, `depth` вдоль $Z$ | $X \in [-w/2, +w/2]$<br>$Y \in [-h/2, +h/2]$<br>$Z \in [-d/2, +d/2]$ | `top` (`+Z`, алиасы `cap_top`, `max_z`), `bottom` (`-Z`, `cap_bottom`, `min_z`), `right` (`+X`, `max_x`), `left` (`-X`, `min_x`), `back` (`+Y`, `max_y`), `front` (`-Y`, `min_y`) |
| **`cylinder`** | `radius` ($r$), `height` ($h$), `segments?` | Ось вращения вдоль **$Z$**, центр на середине высоты $[0,0,0]$ | $X, Y \in [-r, +r]$<br>$Z \in [-h/2, +h/2]$ | `cap_top` (`+Z`, `top`, `max_z`), `cap_bottom` (`-Z`, `bottom`, `min_z`), `side` (цилиндрическая стенка) |
| **`cone`** | `radius_bottom` ($r_{\text{bot}}$), `radius_top?` ($r_{\text{top}}$, `0` = острый конус), `height` ($h$), `segments?` | Ось вдоль **$Z$**, центр высоты в $[0,0,0]$. **Основание `radius_bottom` лежит на $Z = -h/2$, вершина / верхний торец `radius_top` — на $Z = +h/2$** | $X, Y \in [-r_{\max}, +r_{\max}]$<br>$Z \in [-h/2, +h/2]$ | `cap_bottom` ($Z=-h/2$, если $r_{\text{bot}}>0$), `cap_top` ($Z=+h/2$, если $r_{\text{top}}>0$), `side` (коническая боковая поверхность) |
| **`sphere`** | `radius` ($r$), `sectors?`, `stacks?` | Центр сферы в $[0,0,0]$, полюса на оси $Z$ ($\pm r$) | $X, Y, Z \in [-r, +r]$ | `surface` (алиасы `sphere_surface`, `side`) |
| **`polygon_prism`** | `height` ($h$), `sides?` ($n \ge 3$, по умолч. `6`), `width_across_flats?` ($S$) или `radius`/`outer_radius` ($R$), `chamfer`/`chamfer_radius?` | Ось призмы вдоль **$Z$**, центрирована в $[0,0,0]$. Для правильного $n$-угольника $R = \frac{S}{2\cos(\pi/n)}$. Конические фаски 30° по DIN 934 снимаются на обоих торцах $Z = \pm h/2$ | $X, Y \in [-R, +R]$<br>$Z \in [-h/2, +h/2]$ | `cap_top` (`+Z`), `cap_bottom` (`-Z`), `side_0..side_{n-1}` (грани под ключ), при фаске: `chamfer_top_0..{n-1}`, `chamfer_bottom_0..{n-1}` |
| **`spur_gear`** | `module` ($m$), `teeth` ($z$), `face_width` ($b$), `pressure_angle_deg?` ($20^\circ$), `bore_radius`/`bore_diameter?`, `keyway_width?`, `keyway_depth?`, `hub_diameter?`, `hub_length?` | Ось шестерни вдоль **$Z$**. Зубчатый венец центрирован в $Z \in [-b/2, +b/2]$. Делительный диаметр $d_p = m \cdot z$. При наличии ступицы (`hub_length` $L_{\text{hub}}$) она выступает в сторону $+Z$ до $Z = +b/2 + L_{\text{hub}}$; шпоночный паз ориентирован по $+X$ | $X, Y \in [-r_a, +r_a]$<br>$Z \in [-b/2, +b/2 + L_{\text{hub}}]$ | Эвольвентный профиль по DIN 867 / ISO 53 и шпоночный паз по DIN 6885 |
| **`revolve`** | `profile`: `[[r0, z0], [r1, z1], ...]` ($r \ge 0$), `inner_radius?`, `angle_deg?` ($360^\circ$), `segments?` | Вращение 2D-контура $(r, z)$ вокруг оси **$Z$** (при `angle_deg < 360°` от $+X$ к $+Y$ с плоскими торцевыми крышками). При 2-точечном профиле и `inner_radius` автоматически замыкается в кольцевой 4-угольник | $X, Y \in [-r_{\max}, +r_{\max}]$<br>$Z \in [z_{\min}, z_{\max}]$ (как задано в `profile`) | Поверхность тела вращения |
| **`wheel_rim`** | `rim_diameter` ($D$), `rim_width` ($W$), `flange_diameter?`, `hub_diameter?`, `hub_bore_diameter?`, `pcd_diameter?`, `bolt_holes_count?`, `bolt_hole_diameter?`, `spokes_count?`, `offset_et?` | Ось вращения диска вдоль **$Z$**, обод центрирован в $[0,0,0]$ | $X, Y \in [-D_{\text{flange}}/2, +D_{\text{flange}}/2]$<br>$Z \in [-W/2, +W/2]$ | Ступенчатый профиль обода ISO/ETRTO, центральное отверстие, разболтовка PCD и спицы |

---

### 4.2. Семантика параметрического дерева `FeatureTree` (Solid DAG, `crates/mcp-cad-core/src/dag.rs`)

Дерево операций детали (`Part::dag`) представляет собой упорядоченный список узлов `FeatureNode` (`id: Uuid`, `name: String`, `enabled: bool`, `op: FeatureOp`), вычисляемый последовательно методом `FeatureTree::evaluate_with_settings(settings)`:

1. **Автоматическое булево объединение последовательных примитивов (`Add*`)**:
   - **Первый активный примитив** (`node_idx == 0`: `AddBox`, `AddCylinder`, `AddCone`, `AddSphere`, `AddPolygonPrism`, `AddSpurGear`, `AddRevolve`, `AddWheelRim`, `ImportedMesh`) инициализирует твердотельную сетку детали `current_mesh = Some(prim_mesh)`.
   - **Каждый следующий вызов `add_feature_primitive` на том же `part_id`** (`node_idx >= 1`) **НЕ перезаписывает** деталь, а автоматически объединяется с текущей геометрией детали через булево сложение:
     $$\text{current\_mesh} \longleftarrow \text{csg\_union}(\text{current\_mesh}, \text{new\_primitive\_mesh})$$
   - Если требуется создать **отдельное независимое тело** (например, второе звено механизма или деталь-инструмент для `boolean_difference` / `boolean_intersection`), необходимо сначала вызвать `create_part`.
2. **Субтрактивные конструктивные элементы (`CutHole` и `CutHelicalGroove`)**:
   - `cut_hole` вычитает из текущего тела детали цилиндрический резец (с опциональной призмой шпоночного паза DIN 6885) вдоль вектора `normal`/`direction`. При `"through": true` глубина сверления и точка входа автоматически рассчитываются по проекции габаритов текущей сетки детали вдоль оси отверстия с гарантированным вылетом наружу. Выжившая стенка отверстия получает каноническую грань `hole_wall:feat_k` (алиас `"hole_wall"`).
   - `cut_helical_groove` строит кинематическую винтовую фрезу (`profile_type: "circular"` для стружечных канавок свёрл или `"metric_60"` для метрической резьбы 60° по ISO 68-1) и вычитает её через `csg_difference`. Если параметр `start_z` не передан, начало спирали **автоматически выравнивается по нижней грани детали** `part.bounding_box().min[2]` (поэтому для детали высотой $h$, центрированной в $[-h/2, +h/2]$, спираль длиной `height = h` покрывает всю высоту детали без ручного расчёта `start_z = -h/2`).
3. **Меш-булевы операции и трансформации в DAG**:
   - `boolean_difference`, `boolean_union`, `boolean_intersection` сохраняют снимок сетки детали-инструмента (`tool_part_id`) в узле `FeatureOp::Boolean*Mesh { tool_mesh }` целевой детали `target_part_id`.
   - `transform_part` добавляет узел `FeatureOp::Transform { translation, rotation_deg, scale }` (включая вычисление сдвига при вращении вокруг `pivot_face` или совмещении `align_face` с `target_point`).
   - Для деталей, загруженных из `.stl` через `import_stl`, метод `Part::ensure_imported_mesh_in_dag()` автоматически оборачивает исходную сетку в корневой узел `FeatureOp::ImportedMesh { mesh }`, обеспечивая работу `transform_part`, `cut_hole`, `cut_helical_groove` и `boolean_*` без ошибки пустого дерева.

---

### 4.3. Спецификация остальных подсистем

#### `crates/mcp-cad-physics` (Динамика и кинематика механизмов в `f64`)
- Собственный **Pure-Rust многотельный решатель в двойной точности `f64`** (`MultiBodySolver`, `BodyRegistry`, `ColliderRegistry`, `TriMeshBvh`, `ADR-004` на `nalgebra`): построение твёрдых тел (`is_dynamic = !part.is_fixed`), коллайдеров (`ColliderShape`: `ConvexHull`, `TriMesh`, `Compound`, `Cube`, `Sphere`, `Cylinder`), двухпроходный расчёт массы, ЦМ и $3\times 3$ тензора инерции по замкнутой сетке `Part` с учётом полостей (`MassProperties::from_part`), трапецеидальный шаг + неявный среднеточечный предиктор вращения Эйлера (Lie–Poisson), односторонние контакты с изотропным конусом сухого трения Кулона ($\|\boldsymbol{\gamma}_t\|_2 \le \mu \gamma_n$) и прямое извлечение 6-компонентных реакций Лагранжа $\boldsymbol{\lambda}$ (`Pinned KKT Re-solve`).
- Статические мировые якоря `"ground"` и `"world"` (регистронезависимые, защищены от удаления и переопределения в `create_part` / `delete_part`).
- 5 типов шарниров (`CadJointType`): `Revolute` (ось, пределы углов `limits` в `deg`, мотор угловой скорости `rad/s` и момента `N·m`), `Prismatic` (ось, пределы хода `limits` в `mm`/`m`, мотор линейной скорости `m/s` и силы `N`), `Spherical`, `Fixed`, `Gear` (кинематическая зубчатая передача с отношением `ratio` или `teeth_a / teeth_b` и осями `axis_a`, `axis_b`).
- Кинематический анализ подвижности механизма (`analyze_mechanism`, `P3-T9`, `P3-T15`): расчёт числа степеней свободы по пространственной формуле Чебышёва–Грюблера–Кутцбаха ($M = 6(N-1) - \sum c_i$) и численного ранга линеаризованного якобиана связей $J$ через SVD (`nalgebra`: $\text{DOF} = 6 N_{\text{moving}} - \text{rank}(J)$) с выявлением избыточных связей (`redundant_constraints`), атрибуцией линейно зависимых шарниров (`redundant_joint_ids` через leave-one-joint-out SVD), диагностикой достижения/выхода за пределы хода `limits` (`joints_at_limits`, включая `motor_blocked` и двустороннюю блокировку при нулевом диапазоне `[c, c]`), а также несвязанных и «висящих» деталей (`floating_parts`, `unconnected_parts`).
- Статическая детекция интерференции и развёртка хода шарниров (`check_interference`, `sweep_joint`, `P3-T10`, `P3-T16`): двухфазная проверка попарного пересечения тел сборки (broad-phase `AABB` + narrow-phase `csg_intersection` с вычислением `intersection_volume` и `penetration_depth`, а при отсутствии пересечения — точного минимального евклидова зазора `clearance` между треугольниками сеток), фильтрация смежных по шарниру деталей (`ignore_adjacent`) и дискретное сканирование диапазона углов/хода `Revolute` и `Prismatic` шарниров (`[from, to]`, `steps`) до первого столкновения без мутации сцены. Для замкнутых кинематических контуров (`closed_loop_detected = true`) `ClosedLoopSolver` на каждом шаге согласует позы ведомых звеньев через размерно-нормированный damped-SVD Gauss–Newton с continuation sub-stepping и толерантностью к плоским избыточным связям, фиксируя геометрическое заклинивание (`lockup_detected`, `lockup_step`, `lockup_value`, `max_closure_residual`).

#### `crates/mcp-cad-fea` (Конечно-элементный анализ прочности)
- Генератор тетраэдральной сетки `TetrahedralMesh` (`TET4` и конвертация `to_tet10()` в квадратичные 10-узловые изопараметрические тетраэдры `TET10` без дублирования mid-edge узлов, `P3-T4`) с обязательной предполётной проверкой топологии `mcp_cad_core::validate_mesh` (отклоняющей незамкнутые или неманифольдные сетки с кодом `MESH_INVALID` / `FeaError::InvalidSurfaceMesh`), предварительным измельчением длинных поверхностных треугольников (`refine_mesh_max_edge_length`) и сохранением `face_ids`.
- Сборка глобальной разреженной матрицы жёсткости $K$ (CSR, $12\times 12$ для `TET4` и $30\times 30$ с 4-точечной квадратурой Гаусса 2-го порядка для `TET10`) по 3D закону Гука и решение СЛАУ $K \cdot u = F$ предобусловленным методом сопряжённых градиентов (PCG).
- Граничные условия (`BoundaryConditions`): закрепления Дирихле (`fixed` по `FaceSelector`, `fixed_faces`, `fixed_plane`) и нагрузки Неймана (`loads` по `FaceSelector`: суммарная сила `force` в `N`, нормальное давление `pressure` в `MPa`, крутящий/изгибающий момент `moment` в `N·m`, либо точечные `applied_forces`; для `TET10` используются согласованные квадратичные веса 6-узловых поверхностных треугольников), а также автоматический синтез квазистатических граничных условий из динамической симуляции (`build_simulation_boundary_conditions`, `P3-T7`: распределение реакций шарниров $\mathbf{F}_j$ и пар сил момента $\boldsymbol{\tau}_j$, объёмные силы инерции Даламбера $m(\mathbf{g}_{\text{local}} - \mathbf{a}(\mathbf{x}))$ и минимальное 6-DOF закрепление по схеме **3-2-1**).
- Пострешение и диагностика достоверности (`FeaDiagnostics`, `P3-T2`, `P3-T3`, `P3-T4`, `P3-T7`): экстраполяция напряжений из 4 точек Гаусса в 10 узлов элемента `TET10`, вычисление узловых реакций опор $\mathbf{R} = K\mathbf{u} - \mathbf{f}$ (`compute_nodal_reactions` / `compute_nodal_reactions_tet10`), проверка баланса сил (`equilibrium_error_pct`) и моментов относительно ЦМ, контроль полноты закрепления 6 мод жёсткого тела (`constrained_rigid_body_modes_ok`), выделение 1-элементной зоны сингулярности заделки (`critical_node_near_constraint`, `max_stress_excluding_constraint_zone`), статистика качества тетраэдров Лю–Джо (`element_quality: {min, mean}`), исследование сеточной сходимости и экстраполяция Ричардсона (`accuracy`), трассировка источника нагрузок симуляции (`source: FeaSimulationSource`) и оценка уровня доверия `confidence: "high" | "medium" | "low"`.
- **Нелинейный конвейер Фазы 5 (`ADR-005`, `P5-T2`..`P5-T8`, `P5-T16`, [`docs/PHYSICS_FEA_ACCURACY.md`](docs/PHYSICS_FEA_ACCURACY.md))**: гранично-согласованная сетка `TET10` (`conforming_mesh.rs`, 2:1 octree + `fe_snap` с $J_s \ge 0.06$ + 6-точечное интегрирование давления на `T6`), Co-Rotated FEM ($\mathbf{F}=\mathbf{R}\mathbf{U}$) с $J_2$-пластичностью (`elasticity.rs`), деформируемый контакт `Augmented Lagrangian` / `Mortar` с трением Кулона и `HubCoupling` (`contact.rs`), локальная повреждаемость $D \in [0,1]$ с регуляризацией Бажанта по $G_f/h_e$, `ElementErosion` / `FaceSplitting` и выделением 2-многообразных осколков (`damage.rs`, `fracture.rs`), разреженные решатели (`SparseLdlt`, `IC(0)-PCG`, `SSOR-PCG`, `rayon`) и неявная динамика `HHT-α` (`sparse_solver.rs`, `dynamics.rs`). Верифицировано эталонами `phase5_verification_suite.rs`: одноосный цикл (`0.0000%`), пластический шарнир (`4.24%`), контакт Герца (`p0: 2.84%`, `a: 1.11%`), зуб прямозубой шестерни vs ISO 6336-3 (`1.89%` на секторе и `4.02%` напрямую на `create_spur_gear_with_settings` с гладкой трохоидальной галтелью ISO 53 $\rho_{fP} = 0.38\,m$, `P5-T16`), столкновение пары шестерён в 3 режимах (сохранение `4.35e-16`, `max_pen = 2.54e-8 м`).

#### `crates/mcp-cad-viewer` (WGPU & Offscreen Render)
- Оффскрин-рендерер `OffscreenRenderer` (`capture_viewport`, `get_fea_heatmap_image`): рендерит полигональную сетку или цветовую карту напряжений МКЭ (`jet_engineering`) с выбранного ракурса (`Isometric`, `Top`, `Front`, `Right`, `Back`, `Bottom`, `Left`) и в режимах отладки (`Shaded`, `Wireframe`, `Normals`, `Backfaces`, `BoundaryEdges`, `FlatShading`) в PNG/Base64. Поддерживает два внутренних бэкенда (`OffscreenBackend::Wgpu` и Pure-Rust CPU-растеризатор `OffscreenBackend::SoftwareCpu` в `software.rs`, `ADR-003`, `P5-T9`) с автоматическим переключением при отсутствии аппаратного GPU и Vulkan Lavapipe (а также явный конструктор `OffscreenRenderer::new_software_cpu()` и флаг `MCP_CAD_FORCE_CPU_RENDERER=1`).
- Интерактивное окно `winit` + `wgpu` (`window.rs`): запускается при передаче `--gui`, `--standalone`, `--stl <path>` или по вызову `open_preview_window`.

#### Web Studio 3D Viewport (`src/components/CadViewport3D.tsx`, `src/cad/orbit_camera.ts`)
- **Экранное панорамирование (`computeOrbitCameraBasis`, `computeOrbitPanDelta`)**: смещение цели камеры рассчитывается строго в ортонормированном базисе камеры (`right`, `up`, `forward`), благодаря чему перетаскивание модели ПКМ/СКМ совпадает с направлением курсора при любых азимутах и углах возвышения (включая поворот на `180°`).
- **Динамический центр вращения орбиты (`resolveOrbitPivot`, `createOrbitDragAnchor`, `applyOrbitRotationFromAnchor`)**: в начале жеста вращения (ЛКМ в 3D-окне) из центра активной камеры (NDC `(0, 0)`) выпускается луч (`THREE.Raycaster`) по видимым твёрдым сеткам CAD-деталей, FEM-поверхностей и осколков (без сетки/осей и вспомогательных оверлеев):
  - при попадании луча в объект точка пересечения на поверхности фиксируется как центр оси вращения на весь жест (`pivotSource = 'object'`; в перспективной проекции цель и радиус плавно перепривязываются к точке попадания без скачка кадра, в ортогональной — масштаб фрустума `radius` сохраняется);
  - при промахе луча центром оси вращения выступает начало мировых координат `(0, 0, 0)` (`pivotSource = 'origin'`); камера и цель вращаются жёстко в локальном базисе относительно `(0, 0, 0)` без скачка кадра и без накопления дрейфа, сохраняя точное расстояние `|eye - (0, 0, 0)|` и экранную позицию начала координат.
- **Указатель центра вращения (`computeOrbitPivotIndicatorState`, `data-testid="orbit-pivot-indicator"`)**: минималистичное перекрестие из четырёх тонких полосок (без кружка и центральной точки) плавно отображается в центре 3D-проекции (в одиночном режиме — `50% / 50%`, в режиме 4 проекций — `25% / 25%`) **только во время активного вращения вокруг точки на объекте** и скрывается в покое и при вращении вокруг `(0, 0, 0)`.

---

## 5. Принятые архитектурные и инженерные решения (Decisions & Rationale)

В этом разделе собраны все фундаментальные решения, принятые и реализованные в ходе фаз **P0 (Foundation)**, **P1 (Architecture)** и **P2 (Agent ↔ System Contract)**, с подробным объяснением причин их выбора.

---

### 5.1. `[DECISION-UNITS-1]` Контракт единиц измерения: миллиметры (`mm`) на границе MCP, строгое СИ внутри ядра
- **Связанные документы и задачи**: [`docs/UNITS.md`](docs/UNITS.md), `P2-T1`, `P2-T2`, `P2-T26`, `P2-T27`, `P2-T29`, `P2-T30`, `P2-T32`, `P2-T34`, `P2-T36`.
- **Почему принято**:
  1. ИИ-агенты (LLM) и инженеры-машиностроители по умолчанию мыслят в **миллиметрах** (`width: 100`, `radius: 5`, `module: 2`, шаг резьбы `pitch: 1.5`). Когда ранний API ожидал метры (`m`) на входе, но возвращал прогибы МКЭ в `mm` и напряжения в `MPa`, любая передача `100` (вместо `0.1`) приводила к катастрофической ошибке масштаба: линейные размеры завышались в $10^3$ раз, площадь — в $10^6$ раз, объём и масса — в $10^9$ раз (кронштейн весил 392 тонны), а изгибные напряжения в МКЭ занижались в $10^6$ раз.
  2. В то же время внутри численных решателей (`mcp-cad-core`, `mcp-cad-fea`, `mcp-cad-physics`) переписывать уравнения упругости, плотности и динамики под миллиметры опасно из-за несогласованности производных единиц СИ ($\text{Па} = \text{Н}/\text{м}^2$, $\text{кг}/\text{м}^3$, $g = 9.81\text{ м/с}^2$) и калибровки допусков тесселяции/сварки вершин.
- **Что именно реализовано**:
  - **На границе MCP API (`crates/mcp-cad-server/src/tools/*.rs`)**: по умолчанию `EngineState::length_unit = LengthUnit::Mm` (`"mm"`). Все линейные входы и выходы (`width`, `height`, `depth`, `radius`, `module`, `pitch`, `position`, `translation`, `bounding_box`, `dimensions`, `center_of_mass`, `anchor_a`/`anchor_b`, `chord_tolerance`, радиусы и центроиды граней, а также узлы планов `optimize_feature_tree` и вершины меш-операндов в `get_feature_tree`) принимаются и возвращаются в `mm`, площади — в `mm²`, объёмы — в `mm³`, ускорение свободного падения `gravity` в `get_simulation_metrics_json` — в `mm/s²` с точной `f64`-разрядностью (с дублированием эталонных СИ-полей `volume_m3`, `surface_area_m2`, `mass_kg`, `gravity_m_s2`).
  - **Фиксированные инженерные единицы**: сила — `N`, момент — `N·m`, напряжение и давление — `MPa`, модуль Юнга — `GPa`, перемещение МКЭ — `mm`, масса — `kg`, плотность — `kg/m³`, углы в CAD и пределах `limits` вращательных шарниров — `deg`, угловая скорость — `rad/s`, время — `s` (`step_size_ms` — `ms`).
  - **Переключение и локальное переопределение**: инструмент №29 `set_units({"length_unit": "mm" | "m"})` меняет единицу сессии, а любой инструмент принимает опциональный аргумент `"length_unit": "mm" | "m"` для одиночного вызова (`state.resolve_length_unit(args)`), который также пробрасывается в `attach_auto_check_if_enabled` (`P2-T30`).
  - **Формат `.stl` на диске**: координаты вершин внутри файлов `.stl` (`export_stl`, `import_stl`) хранятся во внутренних единицах ядра — **метрах СИ (`m`)** (`"stl_vertex_unit": "m"`), чтобы избежать двойного масштабирования при round-trip экспорте/импорте между подсистемами.
  - **Эвристический контроль масштаба (`check_scale_sanity`)**: мутирующие инструменты возвращают массив `warnings: []`, предупреждающий агента при подозрительных размерах (`SCALE_TOO_LARGE` при габарите $> 10\text{ м}$, `SCALE_TOO_SMALL` при $< 0.1\text{ мм}$, `SCALE_EXTREME_VOLUME`, `WHEEL_RIM_SCALE` при диаметре диска $< 150\text{ мм}`).

---

### 5.2. `[DECISION-FACES-1..4]` Топологическое именование граней (`face_ids` / `FaceInfo`) и семантические селекторы `FaceSelector`
- **Связанные документы и задачи**: [`docs/FACE_NAMING_DESIGN.md`](docs/FACE_NAMING_DESIGN.md), `P2-T5`, `P2-T6`, `P2-T7`, `P2-T8`, `P2-T14`.
- **Почему принято**:
  1. У LLM-агентов отсутствует пространственное зрение: требовать от агента вычислять мировые координаты узлов для приложения силы МКЭ или угадывать, какая грань повернутой детали соответствует `min_x` / `max_z`, приводило к ошибкам закрепления и промахам мимо поверхности детали.
  2. Эвристический детектор `inspect_geometry` (`detected_planar_faces`) видел только плоские кластеры, не распознавал цилиндрические отверстия (`Cylinder`), конусы (`Cone`) и винтовые канавки (`Helical`), а для кольцевого торца втулки возвращал центроид `[0, 0, z]` в пустоте центрального отверстия.
- **Что именно реализовано**:
  - В `TriangleMesh` (`topology.rs`) добавлены параллельный массив `face_ids: Vec<u32>` (по одному ID на треугольник, `#[serde(default, skip_serializing_if = "Vec::is_empty")]`) и реестр `faces: Vec<FaceInfo>` с полями `id`, `name`, `aliases`, `role`, `kind` (`Plane`, `Cylinder`, `Cone`, `Sphere`, `Torus`, `Helical`, `Other`), `origin_feature`, `area`, `centroid`, `sample_point` (точка, гарантированно лежащая на металле грани, а не в пустоте отверстия!), `normal_or_axis`, `radius`, `triangles_count`.
  - **Двухуровневая схема имён**: базовый примитив (`node_idx == 0`) получает короткие имена (`"top"`, `"bottom"`, `"cap_top"`, `"cap_bottom"`, `"side"`, `"left"`, `"right"`, `"front"`, `"back"`) и квалифицированные алиасы (`"feat_0:cap_top"`, `"<uuid>:cap_top"`). Вырезы (`cut_hole`, `cut_helical_groove`, `boolean_difference`) маркируют новые внутренние поверхности как `"hole_wall:feat_k"` (с коротким алиасом `"hole_wall"`, если отверстие одно) и `"cut:feat_k:<role>"`.
  - **Сохранение сквозь CSG и постобработку (`csg.rs`)**: `CsgPolygon` хранит `face_id`; в `BspNode::polygons_from_mesh` слияние соседних треугольников в квад, в `optimize_coplanar_delaunay_edges` перевороты рёбер и в `smooth_coplanar_interior_vertices` сглаживание **строго запрещены через границу разных `face_id`**, благодаря чему границы конструктивных граней остаются геометрически точными.
  - **Проекционная привязка МКЭ (`crates/mcp-cad-fea/src/boundary.rs`)**: поскольку воксельная сетка `TET4` имеет ступенчатую границу, метод `match_surface_nodes_and_weights` проецирует внешние узлы тетра-сетки на треугольники выбранной CAD-грани (`point_to_triangle_distance_3d` в пределах шага сетки) и распределяет узловые силы пропорционально грузовой площади, сохраняя главный вектор силы с относительной точностью $< 10^{-9}$.

---

### 5.3. `[DECISION-ERRORS]` Двухуровневый контракт ошибок MCP и структурированный `ErrorEnvelope`
- **Связанные документы и задачи**: [`docs/MCP_API_REFERENCE.md`](docs/MCP_API_REFERENCE.md), `P0-T4`, `P2-T3`, `P2-T11`, `P2-T16`, `P2-T22`, `P2-T23`.
- **Почему принято**:
  1. По спецификации MCP `2024-11-05` возврат протокольной ошибки JSON-RPC (`error: {code: -32602}`) при ошибке бизнес-логики инструмента заставляет некоторые MCP-клиенты (Claude Desktop, Antigravity) считать сам канал связи неисправным или скрывать тело ответа от LLM.
  2. Простая текстовая строка ошибки не давала агенту однозначного указания, какой именно аргумент невалиден и какие идентификаторы (`part_id`, `face`, `primitive_type`) реально доступны в текущей сессии.
- **Что именно реализовано**:
  - Верхнеуровневое поле JSON-RPC `"error"` (`-32700`..`-32603`) используется **только** для синтаксических и протокольных нарушений JSON-RPC до вызова диспетчера инструментов.
  - Все ошибки выполнения инструментов (`ServerError`) возвращаются в успешном JSON-RPC конверте с флагом **`result.isError = true`** и JSON-строкой `ErrorEnvelope` в `result.content[0].text`:
    ```json
    {
      "error": {
        "code": "PART_NOT_FOUND",
        "message": "Part not found: shaft_pin",
        "param": "part_id",
        "hint": "Part 'shaft_pin' was not found. Available parts: [part-1]. Inspect parts via 'list_parts' or create it with 'create_part'.",
        "retryable": false,
        "details": { "part_id": "shaft_pin", "available_parts": ["part-1"] }
      }
    }
    ```
  - Внедрено **37 стабильных машиночитаемых кодов** (`PART_NOT_FOUND`, `FEATURE_NOT_FOUND`, `JOINT_NOT_FOUND`, `FACE_NOT_FOUND`, `AMBIGUOUS_FACE_SELECTOR`, `FRAME_OUT_OF_RANGE`, `INVALID_ARGUMENT`, `FEA_UNCONSTRAINED`, `FEA_NO_LOADS`, `PROJECT_SCHEMA_MISMATCH` и др.) с автоматическим заполнением списка существующих деталей (`available_parts`), граней (`available_faces`) и пресетов материалов (`builtin_materials`).

---

### 5.4. `[DECISION-REQUIREMENTS-REVISION]` Слой инженерных требований, счётчик ревизий `Part::revision` и защита от ложного `STALE`
- **Связанные задачи**: `P2-T9`, `P2-T24`, `P2-T27`, `P2-T30`.
- **Почему принято**:
  1. ИИ-агенты склонны пропускать ручную перепроверку массы, габаритов и запаса прочности после модификации параметров детали. Декларативный инструмент `set_requirements` с флагом `auto_check: true` перекладывает контроль инвариантов на сам сервер: каждый мутирующий вызов автоматически дописывает `requirements_status: {passed, failed, stale}` в свой JSON-ответ.
  2. Автоматически перезапускать 3D МКЭ (`run_fea_analysis`) после каждого чиха в DAG нельзя из-за высокой вычислительной стоимости (сотни миллисекунд — секунды). Вместо этого в `Part` введён монотонный счётчик `revision: u64`, а в `EngineState` сохраняется ревизия детали на момент последнего расчёта МКЭ (`last_fea_revisions`). Если геометрия детали изменилась (`part.revision != fea_revision`), требование `min_safety_factor` и сводка `get_scene_summary.last_fea` мгновенно переходят в статус **`STALE`**, сигнализируя агенту о необходимости перезапустить `run_fea_analysis`.
  3. **Защита от ложного устаревания (`P2-T24`, `P2-T27`)**: обнаружено, что смена разрешения триангуляции в `export_stl` (который по умолчанию рендерит сетку с качеством `"fine"`) или `tessellate_part`, а также вызов `optimize_feature_tree(apply: true)`, когда ни одно правило оптимизации не сработало (`applied_rules.is_empty()`), не меняют параметрическую геометрию детали. Поэтому `Part::tessellate` и холостой `Part::optimize_dag` **не инкрементируют `part.revision`**, сохраняя результаты МКЭ в актуальном статусе `FRESH` / `PASS`.

---

### 5.5. `[DECISION-TRANSACTIONAL-STATE]` Атомарная транзакционность мутаций, сохранение шарниров при редактировании геометрии и персистентность
- **Связанные задачи**: `P0-T11`, `P2-T4`, `P2-T12`, `P2-T15`, `P2-T17`, `P2-T18`, `P2-T19`, `P2-T23`, `P2-T33`.
- **Почему принято и что реализовано**:
  1. **Полный транзакционный откат при ошибках (`P2-T12`, `P2-T17`, `P2-T19`, `P2-T24`)**:
     - В `batch_cad_operations` при сбое любого шага состояние сцены откатывается целиком, включая клонированный физический мир `state.physics_world.clone()` (`PhysicsWorld: Clone`).
     - В `modify_feature`, `optimize_feature_tree`, `tessellate_part` и `export_stl` перед пересборкой сохраняется снимок `(dag, mesh, cached_mesh, cached_settings, revision)`: если `rebuild()` или валидация параметров завершается ошибкой, деталь остаётся в 100% консистентном предыдущем состоянии.
     - В `PhysicsWorld::set_joint_motor` запись `record.motor` обновляется атомарно после проверки типа шарнира в `f64`-решателе, а установка мотора на `CadJointType::Gear`, `Fixed` и `Spherical` отклоняется с `INVALID_JOINT_CONFIGURATION` (без переполнений `f32`, с `f64`-порогом `MAX_MOTOR_PARAM_F64 = 1.0e30`).
  2. **Обновление коллайдеров на месте без потери шарниров (`PhysicsWorld::update_part_collider`, `P2-T18`, `P4-T2`)**:
     - Ранее при выполнении `boolean_*`, `transform_part` или `optimize_feature_tree` деталь перерегистрировалась в физическом мире через `remove_part` + `add_part`, что побочным эффектом уничтожало все привязанные к ней шарниры (`joints`) и зубчатые передачи (`gear_constraints`), а при вызове `add_feature_primitive` / `cut_hole` / `modify_feature` коллайдер в `physics_world` вообще не обновлялся.
     - Реализован метод `PhysicsWorld::update_part_collider(&mut self, part: &Part)`, который пересоздаёт `Collider` (`ColliderShape` в `f64`) и пересчитывает массу, локальный центр масс и точный 3×3 тензор инерции (`MassProperties::from_part` с учётом полостей и отверстий) непосредственно на существующем `BodyHandle`, сохраняя все шарниры, приводы и флаг неподвижности `!part.is_fixed`.
  3. **Персистентность без раздувания файлов (`save_project` / `load_project`, `P2-T4`)**:
     - Файл проекта (`schema_version = "1.0.0"`) сохраняет единицы измерения, кастомные материалы, параметрические деревья `FeatureTree` деталей, требования и шарниры с моторами, но **не сериализует полигональные сетки процедурных деталей** (`mesh` восстанавливается детерминированно через `part.rebuild()` при `load_project`). Исключение сделано только для импортированных STL-деталей через узел `FeatureOp::ImportedMesh` (`P2-T33`).

---

### 5.6. `[DECISION-MESH-QUALITY-CBO]` Геометрические инварианты примитивов, двухфазная постобработка CSG, конформная винтовая нарезка и барьерные правила CBO (`R1`–`R5`)
- **Связанные задачи**: `P0-T1`..`P0-T10`, `P2-T15`, `P2-T20`, `P2-T23`, `P2-T25`, `P2-T28`, `P2-T31`, `P3-T11`, `P3-T17`.
- **Почему принято и что реализовано**:
  1. **Ориентация крышек и избавление от игольчатых треугольников (`Sliver Triangles`, `< 1°` и `< 5°`)**:
     - Исправлен обход колец в `add_bridged_ring_strip_2d` и `add_halving_ring_transition_2d` (`P0-T1`), гарантирующий внешние нормали ($\mathbf{n}\cdot(\pm\mathbf{Z}) > 0$) и положительный объём `signed_volume() > 0`.
     - Внедрено конформное геометрическое разрежение колец 2-к-1 (и 3-к-1 для нечётного числа сегментов) к полюсам конусов (`create_cone`), торцевым крышкам неполных тел вращения (`create_revolve` с точками Штейнера Бойера–Уотсона и флипами Делоне) и коническим фаскам многогранных призм (`create_polygon_prism`), а также удвоение колец 1-к-2 (`add_doubling_ring_transition_2d`) и точная радиальная проекция O-grid вокруг болтовых отверстий и пропорциональное масштабирование зазоров `safe_clamp` для малых колёсных дисков (`create_wheel_rim`, `P0-T5`, `P0-T6`, `P0-T10`, `P2-T15`, `P2-T23`, `P3-T11`).
  2. **Двухфазная постобработка BSP-CSG и соосный манифольдный генератор `cut_helical_groove` (`crates/mcp-cad-core/src/csg.rs`, `P0-T7`, `P3-T11`)**:
     - Классическое разбиение полигонов плоскостями BSP порождает избыточные коллинеарные вершины и узкие клинья на касательных пересечениях (например, `cut_hole`). Реализован конвейер `optimize_csg_mesh_quality` (слияние копланарных треугольников одной грани в выпуклые квады до клиппинга, коалесценция нетронутых поддеревьев, удаление избыточных вершин на рёбрах через 1-ring ear-clipping и Link-Condition edge collapse, вставка точек Штейнера в вееры к дугам отверстий и флипы Делоне), обеспечивающий выполнение тождеств объёма $V(A \cup B) + V(A \cap B) = V(A) + V(B)$ с точностью $< 1\%$ и `t_junctions_count == 0`.
     - Для соосных операций сверления, конической заточки и винтовой нарезки (`try_cut_coaxial_through_bore`, `try_union_coaxial_cone`, `try_cut_coaxial_helical_groove`, `P3-T11`, `P3-T17`) реализовано прямое построение водонепроницаемого 2-многообразия в цилиндрических координатах $(r(\theta, z), \theta, z)$ с удвоением колец 1-к-2 на торцевых крышках и плавным сбегом канавки, что полностью исключает открытые граничные рёбра и клиновидные треугольники (`0.00% < 5°`, `genus = 1` на `T08_hex_nut_m10` и `genus = 0` на спиральном сверле с конической вершиной). Для заготовок, смещённых с оси `Z` или наклонённых/повёрнутых через `position`/`rotation_deg`/`transform_part`, детектор `detect_coaxial_workpiece_frame` (по нормали `cap_bottom`/`cap_top` и аппроксимации окружности по Косе `fit_circle_center_2d`) и хелпер `execute_coaxial_in_local_frame` переносят меш в локальную СК заготовки и возвращают обратно через `TriangleMesh::apply_rot_and_shift` с сохранением всех `face_ids`, а `default_helical_start_z` при опущенном `start_z` выбирает `bounding_box.min[2]` для прямостоящих деталей и `-0.5 * axial_span` для наклонённых.
  3. **Корректность правил перезаписи Cost-Based Query Optimizer (`crates/mcp-cad-core/src/query_optimizer.rs`, `P0-T9`, `P2-T20`, `P2-T25`, `P2-T28`, `P2-T31`)**:
     - В правилах `R1` (свёртка трансформаций и проталкивание сдвига в корневой примитив, включая `AddSpurGear` и `AddWheelRim`), `R2` (отсечение непересекающихся по AABB вырезов и дубликатов отверстий), `R3` (пакетная группировка вычитаний по Де Моргану), `R4` (замена соосного цилиндра и сквозного отверстия на однопроходный кольцевой `AddRevolve`) и `R5` (слияние шестигранной призмы, отверстия и резьбы) введено понятие **барьерных узлов (`Transform`, аддитивных `Add*`, `BooleanUnionMesh`, `BooleanIntersectionMesh`)**: оптимизатор никогда не переносит и не группирует вычитания (`CutHole`) через промежуточную трансформацию или добавленную бобышку.
     - Оценка `estimate_primitive_aabb` учитывает точный описанный радиус $N$-угольника $R = \frac{w}{2\cos(\pi/\text{sides})}$, габариты шестерён/ободов со ступицами и матрицу поворота Эйлера `rotation_deg`.
     - Любой физический план принимается только после верификации: `validate_mesh == PASS`, сохранение рода поверхности `genus_before == genus_after` и расхождение объёма $\Delta V / V \le 1\%$.

---

### 5.7. `[DECISION-KERNEL-ADR0001]` Выбор целевого геометрического ядра и консолидация архитектуры `TS -> Rust`
- **Связанные документы и задачи**: [`docs/adr/0001-geometry-kernel.md`](docs/adr/0001-geometry-kernel.md), [`docs/MIGRATION_TS_TO_RUST.md`](docs/MIGRATION_TS_TO_RUST.md), [`docs/BENCH_BASELINE_RUST.md`](docs/BENCH_BASELINE_RUST.md), [`docs/agent_tasks/P1-T4-report.md`](docs/agent_tasks/P1-T4-report.md), `P1-T1`..`P1-T4`.
- **Почему принято**:
  1. На сложных многошаговых пересечениях криволинейных сеток (например, внутренняя метрическая резьба гайки М10 `cut_helical_groove` в `T08_hex_nut_m10` или цепочка `union + difference` на фланцевой втулке) текущий BSP-CSG (`csg.rs`) чувствителен к почти копланарным граням и может оставлять открытые граничные рёбра (`open_boundary_edges > 0`) при времени выполнения ~940 мс.
  2. Экспериментальная проверка 4 кандидатов в изолированных спайках (`spikes/manifold_rust` и `spikes/monstertruck_brep`) доказала:
     - **`manifold-rust v0.19.2` (Pure Rust порт Manifold, `Apache-2.0`)** работает в **37–188 раз быстрее** текущего BSP-CSG (`5–25 мс` против `940 мс`), математически гарантирует замкнутое 2-многообразие (`open_edges = 0`, `is_watertight = true` как на фланцевой втулке, так и на резьбе гайки М10 `T08` за `18.87 мс`) и нативно переносит `MeshGLP::face_id` с погрешностью площади граней `0.0000%`.
     - **`monstertruck v0.4.1` (Pure Rust B-Rep)** отлично подходит для аналитического экспорта в стандарт **ISO 10303-21 STEP** (`monstertruck-step`, `1.25 мс`), но его триангулятор `monstertruck-meshing` сбрасывает `FaceID` и генерирует 11.7% игольчатых треугольников.
  3. Поэтому утверждена **гибридная Pure-Rust стратегия**: `manifold-rust v0.19.2` как основное ядро булевых операций и сквозного переноса `face_ids` (пакет задач `P1-K1..P1-K5` в `agent_prompts/P1_kernel_migration.md`) + опциональный `monstertruck-step` (`P1-K6`) для экспорта аналитического дерева в формат STEP.

---

### 5.8. `[DECISION-AGENT-UX]` Самодостаточность контекста ИИ-агента в Antigravity / Claude Desktop (по итогам ревью работы агента)
- **Контекст (проблема из практики)**: При подключении `mcp-cad-server` в Google Antigravity внешний ИИ-агент тратил шаги на чтение исходных файлов проекта (`primitives.rs`, `dag.rs`, `main.rs`) по трём причинам и сталкивался с двумя блокерами:
  1. **Причина 1 (`primitives.rs`)**: В кратких инструкциях не было таблицы координатных привязок примитивов (где $Z=0$, центрированы ли цилиндр и конус в $[-h/2, +h/2]$, где основание `radius_bottom` и вершина `radius_top` конуса).
  2. **Причина 2 (`dag.rs`)**: Не было явно сказано, что последовательные вызовы `add_feature_primitive` на одной детали автоматически объединяются через `csg_union`, а не перезаписывают друг друга.
  3. **Причина 3 и Блокер 1 (`main.rs` / `open_preview_window`)**: При стандартном запуске MCP по `stdio` без флага `--gui` вызов `open_preview_window` возвращал отказ `"status": "headless"`, вынуждая агента искать в `main.rs` обходной CLI-флаг `--stl <path>`.
  4. **Блокер 2 (`validate_mesh` на сверле `cut_helical_groove`)**: Строгий порог `Sliver quality gate` (`min_angle < 1°` или `> 1%` треугольников `< 5°`) помечал полностью водонепроницаемую производственную геометрию спирального сверла как `status: "FAIL"`, блокируя конвейер агента.
- **Принятое решение**:
  1. Зафиксировать полную таблицу систем координат примитивов и семантику `FeatureTree` (авто-`csg_union` для `add_feature_primitive`, авто-`csg_difference` для `cut_hole` и `cut_helical_groove`) непосредственно в `PROJECT_CONTEXT.md` (разделы 4.1–4.2), `docs/AGENT_GUIDE.md`, `initialize.instructions` (`protocol.rs`) и в задачах `P2-T37..P2-T39` в `TASKS.md`.
  2. Реализовать в `open_preview_window` (`P2-T37`) автоматический экспорт временного STL и порождение фонового GUI-процесса `mcp-cad-server --stl <path>` при вызове из headless `stdio`-сессии.
  3. Разделить в `validate_mesh` (`P2-T38`) фатальные нарушения топологии тела (`FAIL`: дыры, не-многообразие, самопересечения, вырожденный объём) и предупреждения об узких треугольниках на острых кромках винтовых канавок (`WARN` при `is_watertight == true` и `self_intersections == 0`).

---

## 6. Внешние зависимости и совместимые версии

| Crate | Версия | Область применения |
|---|---|---|
| `nalgebra` | `^0.33` | Линейная алгебра, векторы, матрицы вращения Эйлера, `f64` Index-2 DAE/KKT физика и МКЭ-расчёты |
| `mcp-cad-physics` *(внутр.)* | `0.1.0` | Собственный Pure-Rust `f64` многотельный решатель (`MultiBodySolver`, `TriMeshBvh`, GJK/EPA, конус Кулона; `rapier3d` полностью удалён в `P4-T6`) |
| `wgpu` | `^22.0` | Кроссплатформенный графический API (DX12 / Vulkan / Lavapipe) |
| `winit` | `^0.30` | Нативное окно предпросмотра 3D-сцены и цикл событий |
| `tokio` | `^1.40` | Асинхронный рантайм (`features = ["full"]`) |
| `axum` | `^0.7` | HTTP/SSE сервер для сетевого режима MCP |
| `serde` / `serde_json` | `^1.0` | Сериализация JSON-RPC 2.0, деревьев DAG и файлов проектов |
| `image` / `base64` | `^0.25` / `^0.22` | Кодирование оффскрин-снимков в PNG и Base64 для мультимодальных LLM |
| `thiserror` / `anyhow` | `^1.0` | Типизированные ошибки в библиотечных крейтах и `ErrorEnvelope` на сервере |
| `tracing` / `tracing-subscriber` | `^0.1` / `^0.3` | Структурированное логирование (строго в `stderr`!) |
| `uuid` | `^1.10` | Стабильные идентификаторы узлов DAG (`v4`) |

---

## 7. Конвенции кодирования и стандарты верификации

1. **Безопасность и отсутствие паник (`No Panics`)**:
   - В библиотечных крейтах запрещены неконтролируемые `.unwrap()` / `.expect()` и `f64::clamp` с невалидированными границами `min > max` (используется `safe_clamp` и проверка `is_finite()`).
   - Любая ошибка параметров возвращается как `Result<T, CadError / ServerError>` и преобразуется в структурированный JSON `ErrorEnvelope`.
2. **Чистота потока `stdout` в режиме `stdio`**:
   - В режиме `--mode stdio` поток `stdout` используется **исключительно** для сообщений JSON-RPC 2.0. Любой вывод логов (`tracing`, `eprintln!`) направляется строго в `std::io::stderr`.
3. **Статус автоматического тестирования (актуализировано в `P5-T129` от 07.12.2026)**:
   - **Проверено в `P5-T129` (сохранение формы не-коробчатой базы в `applyHolesToMesh` (`src/cad/primitives.ts`): AABB-пластина только для коробчатых баз (`isAxisAlignedBoxMesh`), остальные базы — BSP CSG-вычитание резца с замыканием швов `stitchCsgTJunctions` (`src/cad/csg_bsp.ts`), соосные сквозные отверстия в размещённых корнях `cylinder`/`polygon_prism` — точный параметрический путь; знако-корректный фильтр границ по X; тест `verifies P5-T129` в `src/cad/cad_engine.test.ts`; Rust-код не менялся):**
     - `npm test` (все **17** TypeScript-сьютов из `package.json` `"test"`): **226/226 PASS** (`0 failed`); `npm run lint` (`tsc --noEmit`): **0** ошибок; `npm run build` (`vite build`): **PASS** (`0` ошибок).
   - **Проверено в `P5-T128` (строгая проверка строкового типа ненулевого `angle_unit` в TS `sweep_joint` (`src/cad/mcp_dispatcher.ts`, helper `parseAngleUnitArg`) в паритете с Rust `physics.rs`; тест `verifies P5-T128` в `src/cad/cad_engine.test.ts`; Rust-код не менялся):**
     - `npm test` (все **17** TypeScript-сьютов из `package.json` `"test"`): **225/225 PASS** (`0 failed`); `npm run lint` (`tsc --noEmit`): **0** ошибок; `npm run build` (`vite build`): **PASS** (`0` ошибок).
   - **Проверено в `P5-T127` (строгая валидация JSON-типов и непустых строк `part_id` / `quality` и конечных чисел `chord_tolerance` / `angular_tolerance_deg` / `max_edge_length` в Rust `tessellate_part` (`crates/mcp-cad-server/src/tools/cad.rs`) до тесселяции + откат сетки/кэша/`revision` при ошибке тесселяции; тесты `test_p5_t127_*` в `cad.rs` и `tests/mcp_contract_tests.rs`; TS-код не менялся):**
     - `cargo test -p mcp-cad-server --lib`: **108/108 PASS**; `--test mcp_contract_tests`: **79/79 PASS**; `cargo clippy --workspace --all-targets -- -D warnings`: **0** предупреждений; `npm test`: **224/224 PASS**.
   - **Проверено в `P5-T126` (согласование диапазона `pressure_angle_deg` с контрактом `(0.0, 90.0)` в `create_spur_gear_with_settings` (`crates/mcp-cad-core/src/primitives.rs`: `< 90.0` вместо `< 89.0` + проверка конечности) и явный отказ `CadError::InvalidParameter` вне диапазона в ветке `AddSpurGear` функции `FeatureTree::evaluate` (`dag.rs`); тесты `test_p5_t126_*` в `primitives.rs` и `tests/dag_tests.rs`; TS-код не менялся):**
     - `cargo test -p mcp-cad-core`: **148/148 PASS** (`--lib` **90/90**, `csg_invariants` **10/10**, `dag_tests` **17/17**, `primitive_invariants` **25/25**, `tessellation_tests` **6/6**); `cargo test -p mcp-cad-server --lib`: **107/107 PASS**; `--test mcp_contract_tests`: **78/78 PASS**; `cargo clippy --workspace --all-targets -- -D warnings`: **0** предупреждений.
   - **Проверено в `P5-T125` (строгий парсинг базовых физических параметров материала (`density`, `youngs_modulus_*`, `poissons_ratio`, `yield_strength_*` и их алиасов, вкл. затенённые) в TS `normalizeMaterialSpec` (`src/cad/materials.ts`) и `define_material` (`src/cad/mcp_dispatcher.ts`); тест `verifies P5-T125` в `src/cad/cad_engine.test.ts`; Rust-код не менялся):**
     - `npm test` (все **17** TypeScript-сьютов из `package.json` `"test"`): **224/224 PASS** (`0 failed`); `npm run lint` (`tsc --noEmit`): **0** ошибок; `npm run build` (`vite build`): **PASS** (`0` ошибок).
   - **Проверено в `P5-T124` (строгая валидация JSON-типов и диапазонов аргументов Rust `sculpt_stroke` / `subdivide_mesh` в `crates/mcp-cad-server/src/tools/cad.rs`: `iterations in 1..=3`, `radial_count in 1..=32` без молчаливого зажима, непустой `part_id`, строгий разбор `points`; схемы `tools/list` и `docs/MCP_API_REFERENCE.md` §44–45):**
     - `cargo test -p mcp-cad-server --lib`: **107/107 PASS**; `--test mcp_contract_tests`: **78/78 PASS**; `cargo clippy --workspace --all-targets -- -D warnings`: **0** предупреждений; `npm test` (все **17** TS-сьютов): **223/223 PASS** (TS-код не менялся).
   - **Проверено в `P5-T123` (стабилизация внешнего цикла Augmented Lagrangian самоконтакта трещин в `solve_dynamic_hht_coupled_with_frames` (`crates/mcp-cad-fea/src/dynamics.rs`) и Rayleigh-демпфирование по умолчанию `c_M = 60 1/с`, `c_K = 2e-5 с` для `fracture_topology_mode: "face_splitting"` в `bake_coupled_simulation` (`crates/mcp-cad-server/src/tools/coupled_sim.rs`); сквозной тест полного цикла раскрытие→смыкание в `mcp_contract_tests.rs`):**
     - `cargo test -p mcp-cad-fea --no-fail-fast`: **94/94 PASS** (`4` предсуществующих `#[ignore]`); `cargo test -p mcp-cad-server --lib`: **106/106 PASS**; `--test mcp_contract_tests`: **77/77 PASS**; `gear_kinematic_test`: **2/3** (предсуществующее падение, `P5-T131`); `cargo clippy --workspace --all-targets -- -D warnings`: **0** предупреждений; `npm test`: **223/223 PASS**.
   - **Проверено в `P5-T122` (быстрый путь `createHelicalDrillMesh` в `case 'cut_helical_groove'` функции `evaluateFeatureTree` (`src/cad/primitives.ts`) ограничен нетрансформированным корнем `cylinder` или пустой деталью; тест `verifies P5-T122` в `src/cad/cad_engine.test.ts`; Rust-код не менялся):**
     - `npm test` (все **17** TypeScript-сьютов из `package.json` `"test"`): **223/223 PASS** (`0 failed`); `npm run lint` (`tsc --noEmit`): **0** ошибок; `npm run build` (`vite build`): **PASS** (`0` ошибок).
   - **Проверено в `P5-T121` (сброс `basePrimitiveNode = null` при ненулевых `position`/`rotation_deg` корневого примитива в `evaluateFeatureTree` (`src/cad/primitives.ts`) и тест `verifies P5-T121` в `src/cad/cad_engine.test.ts`; Rust-код не менялся):**
     - `npm test` (все **17** TypeScript-сьютов из `package.json` `"test"`): **222/222 PASS** (`0 failed`); `npm run lint` (`tsc --noEmit`): **0** ошибок; `npm run build` (`vite build`): **PASS** (`0` ошибок).
   - **Проверено в `P5-T120` (защита запечённых Live-Sync деталей с параметрическим корнем и узлами `boolean_*`/`sculpt_stroke` без бинарных буферов в `evaluateFeatureTree` (`src/cad/primitives.ts`), сохранение скульптурных типов `DagNodeType` в `VALID_DAG_NODE_TYPES` (`src/cad/live_sync_adapter.ts`) и тесты в `cad_engine.test.ts`, `live_sync_adapter.test.ts` и `crates/mcp-cad-server/src/live_sync.rs`):**
     - `cargo test -p mcp-cad-server --lib --no-fail-fast`: **105/105 PASS** (`0 failed`); `cargo test -p mcp-cad-server --test mcp_contract_tests --no-fail-fast`: **76/76 PASS** (`0 failed`); `cargo clippy --workspace --all-targets -- -D warnings`: **0** предупреждений и **0** ошибок;
     - `npm test` (все **17** TypeScript-сьютов из `package.json` `"test"`): **221/221 PASS** (`0 failed`); `npm run lint` (`tsc --noEmit`): **0** ошибок; `npm run build` (`vite build`): **PASS** (`0` ошибок).
   - **Проверено в `P5-T119` (бесколлизионная генерация `part.id` в `handleAddPrimitive` / `buildPrimitivePart` в `src/hooks/useScenePresets.ts`, `resolveIndexedPartId` / `appendPartWithUniqueId` в `src/cad/native_bridge.ts` и тест `verifies P5-T119` в `src/cad/cad_engine.test.ts`):**
     - `npm test` (все **17** TypeScript-сьютов из `package.json` `"test"`): **219/219 PASS** (`0 failed`); `npm run lint` (`tsc --noEmit`): **0** ошибок; `npm run build` (`vite build`): **PASS** (`0` ошибок).
   - **Проверено в `P5-T118` (фильтрация `null`-значений необязательных параметров DAG в `buildDagInspectorEntries` в `src/cad/dag_inspector.ts` и unit-тест в `src/cad/__tests__/dag_inspector.test.ts`):**
     - `npm test` (все **17** TypeScript-сьютов из `package.json` `"test"`): **218/218 PASS** (`0 failed`); `npm run lint` (`tsc --noEmit`): **0** ошибок; `npm run build` (`vite build`): **PASS** (`0` ошибок).
   - **Проверено в `P5-T117` (подключение 2 пропущенных TS-сьютов `src/cad/reference_views.test.ts` (`5/5`) и `src/cad/__tests__/sculpt_engine.test.ts` (`11/11`) в `package.json` `"test"`, синхронизация счётчика 17 TS-сьютов в `README.md` и регрессионный тест `verifies P5-T117` в `src/cad/cad_engine.test.ts`):**
     - `npm test` (все **17** TypeScript-сьютов из `package.json` `"test"`): **217/217 PASS** (`0 failed`); `npm run lint` (`tsc --noEmit`): **0** ошибок; `npm run build` (`vite build`): **PASS** (`0` ошибок).
   - **Проверено в `P5-T59` (поддержка алиаса `hardening_modulus_gpa` в TS `normalizeMaterialSpec` в `src/cad/materials.ts` с приоритетом `hardeningModulusPa` → `hardening_modulus_pa` → `hardening_modulus_gpa`, возврат `hardening_modulus_gpa` и `ultimate_strength_mpa` в TS `define_material` в `src/cad/mcp_dispatcher.ts` в паритете с Rust `cad.rs` и тест `verifies P5-T59` в `src/cad/cad_engine.test.ts`):**
     - `npx --yes tsx --test --test-name-pattern="P5-T59|P5-T31|P5-T37|P5-T27|P5-T1\b" src/cad/cad_engine.test.ts`: **6/6 PASS** (`0 failed`);
     - `npm run build`: **PASS**; `npm test`: **164/168 PASS** (`4` предсуществующих падения по счётчикам раздела `'sculpting'` и инструментов `sculpt_stroke`/`subdivide_mesh` заведены в `TASKS.md` как `P5-T105`); `tsc --noEmit`: **0** ошибок в изменённых файлах (`2` предсуществующие ошибки в `src/cad/__tests__/rust_scene_sync.test.ts:1239,1302` заведены как `P5-T106`).
   - **Проверено в `P5-T55` (устранение всех `15` активных предупреждений `cargo clippy -p mcp-cad-fea --all-targets` без `#[allow(...)]` в `crates/mcp-cad-fea/src/{contact.rs, lib.rs, dynamics.rs, sparse_solver.rs}`: ввод `SelfContactSearchParams` и `TrialKinematicsRef`, `#[derive(Default)]` для `InitialContactOverlapMode`, анализ и замена `is_stale_prev_step` на `const MAX_CACHED_LDLT_REUSE: usize = 8`, слияние `pass_weight`, идиоматические итераторы и срезы):**
     - `cargo clippy -p mcp-cad-fea --all-targets -- -D warnings`: **PASS (`0` предупреждений, `0` ошибок)** (во всём workspace остаётся только `1` предсуществующее `P5-T61` в `coupled_sim.rs:1362`);
     - `cargo test -p mcp-cad-fea` (все 8 не-`#[ignore]` бинарников): **81/81 PASS** (`--lib`: 32, `dynamic_hht_tests`: 9, `deformable_contact_tests`: 5, `nonlinear_elastoplastic_tests`: 4, `fea_tests`: 14, `local_fracture_tests`: 8, `phase5_verification_suite`: 6, `fea_benchmarks`: 3);
     - `npm test`: **166/166 PASS** (`0 failed`, включая `verifies P5-T52`), `npm run lint` (`tsc --noEmit`) & `npm run build` (`vite build`): **PASS** (`0` ошибок).
   - **Проверено в `P5-T51` (строгая валидация отрицательных/нечисловых/нецелых параметров `frame_index`, `time_s`, `contact_friction`, `max_frames`, `dt_ms`/`dt_min_ms`/`dt_max_ms`, `output_fps`, `hht_alpha`, `wait_timeout_ms`, `duration_s` в `coupled_sim.rs`, маршрутизация `FRAME_OUT_OF_RANGE` в `error.rs`, масштабирование `fixed_faces[].tolerance`/`loads[].tolerance` по `length_unit` с документированием в `mod.rs` и `docs/MCP_API_REFERENCE.md` §42, синхронизация док-комментария `CoupledAccuracyLevel::Ultra` и unit-/контрактные тесты):**
     - `cargo test -p mcp-cad-server --lib --no-fail-fast`: **86/86 PASS** (`0 failed`);
     - `cargo test -p mcp-cad-server --test mcp_contract_tests --no-fail-fast`: **66/66 PASS** (`0 failed`);
     - `cargo clippy -p mcp-cad-server --all-targets --no-deps`: **0 новых предупреждений** (остаётся только предсуществующее `P5-T61` в `coupled_sim.rs:1362`);
     - `npx --yes tsx --test --test-name-pattern="P5-T39|P5-T52" src/cad/cad_engine.test.ts`: **2/2 PASS** (`0 failed`); `npm run lint` (`tsc --noEmit`) & `npm run build` (`vite build`): **PASS** (`0` ошибок).
   - **Проверено в `P5-T52` (исправление двух битых GFM-якорей навигации `README.md:16-17`, актуализация бейджа и счётчиков тестов `README.md:9, 326-327`, замена битой ссылки `agent_prompts/P1_kernel_migration.md` в `PROJECT_CONTEXT.md:254` на `docs/agent_tasks/P1-T4-report.md` и автоматический контрактный тест 17 ключевых Markdown-документов `verifies P5-T52` в `src/cad/cad_engine.test.ts`):**
     - `npx --yes tsx --test --test-name-pattern="P5-T52|P5-T40|P5-T32" src/cad/cad_engine.test.ts`: **3/3 PASS** (`0 failed`);
     - Полный прогон всех 12 TypeScript-сьютов (`cad_engine`, `analyze_mechanism`, `destruction_engine`, `ortho_views`, `field_colormaps`, `coupled_sim_stream`, `dag_inspector`, `helix_primitive`, `live_sync_adapter`, `press_simulation`, `rust_scene_sync`, `live_sync_store`): **141/141 PASS** (`0 failed`); `npm run lint` (`tsc --noEmit`) & `npm run build` (`vite build`): **PASS** (`0` ошибок).
   - **Проверено в `P5-T50` (отклонение явных пустых/пробельных/нестроковых `part_id`/`id`/`name` и регистронезависимых зарезервированных ID `"ground"`/`"world"` в TS `create_part` и `import_stl` в `src/cad/mcp_dispatcher.ts` в паритете с Rust `cad.rs` и unit-тестом `verifies P5-T50` в `src/cad/cad_engine.test.ts`):**
     - `npx --yes tsx --test --test-name-pattern="P5-T50|P5-T37|P5-T29|P2-T30" src/cad/cad_engine.test.ts`: **4/4 PASS** (`0 failed`);
     - Полный прогон всех 12 TypeScript-сьютов (`cad_engine`, `analyze_mechanism`, `destruction_engine`, `ortho_views`, `field_colormaps`, `coupled_sim_stream`, `dag_inspector`, `helix_primitive`, `live_sync_adapter`, `press_simulation`, `rust_scene_sync`, `live_sync_store`): **140/140 PASS** (`0 failed`); `npm run lint` (`tsc --noEmit`) & `npm run build` (`vite build`): **PASS** (`0` ошибок).
   - **Проверено в `P5-T49` (учёт `joint.anchorB`, локальных трансформаций деталей `scale -> RPY -> translation` и запечённых мировых позиций `syncedPositions` при формировании мировых `anchor_a`/`anchor_b` для не-grounded, смещённых и зазорно-сдвинутых шарниров в `buildRustSceneSyncPlan` в `src/cad/rust_scene_sync.ts` и unit-тестом `P5-T49` в `src/cad/__tests__/rust_scene_sync.test.ts`):**
     - `npx --yes tsx --test src/cad/__tests__/rust_scene_sync.test.ts`: **10/10 PASS** (`0 failed`);
     - Полный прогон всех 12 TypeScript-сьютов (`cad_engine`, `analyze_mechanism`, `destruction_engine`, `ortho_views`, `field_colormaps`, `coupled_sim_stream`, `dag_inspector`, `helix_primitive`, `live_sync_adapter`, `press_simulation`, `rust_scene_sync`, `live_sync_store`): **139/139 PASS** (`0 failed`); `npm run lint` (`tsc --noEmit`) & `npm run build` (`vite build`): **PASS** (`0` ошибок).
   - **Проверено в `P5-T48` (паритет валидации `joint_type`, регистронезависимой обработки `ground`/`world` для `part_a` и `part_b`, запрета самосоединения `part_a == part_b` и дублирующего `joint_id` (`JOINT_ALREADY_EXISTS`) с бесколлизионной автогенерацией ID в TS `create_joint` в `src/cad/mcp_dispatcher.ts` и unit-тестом `verifies P5-T48` в `src/cad/cad_engine.test.ts`):**
     - `npx --yes tsx --test --test-name-pattern="P5-T48|P5-T44|P5-T36|P5-T34|P5-T30|BUG-022" src/cad/cad_engine.test.ts`: **6/6 PASS** (`0 failed`);
     - Полный прогон всех 12 TypeScript-сьютов (`cad_engine`, `analyze_mechanism`, `destruction_engine`, `ortho_views`, `field_colormaps`, `coupled_sim_stream`, `dag_inspector`, `helix_primitive`, `live_sync_adapter`, `press_simulation`, `rust_scene_sync`, `live_sync_store`): **138/138 PASS** (`0 failed`); `npm run lint` (`tsc --noEmit`) & `npm run build` (`vite build`): **PASS** (`0` ошибок).
   - **Проверено в `P5-T43` (добавление `limits_unit` в JSON-схему и `description` инструмента `create_joint`, исправление формулы `ratio` на `omega_b = -ratio * omega_a` в `crates/mcp-cad-server/src/tools/mod.rs` и `error.rs`, строгая регистронезависимая валидация `limits_unit` (`"deg" | "rad"`) в `crates/mcp-cad-server/src/tools/physics.rs`, синхронизация `docs/MCP_API_REFERENCE.md` §11 и контрактный тест `test_mcp_p5_t43_create_joint_limits_unit_and_ratio_contract` в `crates/mcp-cad-server/tests/mcp_contract_tests.rs`):**
     - `cargo test -p mcp-cad-server --lib --no-fail-fast`: **81/81 PASS** (`0 failed`); `cargo test -p mcp-cad-server --test mcp_contract_tests --no-fail-fast`: **65/65 PASS** (`0 failed`); `cargo clippy -p mcp-cad-server --all-targets --no-deps`: **0 предупреждений** в `mod.rs`, `physics.rs`, `error.rs` и `mcp_contract_tests.rs` (единственное предсуществующее `clippy::type_complexity` в `coupled_sim.rs:1312` отслеживается в `P5-T61`);
     - `npx --yes tsx --test src/cad/cad_engine.test.ts src/cad/__tests__/*.test.ts src/server/__tests__/*.test.ts`: **137/137 PASS** (`0 failed`); `npm run lint` (`tsc --noEmit`) & `npm run build` (`vite build`): **PASS** (`0` ошибок).
   - **Проверено в `P5-T47` (уточнение расчёта `clearanceToBase` / `maxStrokeM` в `detectPressAssembly` в `src/cad/press_simulation.ts:485-505` с вычитанием `initialGapM`, границей `specimenCompLimitM` и проверкой конечности `limits`, согласование геометрии крупногабаритного пресса в `verifies P5-T35` и выделенный тест `verifies P5-T47` в `src/cad/cad_engine.test.ts`):**
     - `npx --yes tsx --test --test-name-pattern="P5-T35|P5-T47" src/cad/cad_engine.test.ts`: **2/2 PASS** (`0 failed`); `npx --yes tsx --test src/cad/__tests__/press_simulation.test.ts`: **7/7 PASS** (`0 failed`);
     - Полный прогон всех 12 TypeScript-сьютов (`cad_engine`, `analyze_mechanism`, `destruction_engine`, `ortho_views`, `field_colormaps`, `coupled_sim_stream`, `dag_inspector`, `helix_primitive`, `live_sync_adapter`, `press_simulation`, `rust_scene_sync`, `live_sync_store`): **137/137 PASS** (`0 failed`); `npm run lint` (`tsc --noEmit`) & `npm run build` (`vite build`): **PASS** (`0` ошибок).
   - **Проверено в `P5-T26` (валидация пустых/пробельных `name` и `part_id` (и алиаса `id` / нестроковых значений) в `cad::create_part` в `crates/mcp-cad-server/src/tools/cad.rs`, уточнение схемы `mod.rs` и документирование `part_id` в [`docs/MCP_API_REFERENCE.md`](docs/MCP_API_REFERENCE.md) §1 с unit- и контрактными тестами в `cad.rs`, `mcp_contract_tests.rs` и `src/cad/cad_engine.test.ts`):**
     - `cargo test -p mcp-cad-server --lib --no-fail-fast`: **80/80 PASS** (`0 failed`, включая `test_p5_t26_create_part_rejects_empty_whitespace_name_and_part_id`); `cargo test -p mcp-cad-server --test mcp_contract_tests --no-fail-fast`: **64/64 PASS** (`0 failed`, включая `test_mcp_p5_t26_create_part_empty_name_part_id_and_docs_contract`);
     - `cargo clippy -p mcp-cad-server --all-targets --no-deps`: **0 предупреждений в `cad.rs`/`mod.rs`/`mcp_contract_tests.rs`** (`1` предсуществующее `clippy::type_complexity` в `coupled_sim.rs:1312` заведено как `P5-T61`); `npx --yes tsx --test --test-name-pattern="P5-T25|P5-T26|P5-T27|P5-T32|P5-T34|P5-T39|P5-T40" src/cad/cad_engine.test.ts`: **7/7 PASS**; `npm run lint` & `npm run build`: **PASS**.
   - **Проверено в `P5-T25` (документирование `youngs_modulus_gpa` в `GPa` и `poissons_ratio` безразмерного в `(-1.0, 0.5)` в JSON-схеме и `description` инструмента `check_gear_strength` в `crates/mcp-cad-server/src/tools/mod.rs` и [`docs/MCP_API_REFERENCE.md`](docs/MCP_API_REFERENCE.md) §37 с контрактными тестами в `mcp_contract_tests.rs` и `src/cad/cad_engine.test.ts`):**
     - `cargo test -p mcp-cad-server --test mcp_contract_tests --no-fail-fast`: **63/63 PASS** (`0 failed`, включая расширенные `test_mcp_p2_t10_initialize_instructions_and_tool_descriptions_contract` и `test_mcp_p3_t8_check_gear_strength_contract`); `cargo test -p mcp-cad-server --lib -- check_gear_strength`: **4/4 PASS**;
     - `cargo clippy -p mcp-cad-server --all-targets --no-deps`: **0 предупреждений в `mod.rs`/`mcp_contract_tests.rs`** (`1` предсуществующее `clippy::type_complexity` в `coupled_sim.rs:1312` заведено как `P5-T61`); `npx --yes tsx --test --test-name-pattern="P5-T25|P5-T27|P5-T32|P5-T34|P5-T39|P5-T40" src/cad/cad_engine.test.ts`: **6/6 PASS**; `npm run lint` & `npm run build`: **PASS**.
   - **Проверено в `P5-T22` (ограничение повторного невыровненного fallback-расщепления граней и односторонний Augmented Lagrangian самоконтакт берегов внутренних трещин в `FractureTopologyMode::FaceSplitting` в `crates/mcp-cad-fea/src/{fracture.rs, contact.rs}`, сохранение жёсткости элементов с раскрытой трещиной `compute_face_splitting_stiffness_scales`, стабилизация `lam_stalled`/`fracture_bisection_stalled` в `MaskedContactSession::solve_step_substep`, 2 новых unit-теста `test_p5_t22_*` и 2 интеграционных теста `Test 7..8` в `crates/mcp-cad-fea/tests/local_fracture_tests.rs`):**
     - `cargo test -p mcp-cad-fea` (`--lib`: **30/30**, `fea_tests`: **14/14**, `fea_benchmarks`: **3/3**, `deformable_contact_tests`: **5/5**, `dynamic_hht_tests`: **6/6**, `local_fracture_tests`: **8/8** + `2/2` детерминированных прогона `test_p5_t22`, `nonlinear_elastoplastic_tests`: **4/4**, `phase5_verification_suite`: **6/6** включая `Benchmark 5(a..d)`; `spring_benchmark`: 4 ignored): **76/76 PASS** (`0 failed`);
     - `cargo check -p mcp-cad-server --tests`: **PASS** (`4.87s`); `cargo clippy -p mcp-cad-fea --all-targets`: **0 ошибок, 0 предупреждений в `fracture.rs`, тестах и коде `P5-T22` в `contact.rs`** (`16` предсуществующих предупреждений учтены в `TASKS.md` как `P5-T55`; выявленная задача расширения на `TET10` и `HHT-α` заведена как `P5-T57`).
   - **Проверено в `P5-T21` (согласованное `T3`/`T6`-интегрирование линейного поля усилий в `NeumannLoad::SurfaceTrianglesMoment` в `crates/mcp-cad-fea/src/boundary.rs`: `t3_consistent_area_and_first_moments`, `t6_consistent_area_and_first_moments` с 6-точечной квадратурой `T6_DUNAVANT_GP6`, $3\times 3$ тензор дискретной инерции, `integrate_conforming_surface_moment`, 3 новых unit-теста на плоский/криволинейный `T6`, чистый/косой изгиб и чистое кручение вала на `TET4`/`TET10`, плюс исправление предсуществующей опечатки `FeNode → TetNode` в `crates/mcp-cad-fea/src/contact.rs:1129`):**
     - `cargo test -p mcp-cad-fea` (`--lib`: **28/28**, `fea_tests`: **14/14**, `fea_benchmarks`: **3/3**, `deformable_contact_tests`: **5/5**, `dynamic_hht_tests`: **6/6**, `local_fracture_tests`: **6/6**, `nonlinear_elastoplastic_tests`: **4/4**): **66/66 PASS** (`0 failed`; 5/5 детерминированных прогонов `test_p5_t21_*`);
     - `cargo check -p mcp-cad-server --tests`: **PASS**; `cargo clippy -p mcp-cad-fea --all-targets`: **0 предупреждений в `boundary.rs`** (`16` предсуществующих предупреждений в `contact.rs`/`dynamics.rs`/`sparse_solver.rs` заведены в `TASKS.md` как `P5-T55`); `npm run lint` & `npm run build`: **PASS**.
   - **Проверено в `P5-T41` (пересчёт `mass` и `inertiaTensor` по новой `density` через `rescaleMeshForDensity` и прогон последующих узлов DAG в `evaluateFeatureTree` в `src/cad/primitives.ts` для деталей с `stl_import`, сохранение `TypedArray`-буферов `params.mesh`/`tool_mesh` в `cloneEngineState` в `src/cad/mcp_dispatcher.ts` и unit-тест `P5-T41` в `src/cad/cad_engine.test.ts`):**
     - `npx --yes tsx --test --test-name-pattern="P5-T41|P5-T33|P2-T33|P2-T34" src/cad/cad_engine.test.ts`: **4/4 PASS** (`0 failed`); полный прогон всех 11 TS-сьютов: **121/122 PASS** (`1` предсуществующее падение в `verifies P5-T35` из-за зажима `clearanceToBase` в `press_simulation.ts:494-495`, заведено в `TASKS.md` как `P5-T47`);
     - `npm run lint` (`tsc --noEmit`) & `npm run build` (`vite build`): **PASS** (`0` ошибок).
   - **Проверено в `P5-T40` (исправление двух битых групповых якорей `Группа 2` и `Группа 5`, добавление подпункта `Контракт единиц измерения ([DECISION-UNITS-1])` в `## Оглавление` [`docs/MCP_API_REFERENCE.md`](docs/MCP_API_REFERENCE.md) и расширение контрактных тестов в `src/cad/cad_engine.test.ts` на 100% всех 54 якорных ссылок оглавления и документа):**
     - `npx --yes tsx --test --test-name-pattern="P5-T40|P5-T32|P5-T39|P5-T34|P5-T27" src/cad/cad_engine.test.ts`: **5/5 PASS** (`0 failed`); полный прогон всех 11 TS-сьютов: **120/121 PASS** (`1` предсуществующее падение в `verifies P5-T35` из-за зажима `clearanceToBase` в `press_simulation.ts:494-495`, заведено в `TASKS.md` как `P5-T47`);
     - `npm run lint` (`tsc --noEmit`) & `npm run build` (`vite build`): **PASS** (`0` ошибок).
   - **Проверено в `P5-T39` (актуализация таблиц параметров `### 42. bake_coupled_simulation` (29 выделенных строк) и `### 43. query_simulation_frame` (7 строк), выходных полей и поведения `async_mode`/`wait_timeout_ms` в [`docs/MCP_API_REFERENCE.md`](docs/MCP_API_REFERENCE.md) + автоматический контрактный тест синхронизации с `crates/mcp-cad-server/src/tools/mod.rs` в `src/cad/cad_engine.test.ts`):**
     - `npx --yes tsx --test --test-name-pattern="P5-T39|P5-T32|P5-T34|P5-T27|P5-T37" src/cad/cad_engine.test.ts`: **5/5 PASS** (`0 failed`); полный прогон всех 11 TS-сьютов: **119/120 PASS** (`1` предсуществующее падение в `verifies P5-T35` из-за зажима `clearanceToBase` в `press_simulation.ts:494-495`, заведено в `TASKS.md` как `P5-T47`);
     - `npm run lint` (`tsc --noEmit`) & `npm run build` (`vite build`): **PASS** (`0` ошибок).
   - **Проверено в `P5-T37` (отклонение явных пустых/пробельных/нестроковых `id` и `material_id` в TS `define_material` в `src/cad/mcp_dispatcher.ts:1304-1324` в паритете с Rust `cad.rs:3518-3520` и unit-тест `P5-T37` в `src/cad/cad_engine.test.ts`):**
     - `npx --yes tsx --test --test-name-pattern="P5-T37|P5-T31|P5-T27|P5-T28|P5-T29" src/cad/cad_engine.test.ts`: **5/5 PASS** (`0 failed`); полный прогон всех 11 TS-сьютов: **118/119 PASS** (`1` предсуществующее падение в `verifies P5-T35` из-за зажима `clearanceToBase` в `press_simulation.ts:494-495`, заведено в `TASKS.md` как `P5-T47`);
     - `npm run lint` (`tsc --noEmit`) & `npm run build` (`vite build`): **PASS** (`0` ошибок).
   - **Проверено в `P5-T36` (масштабирование `anchor_a`/`anchor_b`/`anchor` по `length_unit` (`kToM`), строгая валидация 3-векторов, сохранение отдельного поля `anchorB` и глубокое клонирование `anchorB`/`limits` в `src/cad/mcp_dispatcher.ts`, согласование `BUG-022` и unit-тест `P5-T36` в `src/cad/cad_engine.test.ts`):**
     - `npx --yes tsx --test --test-name-pattern="P5-T36|BUG-022|P5-T30|P5-T34" src/cad/cad_engine.test.ts`: **4/4 PASS** (`0 failed`); полный прогон всех 11 TS-сьютов: **117/118 PASS** (`1` предсуществующее падение в `verifies P5-T35` из-за зажима `clearanceToBase` в `press_simulation.ts:494-495`, заведено в `TASKS.md` как `P5-T47`);
     - `npm run lint` (`tsc --noEmit`) & `npm run build` (`vite build`): **PASS** (`0` ошибок).
   - **Проверено в `P5-T35` (устранение эвристики `> 1.0 ? 1e-3 : 1.0` для призматических `joint.limits` в `src/cad/kinematics.ts:88-97` и `src/cad/press_simulation.ts:441-450` и unit-тест `P5-T35` на ход `> 1.0 м` в `src/cad/cad_engine.test.ts`):**
     - `npx --yes tsx --test --test-name-pattern="P5-T35" src/cad/cad_engine.test.ts`: **1/1 PASS** (`0 failed`); полный прогон всех 11 TS-сьютов: **115/115 PASS** (`0 failed`: `85/85` в 5 базовых + `30/30` в 6 расширенных сьютах);
     - `npm run lint` (`tsc --noEmit`) & `npm run build` (`vite build`): **PASS** (`0` ошибок).
   - **Проверено в `P5-T34` (актуализация раздела `### 11. create_joint` в [`docs/MCP_API_REFERENCE.md`](docs/MCP_API_REFERENCE.md) и контрактный тест `P5-T34` в `src/cad/cad_engine.test.ts`):**
     - `npx --yes tsx --test --test-name-pattern="P5-T34" src/cad/cad_engine.test.ts`: **1/1 PASS** (`0 failed`); полный прогон всех 11 TS-сьютов: **114/114 PASS** (`0 failed`); `npm run lint` & `npm run build`: **PASS**.
   - **Проверено в `P5-T33` (учёт фактической плотности материала через `getMaterialById` и неразрушающая гидратация MCP `import_stl` в `src/cad/native_bridge.ts` и `src/App.tsx`, плюс unit-тест `P5-T33` в `src/cad/cad_engine.test.ts`):**
     - `npx --yes tsx --test --test-name-pattern="P5-T33" src/cad/cad_engine.test.ts`: **1/1 PASS** (`0 failed`); полный прогон всех 11 TS-сьютов: **113/113 PASS** (`0 failed`); `npm run lint`, `npm run build` & живая браузерная верификация (`Playwright Chromium 1440×900`): **PASS** (`0` ошибок консоли).
   - **Проверено в `P5-T32` (добавление якорных ссылок `42. bake_coupled_simulation` и `43. query_simulation_frame` в оглавление [`docs/MCP_API_REFERENCE.md`](docs/MCP_API_REFERENCE.md) и автоматический контрактный тест всех 43 инструментов оглавления с `crates/mcp-cad-server/src/tools/mod.rs` в `src/cad/cad_engine.test.ts`):**
     - `npx --yes tsx --test --test-name-pattern="P5-T32" src/cad/cad_engine.test.ts`: **1/1 PASS** (`0 failed`); полный прогон всех 11 TS-сьютов: **112/112 PASS** (`0 failed`: `82/82` в 5 базовых + `30/30` в 6 расширенных сьютах);
     - `npm run lint` (`tsc --noEmit`) & `npm run build` (`vite build`): **PASS** (`0` ошибок).
   - **Проверено в `P5-T31` (строгая валидация неизвестного `failure_mode`, поддержка канонических Rust-ключей `young_modulus_gpa`/`young_modulus_pa`/`poisson_ratio` в `normalizeMaterialSpec` в `src/cad/materials.ts:384-466`, отказ от truthiness-проверки `0` в TS `define_material` в `src/cad/mcp_dispatcher.ts:1303-1330` и unit-тест `P5-T31` в `src/cad/cad_engine.test.ts`):**
     - `npx --yes tsx --test --test-name-pattern="P5-T31" src/cad/cad_engine.test.ts`: **1/1 PASS** (`0 failed`); полный прогон всех 11 TS-сьютов: **111/111 PASS** (`0 failed`: `81/81` в 5 базовых + `30/30` в 6 расширенных сьютах);
     - `npm run lint` (`tsc --noEmit`) & `npm run build` (`vite build`): **PASS** (`0` ошибок).
   - **Проверено в `P5-T30` (согласование единиц `limits` призматического шарнира в тесте `P2-T15` с Rust-контрактом по умолчанию `'mm'`, валидация и возврат `length_unit` в `create_joint` в `src/cad/mcp_dispatcher.ts:1430-1501` и unit-тест `P5-T30` в `src/cad/cad_engine.test.ts`):**
     - `npx --yes tsx --test src/cad/cad_engine.test.ts src/cad/__tests__/analyze_mechanism.test.ts src/cad/__tests__/destruction_engine.test.ts src/cad/__tests__/ortho_views.test.ts src/cad/__tests__/field_colormaps.test.ts`: **80/80 PASS** (`0 failed`, 100% зелёный прогон; плюс **30/30 PASS** в остальных 6 TS-сьютах, итого **110/110 PASS**);
     - `npm run lint` (`tsc --noEmit`) & `npm run build` (`vite build`): **PASS** (`0` ошибок).
   - **Проверено в `P5-T29` (учёт `params.material` при расчёте плотности `density = getDensity(matId)` в `import_stl` в `src/cad/mcp_dispatcher.ts:1990-1997`):**
     - `npx --yes tsx --test --test-name-pattern="P5-T29" src/cad/cad_engine.test.ts`: **1/1 PASS** (`0 failed`); `npm run lint` & `npm run build`: **PASS**.
   - **Проверено в `P5-T27` (документирование всех 7 параметров Фазы 5 инструмента `define_material` в [`docs/MCP_API_REFERENCE.md`](docs/MCP_API_REFERENCE.md) и контрактный тест синхронизации с `crates/mcp-cad-server/src/tools/{mod.rs, cad.rs}` в `src/cad/cad_engine.test.ts`):**
     - `npx --yes tsx --test --test-name-pattern="P5-T27" src/cad/cad_engine.test.ts`: **1/1 PASS** (`0 failed`); полный прогон TS-тестов: **77/78 PASS** (`1` предсуществующее падение в `P2-T15`, исправлено в `P5-T30`);
     - `npm run lint` (`tsc --noEmit`) & `npm run build` (`vite build`): **PASS** (`0` ошибок).
   - **Проверено в `P5-T28` (разрешение алиасов материалов и канонических Rust-ID через `getMaterialById` в `src/components/CadViewport3D.tsx:1106` и `src/cad/mcp_dispatcher.ts:1784, 1900`):**
     - `npx --yes tsx --test src/cad/cad_engine.test.ts src/cad/__tests__/analyze_mechanism.test.ts src/cad/__tests__/destruction_engine.test.ts src/cad/__tests__/ortho_views.test.ts src/cad/__tests__/field_colormaps.test.ts`: **76/76 PASS** (`0 failed`);
     - `npm run lint`, `npm run build` & живая браузерная верификация (`Playwright Chromium 1440×900`): **PASS** (`0` ошибок консоли).
   - **Проверено в `P5-T20` (подсветка активной карточки материала в `src/components/CadLeftSidebar.tsx:501` через `activeMaterial?.id === mat.id` с учётом алиасов и канонических Rust-ID):**
     - `npx --yes tsx --test src/cad/cad_engine.test.ts src/cad/__tests__/analyze_mechanism.test.ts src/cad/__tests__/destruction_engine.test.ts src/cad/__tests__/ortho_views.test.ts src/cad/__tests__/field_colormaps.test.ts`: **75/75 PASS** (`0 failed`);
     - `npm run lint`, `npm run build` & живая браузерная верификация (`Playwright Chromium 1440×900`): **PASS** (`0` ошибок консоли; карточка `alu_6061` выделена при `materialId = "al_6061"`).
   - **Проверено в `P5-T19` после актуализации перечня всех 10 канонических встроенных материалов из `MaterialRegistry::new()` в описании и схеме `create_part` (`crates/mcp-cad-server/src/tools/mod.rs:26, 36`) и [`docs/MCP_API_REFERENCE.md`](docs/MCP_API_REFERENCE.md):**
     - `cargo test -p mcp-cad-server --no-fail-fast`: **154/154 PASS** (`0 failed`: `--lib`: **75/75**, `bench_suite`: **1/1**, `gear_kinematic_test`: **2/2**, `mcp_contract_tests`: **63/63**, `qa_wide_scan`: **13/13**);
     - `cargo test -p mcp-cad-core --lib material::tests --no-fail-fast`: **7/7 PASS**;
     - `cargo clippy --workspace --all-targets -- -D warnings`: **0 ошибок, 0 предупреждений**; `npm run lint`, `npm run build` & TS-тесты (`tsx --test`): **74/74 PASS**.
   - **Проверено в `P5-T18` после внедрения строгой валидации `material` / `mating_material` в `check_gear_strength` (`crates/mcp-cad-server/src/tools/cad.rs`) с возвратом `UNKNOWN_MATERIAL` при отсутствии в `MaterialRegistry` (без полного ручного переопределения механических свойств):**
     - `cargo test -p mcp-cad-server --no-fail-fast`: **153/153 PASS** (`0 failed`: `--lib`: **75/75**, `bench_suite`: **1/1**, `gear_kinematic_test`: **2/2**, `mcp_contract_tests`: **62/62**, `qa_wide_scan`: **13/13**);
     - `cargo clippy --workspace --all-targets -- -D warnings`: **0 ошибок, 0 предупреждений**; `npm run lint`, `npm run build` & TS-тесты (`tsx --test`): **74/74 PASS**.
   - **Проверено в `P5-T17` после актуализации `tools::project::tests::test_save_and_load_roundtrip` (`crates/mcp-cad-server/src/tools/project.rs:682`) и `assert_numeric_schema_fields_have_units` (`crates/mcp-cad-server/tests/mcp_contract_tests.rs`):**
     - `cargo test -p mcp-cad-server --no-fail-fast`: **152/152 PASS** (`0 failed`: `--lib`: **74/74**, `bench_suite`: **1/1**, `gear_kinematic_test`: **2/2**, `mcp_contract_tests`: **62/62**, `qa_wide_scan`: **13/13**);
     - `cargo clippy --workspace --all-targets -- -D warnings`: **0 ошибок, 0 предупреждений**; `npm run lint`, `npm run build` & TS-тесты (`tsx --test`): **74/74 PASS**.
   - **Проверено в `P5-T8` (единый эталонный верификационный пакет Фазы 5 `crates/mcp-cad-fea/tests/phase5_verification_suite.rs`, компаньон-тест `test_p5_t8_*` в `crates/mcp-cad-physics/tests/physics_tests.rs` и отчёт [`docs/PHYSICS_FEA_ACCURACY.md`](docs/PHYSICS_FEA_ACCURACY.md)):**
     - `cargo test -p mcp-cad-fea --test phase5_verification_suite -- --nocapture`: **5/5 PASS** (`43.55s`) — Эталон 1 (одноосный цикл `TET4`/`TET10`: `0.0000%` по $\varepsilon^p$ и `springback`), Эталон 2 (пластический шарнир `TET10`: $M_p/M_y = 1.5635$, `4.24%`, `springback` `0.25%`), Эталон 3 (контакт Герца: $p_0$ `2.84%`, $a$ `1.11%`, `max_pen = 4.90e-11 м`), Эталон 4 (зуб прямозубой шестерни `TET10 + fe_snap` vs ISO 6336-3: $\sigma_{1,\text{fillet}} = 85.30\text{ МПа}$ vs `86.94 МПа`, ошибка **`1.89%`**, `Δxy = 0.10 мм`), Эталон 5 (пара шестерён Steel 4140 vs Brass C360 в 3 режимах + `HHT-α`: упругий $u_{\text{res}} = 4.41\times 10^{-12}\text{ м}$, пластический $\bar{\varepsilon}_{p,\text{res}} = 0.00136$ при $D = 0$, локальный скол 1 водонепроницаемого зуба при целой ступице, сохранение `4.35e-16`, `max_pen = 2.54e-8 м`);
     - `cargo test -p mcp-cad-fea` (`--lib`: `22/22`, `fea_tests`: `14/14`, `dynamic_hht_tests`: `4/4`, `local_fracture_tests`: `4/4`, `deformable_contact_tests`: `5/5`, `phase5_verification_suite`: `5/5`): **54/54 PASS** (`fea_benchmarks` `3/3` и `nonlinear_elastoplastic_tests` `4/4` не затрагивались); `cargo test -p mcp-cad-physics --no-fail-fast`: **47/47 PASS** (включая `test_p5_t8_gear_pair_dynamic_collision_three_regimes_and_fragment_conservation`: сохранение `<= 2.04e-16`, дрейф `1.49e-16 м`); `cargo test -p mcp-cad-core --no-fail-fast`: **136/136 PASS**; `cargo test -p mcp-cad-viewer --lib`: **2/2 PASS**; `cargo test -p mcp-cad-server --lib sse::tests`: **3/3 PASS** (тесты с `OffscreenRenderer` без Vulkan ICD отслеживаются в `P5-T9`);
     - `cargo clippy --workspace --all-targets -- -D warnings`: **0 ошибок, 0 предупреждений**; `npm run lint`, `npm run build` & TS-тесты (`tsx --test`): **72/72 PASS**.
   - **Проверено в `P4-T10` после стабилизации `test_p3_t10_benchmark_check_interference_10_parts_45_pairs` (`crates/mcp-cad-physics/tests/physics_tests.rs`):**
     - `cargo test -p mcp-cad-physics --no-fail-fast`: **42/42 PASS** (`--lib`: **10/10**, `physics_tests`: **32/32**, `0 failed`), включая стресс-прогон под параллельной нагрузкой одновременно с `npm run build && npm test` (`rc_rust=0`, `rc_web=0`);
     - `cargo clippy --workspace --all-targets -- -D warnings`: **0 ошибок, 0 предупреждений**; `npm run lint`, `npm run build`, `npm test`: **53/53 PASS**.
   - **Проверено в `P4-T9` после синхронизации `Part::mesh()`/`Part::mesh_mut()`/`Part::tessellate()` (`part.rs`) и упрощения `MassProperties::from_part` (`rigid_body.rs`):**
     - `cargo test --workspace --no-fail-fast`: **348/348 PASS** (`0 failed`): `mcp-cad-core` **133/133** (`--lib`: **76/76** включая 2 теста `P4-T9`, `csg_invariants`: **10/10**, `dag_tests`: **16/16**, `primitive_invariants`: **25/25**, `tessellation_tests`: **6/6**), `mcp-cad-fea` **21/21**, `mcp-cad-physics` **42/42** (`--lib`: **10/10** включая 2 теста `P4-T8`, `physics_tests`: **32/32**), `mcp-cad-viewer` **10/10**, `mcp-cad-server` **142/142**;
     - `cargo clippy --workspace --all-targets -- -D warnings`: **0 ошибок, 0 предупреждений**; `npm run lint`, `npm run build`, `npm test`: **53/53 PASS**.
   - **Проверено в `P4-T7` (полная финальная верификация `f64` DAE/KKT решателя, неявно-среднеточечного Lie–Poisson предиктора вращения и всего рабочего пространства после удаления `rapier3d`):**
     - `cargo test --workspace --no-fail-fast`: **344/344 PASS** (`0 failed`):
       - `mcp-cad-core`: **131/131 PASS** (`--lib`: **74/74** в `20.06s`, `csg_invariants`: **10/10** в `27.12s`, `dag_tests`: **16/16** в `5.86s`, `primitive_invariants`: **25/25** в `7.15s`, `tessellation_tests`: **6/6** в `0.03s`);
       - `mcp-cad-fea`: **21/21 PASS** (`--lib`: **8/8** в `0.00s`, `fea_benchmarks`: **2/2** в `125.71s`, `fea_tests`: **11/11** в `52.49s`);
       - `mcp-cad-physics`: **40/40 PASS** (`--lib`: **8/8** в `2.17s`, `physics_tests`: **32/32** в `10.04s`, включая новый `test_p4_t7_f64_solver_comprehensive_benchmarks_euler_top_10rev_gear_4bar_friction_and_fea`: свободное падение `< 1e-12`, 3D асимметричный волчок Эйлера — сохранение $T_{\text{rot}}$ и $\|\mathbf{L}\|$ $< 1e-13$, 10-оборотная зубчатая передача с передачей момента `< 1e-7\text{ Н}\cdot\text{м}$, замкнутый кривошипно-ползунный механизм + `extract_part_load_case`);
       - `mcp-cad-viewer`: **10/10 PASS** (`tests/viewer_tests.rs`, `12.53s`);
       - `mcp-cad-server`: **142/142 PASS** (`--lib`: **65/65** в `77.79s`, `bench_suite`: **1/1** в `8.48s`, `gear_kinematic_test`: **2/2** в `0.95s` включая `test_gear_kinematic_10_revolutions_and_load_cases`, `mcp_contract_tests`: **61/61** в `47.48s` включая сквозной `test_mcp_p4_t7_f64_dae_end_to_end_mechanisms_friction_and_fea_coupling`, `qa_wide_scan`: **13/13** в `9.00s`);
     - `cargo clippy --workspace --all-targets -- -D warnings`: **0 ошибок, 0 предупреждений** (`exit 0`);
     - `cargo tree | grep -i -E 'rapier|parry'` и `grep -rnI -i 'rapier\|parry' crates src`: **0 совпадений**;
     - `npm run lint`: **0 ошибок** (`exit 0`); `npm run build`: **PASS**; `npm test`: **53/53 PASS** (`38/38` + `15/15`, `0 failed`).
   - **Проверено в `P4-T6` после удаления зависимости `rapier3d` и синхронизации `mcp-cad-server` / веб-студии (`src/`):**
     - `mcp-cad-physics`: **39/39 PASS**; `tools::physics::tests`: **7/7 PASS**; `npm test`: **53/53 PASS** (`38/38` + `15/15`).
   - **Проверено в `P4-T5` после перевода `joint_reaction_force`, `get_part_load_cases` и `run_fea_from_simulation` на прямое извлечение множителей Лагранжа $\boldsymbol{\lambda}$:**
     - `mcp-cad-physics`: **38/38 PASS** (погрешность консольной балки `< 0.0001%`, III закон Ньютона `< 1e-15`); `mcp-cad-fea --test fea_tests`: **11/11 PASS**; `mcp-cad-server --lib`: **65/65 PASS**.
   - **Проверено в `P4-T4` после внедрения собственного `f64`-конвейера коллизий (`collision.rs`), `TriMeshBvh` и изотропного конусного контактного решателя Кулона в `solver.rs`:**
     - `mcp-cad-physics` (`cargo test -p mcp-cad-physics --no-fail-fast`): **37/37 PASS** (`--lib`: **8/8**, `physics_tests`: **29/29**, включая 3 новых теста `P4-T4` — точность скольжения по наклонной плоскости $30^\circ$ $< 10^{-4}$ при соотношении импульсов `0.200000`, `0 failed`);
     - `gear_kinematic_test` (`cargo test -p mcp-cad-server --test gear_kinematic_test --no-fail-fast`): **1/1 PASS**;
     - `cargo clippy --workspace --all-targets -- -D warnings`: **0 ошибок, 0 предупреждений** (`exit 0`);
     - `npm run lint`: **0 ошибок** (`exit 0`); `npm run build`: **PASS**; `npm test`: **52/52 PASS** (`0 failed`).
   - **Проверено в `P4-T3` после внедрения собственного многотельного решателя динамики и ограничений в `f64` (`MultiBodySolver` в `crates/mcp-cad-physics/src/solver.rs`, `joint.rs`, `simulator.rs`) и удаления `PhysicsPipeline`/`ImpulseJointSet`/`GenericJoint`:**
     - `mcp-cad-physics` (`cargo test -p mcp-cad-physics --no-fail-fast`): **33/33 PASS** (`--lib`: **7/7**, `physics_tests`: **26/26**, включая `test_p4_t3_f64_multibody_solver_coupled_gear_torque_limits_and_closed_loop`, `0 failed`);
     - `gear_kinematic_test` (`cargo test -p mcp-cad-server --test gear_kinematic_test --no-fail-fast`): **1/1 PASS**;
     - `cargo clippy --workspace --all-targets -- -D warnings`: **0 ошибок, 0 предупреждений** (`exit 0`);
     - `npm run lint`: **0 ошибок** (`exit 0`); `npm run build`: **PASS**; `npm test`: **52/52 PASS** (`0 failed`).
   - **Проверено в `P4-T2` после внедрения собственной `f64`-модели `RigidBody`, `MassProperties` (точный тензор инерции по замкнутой сетке с учётом полостей) и `ColliderShape` / `BodyRegistry` / `ColliderRegistry` в `crates/mcp-cad-physics/src/rigid_body.rs`:**
     - `mcp-cad-physics` (`cargo test -p mcp-cad-physics --no-fail-fast`): **32/32 PASS** (`--lib`: **7/7**, `physics_tests`: **25/25**, включая `test_p4_t2_f64_rigid_body_hollow_inertia_and_update_part_collider`, `0 failed`);
     - `cargo clippy --workspace --all-targets -- -D warnings`: **0 ошибок, 0 предупреждений** (`exit 0`);
     - `npm run lint`: **0 ошибок** (`exit 0`); `npm run build`: **PASS**; `npm test`: **52/52 PASS** (`0 failed`).
   - **Проверено в `P4-T0` после внедрения 41-го MCP-инструмента `apply_recipe` и полной синхронизации счётчиков (`41` Rust / `31` TS):**
     - `mcp-cad-server` (`cargo test -p mcp-cad-server --no-fail-fast`): **140/140 PASS** (`--lib`: **65/65** в `61.31s`, `mcp_contract_tests`: **60/60** в `41.51s`, `qa_wide_scan`: **13/13** в `8.52s`, `bench_suite`: **1/1** в `5.64s`, `gear_kinematic_test`: **1/1** в `0.57s`, `0 failed`);
     - `cargo clippy --workspace --all-targets -- -D warnings`: **0 ошибок, 0 предупреждений** (`7.40s`, `exit 0`);
     - `npm run lint`: **0 ошибок** (`exit 0`); `npm run build`: **PASS** (`1592` модулей, `4.16s`); `npm test`: **52/52 PASS** (`31.48s`, `0 failed`).
   - **Проверено ранее в `P3-T24` после синхронизации счётчиков инструментов (`40` Rust / `31` TS), фиксации `package-lock.json` и настройки `npm ci` в `.github/workflows/ci.yml`:**
     - `npm ci --dry-run`: **PASS** (`exit 0`); `npm run lint` (`tsc --noEmit`): **0 ошибок**; `npm run build` (`vite build`): **PASS** (`4.12s`); `npm test`: **52/52 PASS** (`37/37` в `cad_engine.test.ts` + `15/15` в `analyze_mechanism.test.ts`); `cargo clippy --workspace --all-targets -- -D warnings`: **0 ошибок, 0 предупреждений** (`exit 0`).
   - **Проверено в `P3-T23` после финальных правок `OffscreenRenderer::shared()`, `open_preview_window`, `qa_wide_scan.rs` и `.github/workflows/ci.yml`:**
     - `mcp-cad-server` (`cargo test -p mcp-cad-server --no-fail-fast` в **многопоточном режиме без `-- --test-threads=1` и без ручного `MCP_CAD_DISABLE_GUI_SPAWN=1`**, подтверждено двумя прогонами): **135/135 PASS** (`--lib`: **61/61**, `mcp_contract_tests`: **59/59**, `qa_wide_scan`: **13/13**, `bench_suite`: **1/1**, `gear_kinematic_test`: **1/1**, `0 failed`; прогон 1: `35.86s` / `15.98s` / `10.20s` / `6.96s` / `0.74s`; прогон 2: `31.95s` / `14.66s` / `9.41s` / `6.41s` / `0.60s`), при этом `qa/results/*.json` и `qa/artifacts/` в репозитории остаются чистыми;
     - `mcp-cad-viewer` (`cargo test -p mcp-cad-viewer --no-fail-fast`): **10/10 PASS** (`tests/viewer_tests.rs`, `16.46s`, `0 failed`);
     - **Линтер Rust (`cargo clippy --workspace --all-targets -- -D warnings`) — 0 ошибок, 0 предупреждений** (`exit 0`, `10.92s`).
   - **Проверено в `P3-T22` после восстановления `rust-toolchain.toml` (`1.91`), `.github/workflows/ci.yml` и актуализации `src/cad/cad_engine.test.ts` / `package.json`**:
     - **Линтер Rust (`cargo clippy --workspace --all-targets -- -D warnings` на `rustc 1.91.1`) — 0 ошибок, 0 предупреждений** (`exit 0`);
     - **TypeScript Lint & Build (`npm run lint` = `tsc --noEmit`, `npm run build` = `vite build`)** — 0 ошибок (`exit 0`);
     - **TypeScript Suite (`npm test` = `npx --yes tsx --test src/cad/cad_engine.test.ts src/cad/__tests__/analyze_mechanism.test.ts`) — 52/52 PASS** (`37/37` в `cad_engine.test.ts` + `15/15` в `analyze_mechanism.test.ts`, `0 failed`).
   - **Проверено ранее в `P3-T21` после финальной правки `spikes/monstertruck_brep/src/main.rs`**:
     - `spikes/monstertruck_brep`: `cargo check --all-targets`, `cargo clippy --all-targets -- -D warnings`, `cargo test` (`0 passed; 0 failed`), `cargo run` (все 5 секций без паник, `validate_mesh: PASS`, `watertight=true`, STEP export `233470 bytes`) — все **PASS** (`exit 0`);
     - `cargo clippy --workspace --all-targets -- -D warnings` — **0 ошибок, 0 предупреждений** (`exit 0`).
   - **Проверено ранее в `P3-T19` после финальной правки `physics_tests.rs`, `src/cad/kinematics.ts` и `src/cad/__tests__/analyze_mechanism.test.ts`**:
     - `mcp-cad-physics`: **23/23 PASS** (`tests/physics_tests.rs`: `23 passed; 0 failed`, включая `test_p3_t10_sweep_joint_hinged_arm_hitting_fixed_wall`).
   - **Проверено ранее в `P3-T18` после финальной правки `spikes/manifold_rust/src/main.rs`**:
     - `spikes/manifold_rust`: `cargo check --all-targets`, `cargo clippy --all-targets -- -D warnings`, `cargo test` (`0 passed; 0 failed`), `cargo run` — все **PASS** (`exit 0`).
   - **Проверено ранее в `P3-T17` после финальной правки ядра/сервера**:
     - `mcp-cad-core`: **131 тест** (`74` `--lib` + `10` `csg_invariants` + `16` `dag_tests`, включая 2 новых теста `P3-T17` + `25` `primitive_invariants` + `6` `tessellation_tests`) — **131 PASS**;
   - **Прочие крейты (по данным предыдущих прогонов)**:
     - `mcp-cad-fea`: **21/21 PASS** (`P3-T13`).

---

## 8. Спецификация контрактов всех 45 инструментов MCP (Tools API)

Полные JSON-схемы и примеры запросов/ответов приведены в [`docs/MCP_API_REFERENCE.md`](docs/MCP_API_REFERENCE.md). Все линейные размеры по умолчанию принимаются и возвращаются в **`mm`** (`[DECISION-UNITS-1]`).

| № | Инструмент | Группа | Назначение и ключевые особенности контракта |
|---:|---|---|---|
| 1 | `create_part` | Детали | Создаёт деталь (`name`, `material`, опц. `part_id`, `is_fixed`). Поддерживает все 10 встроенных материалов и канонические алиасы (`Al6061-T6`, `Ti-6Al-4V`, `steel_1045`, `borosilicate_glass`/`pyrex` и др.). Отклоняет пустые/пробельные `name` и `part_id`, а также зарезервированные ID `"ground"` / `"world"` (`P5-T19`, `P5-T26`) |
| 2 | `list_parts` | Детали | Возвращает отсортированный список деталей (`part_id`, `revision`, `bounding_box`, `volume`, `volume_m3`, `mass_kg`, `features_count`, `triangles_count`) с учётом `length_unit` |
| 3 | `delete_part` | Детали | Удаляет деталь из сцены, `physics_world` и кэша МКЭ, возвращая `status`, `part_id` и `deleted_part_id` (статические якоря `"ground"`/`"world"` защищены от удаления) |
| 4 | `add_feature_primitive` | Solid DAG | Добавляет примитив (`box`, `cylinder`, `sphere`, `cone`, `polygon_prism`, `spur_gear`, `revolve`, `wheel_rim`). Первый узел создаёт тело, последующие автоматически объединяются через `csg_union`. Возвращает `part_id`, `feature_id`, `primitive_type`, `revision`, `bounding_box`, `volume`, `warnings` |
| 5 | `cut_hole` | Solid DAG | Вырезает цилиндрическое отверстие вдоль `normal`/`direction` (`radius` или `diameter`, `depth` или `"through": true`, опц. шпоночный паз `keyway_width`/`keyway_depth`). Маркирует стенку как `hole_wall:feat_N` |
| 6 | `modify_feature` | Solid DAG | Транзакционно изменяет параметры узла `feature_id` и пересобирает DAG (при ошибке выполняет полный откат состояния детали) |
| 7 | `get_feature_tree` | Solid DAG | Возвращает `part_id`, `revision`, `features_count` и список узлов `dag` с параметрами и меш-операндами, масштабированными в `length_unit` |
| 8 | `cut_helical_groove` | Solid DAG | Вырезает винтовую канавку сверла (`circular`) или метрическую резьбу 60° (`metric_60`), включая смещённые и наклонённые/повёрнутые заготовки. При опущенном `start_z` выбирает `bounding_box.min[2]` для прямостоящих деталей и `-0.5 * axial_span` для наклонённых |
| 9 | `boolean_difference` | CSG | Булево вычитание `tool_part_id` из `target_part_id` с сохранением именованных граней (`cut:feat_N:<role>`) и обновлением коллайдера |
| 10 | `tessellate_part` | Топология | Адаптивная тесселяция детали (`coarse`, `medium`, `fine` или `chord_tolerance`). Не инкрементирует `part.revision` и не делает результаты МКЭ `STALE` |
| 11 | `create_joint` | Физика | Создаёт шарнир (`revolute`, `prismatic`, `spherical`, `fixed`, `gear`) с опциональным пользовательским `joint_id`, пределами `limits` (строго валидируемый регистронезависимый `limits_unit`: `"deg"` по умолчанию / `"rad"` для `revolute`, `mm`/`m` для `prismatic`), `ratio` (`omega_b = -ratio * omega_a`) / `teeth_a`/`teeth_b` (`ratio = teeth_a / teeth_b`), `axis_a`/`axis_b` и поддержкой `"ground"`/`"world"` (`P5-T43`) |
| 12 | `set_joint_motor` | Физика | Настраивает привод (`target_velocity`, `max_force >= 0`) для `revolute` и `prismatic` с пробуждением тел `wake_up(true)` |
| 13 | `run_physics_simulation` | Физика | Выполняет шаг динамики собственного `f64` Index-2 DAE решателя (`duration_seconds`, `step_size_ms > 0`), возвращая траектории, точные реакции Лагранжа $\boldsymbol{\lambda}$ в шарнирах и коллизии с трением Кулона |
| 14 | `run_fea_analysis` | МКЭ (FEA) | Статический расчёт упругости (`TET4` при `element_order = 1`, `TET10` при `element_order = 2`) с предполётной проверкой `validate_mesh` (`MESH_INVALID`). Принимает граничные условия по именованным граням `fixed` и `loads` (`force`, `pressure`, `moment`), опциональное исследование сеточной сходимости (`convergence_study: true`, `levels`, `max_seconds`), возвращает `max_von_mises_mpa`, `max_stress_excluding_constraint_zone_mpa`, `safety_factor`, `max_displacement_mm`, `element_order`, `verdict`, `confidence`, блок `diagnostics` и блок `accuracy` (сходимость и экстраполяция Ричардсона `P3-T3`) |
| 15 | `get_fea_heatmap_image` | МКЭ / Рендер | Оффскрин-рендер деформированной сетки с тепловой картой напряжений по Мизесу в PNG/Base64 и легендой `colormap_legend` |
| 16 | `capture_viewport` | Визуализация | Оффскрин-рендер детали или всей сцены в PNG/Base64 (с выбором `camera_preset` и `debug_mode`: `Shaded`, `Wireframe`, `Normals`, `Backfaces`, `BoundaryEdges`) |
| 17 | `open_preview_window` | Визуализация | Открывает или фокусирует нативное интерактивное 3D-окно WGPU для детали или анимации симуляции |
| 18 | `import_stl` | Импорт/Экспорт | Импортирует бинарный или ASCII `.stl` (`filepath`/`file_path`, опц. `part_id`, `is_fixed`, `material`), сваривает вершины (`weld_vertices` по 27 ячейкам) и регистрирует тело в `physics_world` |
| 19 | `export_stl` | Импорт/Экспорт | Экспортирует деталь в `.stl` (координаты вершин в метрах СИ `m`) с заданным качеством тесселяции без инвалидации ревизии МКЭ |
| 20 | `get_simulation_metrics_json` | Метрики | Полный инженерный отчёт по всем деталям, физическому миру (`gravity` в активных единицах, `joints_count`) и отчётам МКЭ (со статусом `FRESH`/`STALE`) |
| 21 | `query_part_geometry` | Топология | Инспекция AABB, объёма, площади, центра масс и реестра именованных граней `faces` с поддержкой фильтрации через `face_selector` / `where` |
| 22 | `boolean_union` | CSG | Булево объединение `tool_part_id` с `target_part_id` |
| 23 | `boolean_intersection` | CSG | Булево пересечение `tool_part_id` с `target_part_id` |
| 24 | `transform_part` | Solid DAG | Пространственная трансформация (`translation`, `rotation_deg`, `scale`) или выравнивание по именованным граням (`pivot_face`, `align_face`) |
| 25 | `define_material` | Материалы | Регистрация пользовательского материала (`id`, `young_modulus_gpa`, `poisson_ratio`, `yield_strength_mpa`, `density_kg_m3`, опц. параметры Фазы 5: `ultimate_strength_pa`/`mpa`, `hardening_modulus_pa`/`gpa`, `fracture_strain`, `fracture_energy_j_m2`, `friction_coeff`, `failure_mode`) с валидацией физических инвариантов (`P5-T1`, `P5-T24`) |
| 26 | `batch_cad_operations` | Автоматизация | Пакетное транзакционное выполнение цепочки инструментов с полным откатом состояния и `physics_world` при ошибке на любом шаге |
| 27 | `validate_mesh` | Топология | 12-точечная топологическая и геометрическая диагностика сетки (`is_watertight`, `is_manifold`, `euler_characteristic`, `genus`, `sliver_triangles`, `t_junctions`, `self_intersections`) |
| 28 | `optimize_feature_tree` | Оптимизатор | Cost-Based CAD Query Optimizer (`EXPLAIN ANALYZE`): перезапись DAG по правилам `R1`–`R5` с проверкой топологической и объёмной эквивалентности и масштабированием `logical_plan.dag`, `physical_plan.dag` и `candidate_plans[i].dag` в `length_unit` |
| 29 | `set_units` | Единицы | Переключение активной единицы длины сессии (`"mm"` или `"m"`) |
| 30 | `save_project` | Проект | Сохранение состояния сцены (материалы, DAG деталей, шарниры с моторами, требования, единицы) в версионированный JSON (`schema_version = "1.0.0"`) |
| 31 | `load_project` | Проект | Транзакционная загрузка проекта из JSON с пересборкой сеток из DAG и восстановлением физического мира |
| 32 | `set_requirements` | Требования | Декларация инженерных требований к детали или сцене (`bbox_max`, `bbox_min`, `mass_max`, `mesh_valid`, `min_safety_factor`) и включение `auto_check: true` |
| 33 | `check_requirements` | Требования | Проверка всех зарегистрированных требований с возвратом измеренных значений, запасов `margin`, вердиктов `PASS`/`FAIL`/`STALE` и подсказок `hint` |
| 34 | `get_scene_summary` | Сводка сцены | Компактная текстовая и JSON-сводка всей сцены для первого обращения ИИ-агента (единицы, детали, валидность сеток, статус FEA, шарниры и требования) |
| 35 | `get_part_load_cases` | Физика | Извлечение динамических нагрузок на деталь `part_id` из последней симуляции (`select = "peak_force" \| "peak_torque" \| time_s`): реакции во всех подключённых шарнирах (`force`, `torque`, `anchor_local`), инерционные ускорения (`linear_acceleration`, `angular_acceleration`) и невязка равновесия Даламбера в локальной СК детали (`P3-T6`) |
| 36 | `run_fea_from_simulation` | МКЭ / Физика | Квазистатический расчёт прочности детали `part_id` по нагрузкам из последней симуляции (`select`, `load_radius`, `mesh_density`, `element_order`, `fea_case`, `convergence_study`): распределение сил и моментов шарниров парой сил по именованным граням или сфере `load_radius`, объёмные силы инерции Даламбера, минимальное 6-DOF закрепление по схеме **3-2-1** и блок `source` (`P3-T7`) |
| 37 | `check_gear_strength` | Расчёт передач | Аналитическая проверка изгибной прочности зубьев прямозубых шестерён по Льюису (с динамическим фактором Барта $K_v$) и контактной прочности / питтинга по Герцу / AGMA / ISO 6336 с валидацией `material`/`mating_material` и явными переопределениями `yield_strength_mpa`/`allowable_bending_stress_mpa`, `youngs_modulus_gpa` (`GPa`) и `poissons_ratio` (`(-1.0, 0.5)`) (`P3-T8`, `P5-T18`, `P5-T25`) |
| 38 | `analyze_mechanism` | Физика / Кинематика | Кинематический анализ степеней свободы механизма по Грюблеру и SVD ранга матрицы Якоби связей (`dof_numeric`, `dof_grubler`, `redundant_constraints`, `redundant_joint_ids`, `joints_at_limits`, `floating_parts`, `unconnected_parts`), учёт упоров `limits` и интеграция с требованием `mechanism_dof` (`P3-T9`, `P3-T15`) |
| 39 | `check_interference` | Физика / Кинематика | Проверка попарной геометрической интерференции и минимальных зазоров между деталями (broad-phase `AABB` + narrow-phase `csg_intersection`, `intersection_volume`, `penetration_depth`, `clearance`, `ignore_adjacent`), интегрирована с требованием `no_interference` (`P3-T10`) |
| 40 | `sweep_joint` | Физика / Кинематика | Пошаговое сканирование угла/хода шарнира `Revolute` или `Prismatic` (`joint_id`, `from`, `to`, `steps`, `ignore_adjacent`) для поиска угла/позиции первого столкновения (`first_collision_value`), безопасного диапазона хода (`safe_travel_range`) и минимального зазора (`min_clearance`) без мутации сцены; поддерживает замкнутые контуры (`closed_loop_detected`, `lockup_detected`, `lockup_step`, `lockup_value`, `max_closure_residual`) (`P3-T10`, `P3-T16`) |
| 41 | `apply_recipe` | Рецепты / Автоматизация | Атомарное построение типовых узлов и сборок (`flanged_bushing`, `stepped_shaft`, `gear_transmission`) с поддержкой `length_unit` (`"mm"`/`"m"`), валидацией `validate_mesh`, `check_scale_sanity`, `auto_check` требований, регистрацией в `physics_world` и полным транзакционным откатом при ошибке (`P4-T0`) |
| 42 | `bake_coupled_simulation` | МКЭ / Динамика `HHT-α` | Запуск, мониторинг статуса и отмена серверного предзапекания сопряжённой неявной динамической симуляции `HHT-α` (`f64`, без CFL-ограничения, `standard`/`high`/`ultra`, `rayon` + `RCM LDL^T`/`IC(0)-PCG`, пластичность, контакт, локальное разрушение, автоматический перенос шарниров/моторов `Revolute`/`Prismatic`/`Fixed`/`Gear` из `PhysicsWorld` через `use_physics_joints`) с потоковой передачей прогресса по SSE (`/api/coupled-sim/events` и `/sse`) и синхронизацией отделившихся фрагментов (`P5-T6`, `P5-T14`) |
| 43 | `query_simulation_frame` | МКЭ / Кэш кадров | Выдача компактного кэшированного кадра запечённой симуляции `HHT-α` по `frame_index` или ближайшему `time_s`: деформированные координаты $\mathbf{x}(t)=\mathbf{X}+\mathbf{u}(t)$, перемещения, поля $\sigma_{vM}$, $\bar{\varepsilon}_p$, $D$, эродированные элементы, синхронизированные фрагменты, контактные силы, реакции динамических ступиц `hub_reactions` и баланс энергий (`P5-T6`, `P5-T14`) |
| 44 | `sculpt_stroke` | Скульптинг / Z-Sculpt | Органический мазок цифровой скульптурной кисти (`standard`, `clay_buildup`, `inflate`, `smooth`, `flatten`, `crease`, `move`, `snake_hook`) с симметрией X/Y/Z/Radial и опциональной локальной адаптивной перестройкой Dynamic Topology (`dyntopo_enabled`, split/collapse/flip рёбер) в `FeatureTree` с сохранением водонепроницаемого 2-многообразия |
| 45 | `subdivide_mesh` | Скульптинг / Топология | Глобальное водонепроницаемое 1-в-4 подразделение сетки по серединам рёбер (`iterations: 1..=3`) с опциональным объёмосохраняющим сглаживанием Таубина (`smooth_factor` в `[0.0, 1.0]`) в `FeatureTree` |

---

## 9. Эталонные модели инженерной верификации (`./output/*.stl`)

1. **Спиральное сверло (Drill Bit Ø10 мм, DIN 338)** — `cylinder` + 2-заходный `cut_helical_groove` (шаг 50 мм) + коническая вершина `cone` 118° (`./output/drill_bit.stl`).
2. **Шестигранная гайка М10 (Hex Nut DIN 934)** — `polygon_prism` ($S=17$ мм, $h=8.4$ мм, фаски 30°) + центральное отверстие `cut_hole` Ø8.5 мм + метрическая резьба ISO 68-1 `cut_helical_groove` ($P=1.5$ мм, `profile_type: "metric_60"`) (`./output/nut_m10.stl`).
3. **Прямозубая шестерня (Spur Gear $m=2$, $z=20$, DIN 867)** — `spur_gear` ($b=15$ мм, ступица Ø22 мм, отверстие Ø12 мм со шпоночным пазом DIN 6885 $4 \times 1.8$ мм) + 4 облегчающих отверстия; МКЭ-анализ $FoS = 5.63$ при $F = 500$ Н (`./output/spur_gear.stl`).
4. **Автомобильный легкосплавный диск (Car Wheel Rim R16 5×112)** — `wheel_rim` (обод Ø406 мм, закраины Ø430 мм, ширина 180 мм, вылет ET+35, ЦО Ø66.6 мм, PCD 5×112, 5 спиц) (`./output/car_rim.stl`).
5. **Электрическая лампочка A60 с цоколем E27 (Lightbulb IEC 60061-1)** — грушевидная колба `revolve` + резьбовой цоколь E27 с `cut_helical_groove` (`./output/lightbulb_e27.stl`).
