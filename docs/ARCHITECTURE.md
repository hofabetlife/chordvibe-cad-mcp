# Архитектура MCP-CAD Engine

> **Автономная инженерная 3D CAD/CAE система на чистом Rust под Windows для ИИ-агентов.**

---

## 1. Введение и Архитектурные Принципы

MCP-CAD Engine спроектирован для того, чтобы дать современным мультимодальным LLM и автономным ИИ-агентам (Claude, Antigravity, Cursor) полноценный инструментарий инженера-конструктора и расчетчика. В отличие от традиционных пакетов (SolidWorks, ANSYS, FreeCAD), где управление завязано на сотни кнопок и контекстных меню, MCP-CAD предоставляет детерминированный, строго типизированный протокольный интерфейс по стандарту **Model Context Protocol (MCP)**.

### Фундаментальные принципы проектирования:
1. **Pure Rust (Zero C++ Dependencies)**: Полный отказ от внешних компилируемых C/C++ библиотек (OpenCASCADE, MSVC C++ SDK, CMake, Clang). Все модули — от геометрических вычислений до МКЭ и физики — реализованы на 100% безопасном коде Rust (`#![deny(unsafe_code)]` в расчетных крейтах).
2. **Параметрическая история без потерь (Solid DAG)**: Моделирование строится в виде направленного ациклического графа операций. Любой шаг в истории может быть отредактирован без необходимости пересоздавать деталь.
3. **Замкнутый автономный цикл (Closed-Loop Autonomous Engineering)**:
   $$\text{Геометрия (DAG)} \longrightarrow \text{Кинематика (f64 DAE)} \longrightarrow \text{Прочность (FEA)} \longrightarrow \text{Визуальный аудит (WGPU)} \longrightarrow \text{STL Экспорт}$$
4. **Строгая изоляция потоков ввода-вывода (Stdio Hygiene)**: В режиме `stdio` дескриптор `stdout` зарезервирован исключительно под JSON-RPC сообщения MCP. Любые диагностические логи (`tracing`, `eprintln!`) маршрутизируются строго в `stderr`.
5. **Мультимодальное зрение для ИИ**: Встроенный WGPU рендерер генерирует кадры высокого разрешения и тепловые карты напряжений в Base64/PNG, позволяя LLM визуально верифицировать результат.

---

## 2. Структура Cargo Workspace

Проект разделен на 5 независимых крейтов с четко разграниченными зонами ответственности:

```
C:\Users\<username>\Documents\chordvibe-cad-mcp\
├── Cargo.toml                    # Корневой Workspace манифест (resolver = "2")
├── PRD.md                        # Спецификация требований к продукту
├── PROJECT_CONTEXT.md            # Контекст и соглашения разработки
├── README.md                     # Главная страница документации
├── docs/                         # Техническая документация
│   ├── ARCHITECTURE.md           # Архитектурный обзор (данный документ)
│   ├── MCP_API_REFERENCE.md      # Полный справочник 45 инструментов MCP
│   └── CLAUDE_DESKTOP_SETUP.md   # Руководство по интеграции с Claude Desktop
├── examples/                     # Готовые инженерные сценарии
│   ├── bracket_design.json       # Проект кронштейна с расчетом прочности
│   └── crank_mechanism.json      # Проект механизма с динамикой привода
├── src/                          # TypeScript CAD Layer & Web Studio (React + Three.js: src/cad, src/components)
│   ├── cad/                      # TS-ядро: primitives, csg_bsp, fea_solver, kinematics, optimizer, dispatcher
│   └── components/               # UI студии: Viewport3D, RibbonToolbar, Sidebars, OptimizerPanel
└── crates/
    ├── mcp-cad-core/             # Геометрическое ядро, B-Rep/CSG, DAG, материалы, STL
    ├── mcp-cad-physics/          # Собственный f64 DAE/KKT-решатель, коллизии, сочленения, моторы, реакции
    ├── mcp-cad-fea/              # 3D тетраэдризация TET4/TET10, линейный МКЭ, Мизес, FoS
    ├── mcp-cad-viewer/           # Графический конвейер WGPU, WGSL шейдеры, оффскрин-рендеринг
    └── mcp-cad-server/           # Точка входа, транспорты stdio / SSE, диспетчер инструментов
```

### Диаграмма зависимостей компонентов

```mermaid
graph TD
    CORE[crates/mcp-cad-core<br/><i>Геометрия, DAG, Материалы, STL</i>]
    PHYSICS[crates/mcp-cad-physics<br/><i>f64 Index-2 DAE, коллизии, шарниры</i>]
    FEA[crates/mcp-cad-fea<br/><i>Линейный МКЭ TET4/TET10, Мизес, FoS</i>]
    VIEWER[crates/mcp-cad-viewer<br/><i>WGPU 3D шейдеры и offscreen PNG</i>]
    SERVER[crates/mcp-cad-server<br/><i>Tokio runtime, stdio/SSE, MCP Tools</i>]

    PHYSICS -->|Part, Mesh, Material| CORE
    FEA -->|Part, Mesh, Material| CORE
    VIEWER -->|Mesh, Camera| CORE
    SERVER --> CORE
    SERVER --> PHYSICS
    SERVER --> FEA
    SERVER --> VIEWER

    style CORE fill:#e1f5fe,stroke:#0288d1,stroke-width:2px
    style PHYSICS fill:#e8f5e9,stroke:#388e3c,stroke-width:2px
    style FEA fill:#fff3e0,stroke:#f57c00,stroke-width:2px
    style VIEWER fill:#ede7f6,stroke:#512da8,stroke-width:2px
    style SERVER fill:#fce4ec,stroke:#c2185b,stroke-width:2px
```

---

## 3. Модель состояния и многопоточность (`SharedState`)

Серверная часть спроектирована на асинхронном рантайме **Tokio**. Централизованное состояние инженерного мира инкапсулировано в структуре `EngineState` и разделяется между запросами через потокобезопасную обертку:

```rust
pub type SharedState = Arc<parking_lot::RwLock<EngineState>>;
```

### Структура `EngineState`

```rust
pub struct EngineState {
    pub materials: MaterialRegistry,
    pub parts: HashMap<String, Part>,
    pub physics_world: PhysicsWorld,
    pub last_fea_reports: HashMap<String, FeaReport>,
    pub last_fea_meshes: HashMap<String, TetrahedralMesh>,
    pub last_simulation: Option<SimulationSummary>,
    pub offscreen_renderer: Arc<OffscreenRenderer>,
}
```

### Механика синхронизации и предотвращение взаимных блокировок (Deadlock-Free):
- **Тонкая гранулярность блокировок**: Чтение состояния (`state.read()`) используется для запросов, не мутирующих сцену (`list_parts`, `get_feature_tree`, `get_simulation_metrics_json`).
- **Изолированные транзакции записи**: Блокировка на запись (`state.write()`) захватывается исключительно на время исполнения конкретного инструмента в `dispatch_tool` и немедленно освобождается перед отправкой ответа.
- **WGPU рендерер**: `OffscreenRenderer` обернут в `Arc` и не блокирует глобальное состояние детали во время отрисовки кадров.

---

## 4. Подсистемы движка

### 4.1. Геометрическое ядро (`mcp-cad-core`)
- **Параметрический DAG (`FeatureTree`)**: Каждый шаг моделирования регистрируется в виде узла `FeatureNode` с уникальным `Uuid`. Полный спектр поддерживаемых операций:
  - `AddBox { width, height, depth }`: прямоугольный параллелепипед
  - `AddCylinder { radius, height, segments }`: цилиндрическое тело
  - `AddSphere { radius, sectors, stacks }`: сферическое тело
  - `AddCone { radius_bottom, radius_top, height }`: прямой и усеченный конус
  - `AddPolygonPrism { sides, outer_radius, height, chamfer_radius, ... }`: правильная призма с фасками по DIN 934
  - `AddSpurGear { teeth, module, pressure_angle, face_width, bore_diameter, hub_diameter, keyway_width, ... }`: эвольвентное прямозубое колесо DIN 867
  - `AddRevolve { profile_points, angle_deg }`: тело вращения произвольного 2D-контура
  - `AddWheelRim { rim_diameter, rim_width, spoke_count, hub_diameter, bolt_holes_count, ... }`: легкосплавный колесный диск
  - `CutHole { center, normal, radius, depth, keyway_width, keyway_depth }`: цилиндрический вырез со шпоночным пазом DIN 6885
  - `CutHelicalGroove { helix_radius, groove_radius, pitch, height, profile_type }`: винтовая канавка и резьба ISO 68-1 60°
  - `BooleanUnion { part_a, part_b }`: булево объединение (CSG Union)
  - `BooleanDifference { part_a, part_b }`: булево вычитание (CSG Difference)
  - `BooleanIntersection { part_a, part_b }`: булево пересечение (CSG Intersection)
  - `Transform { translation, rotation_deg, scale }`: аффинное преобразование твердого тела
  - `StlImport { filepath, scale_factor }`: импорт внешней полигональной геометрии
- **Пересчет геометрии (`rebuild`)**: При вызове `modify_feature` ядро заново выполняет последовательность операций DAG, гарантируя транзакционный откат при некорректных параметрах и консистентность геометрии без потери топологической информации.
- **Стоимостной оптимизатор дерева операций (`CadQueryOptimizer` / `optimize_feature_tree`)**: По аналогии с оптимизатором запросов SQL (`EXPLAIN ANALYZE`), транслирует *Логический план* ИИ-агента в оптимальный *Физический план* исполнения DAG с применением правил свертки матриц $SE(3)$ (`R1`), отсечения «мертвых» операций вне AABB (`R2`), пакетной группировки компланарных вырезов по Де Моргану (`R3`), понижения размерности 3D CSG до 2D профиля вращения `revolve` (`R4`) и слияния призмы с резьбой (`R5`).
- **Расчет масс-инерционных характеристик**: Автоматическое интегрирование объема по теореме Остроградского-Гаусса по замкнутой полигональной сетке `TriangleMesh` с вычислением центра масс, массы $m = \rho \cdot V$ и тензора инерции $I_{xx}, I_{yy}, I_{zz}$.
- **Инженерная база материалов (`MaterialRegistry`)**: Предустановленные константы для сплавов, полимеров и хрупких материалов (10 пресетов, полная кросс-языковая синхронизация Rust↔TS `P5-T11`):
  - `aluminum_6061_t6` ($E=68.9$ GPa, $\nu=0.33$, $\sigma_y=276$ MPa, $\rho=2700$ kg/m³)
  - `steel_structural_aisi1020` ($E=205.0$ GPa, $\nu=0.29$, $\sigma_y=250$ MPa, $\rho=7850$ kg/m³)
  - `steel_carbon_aisi1045` (`steel_1045`, $E=205.0$ GPa, $\nu=0.29$, $\sigma_y=350$ MPa, $\rho=7850$ kg/m³)
  - `steel_high_strength_4140` ($E=210.0$ GPa, $\nu=0.30$, $\sigma_y=655$ MPa, $\rho=7850$ kg/m³)
  - `titanium_grade5_ti6al4v` ($E=114.0$ GPa, $\nu=0.34$, $\sigma_y=880$ MPa, $\rho=4430$ kg/m³)
  - `brass_c360` ($E=100.0$ GPa, $\nu=0.34$, $\sigma_y=310$ MPa, $\rho=8500$ kg/m³)
  - `pla_filament_3dprint` ($E=3.5$ GPa, $\nu=0.36$, $\sigma_y=60$ MPa, $\rho=1240$ kg/m³)
  - `petg_filament_3dprint` ($E=2.1$ GPa, $\nu=0.38$, $\sigma_y=50$ MPa, $\rho=1270$ kg/m³)
  - `nylon_pa12` ($E=1.8$ GPa, $\nu=0.40$, $\sigma_y=45$ MPa, $\rho=1010$ kg/m³)
  - `borosilicate_glass` ($E=64.0$ GPa, $\nu=0.20$, $\sigma_y=120$ MPa, $\rho=2500$ kg/m³)

---

### 4.2. Кинематика и физика механизмов (`mcp-cad-physics`)
- Базируется на собственном **Pure-Rust многотельном решателе динамики и ограничений в двойной точности `f64`** (`MultiBodySolver`, `ADR-004` на базе `nalgebra`, Index-2 DAE / регуляризованная система KKT с дополнением Шура и Active-Set Box-LCP).
- Автоматически создаёт `RigidBody` (в `BodyRegistry`) и `Collider` (в `ColliderRegistry`: `ConvexHull`, `TriMesh` с кэшируемым `TriMeshBvh`, `Compound`, `Cube`, `Sphere`, `Cylinder`) с двухпроходным интегрированием массы, ЦМ и полного $3\times 3$ тензора инерции напрямую по замкнутой сетке `Part` с учётом полостей и отверстий (`MassProperties::from_part`).
- Интегрирует поступательную динамику трапецеидальным правилом 2-го порядка, вращательную динамику Эйлера — неявным среднеточечным предиктором (Lie–Poisson) в СК тела с транспортом угловой скорости и проекцией на $SO(3)$, а контакты — через Sweep-and-Prune AABB + GJK/EPA/SAT + изотропный конусный решатель кулоновского трения (`2x2` проектор на диск Кулона).
- **Менеджер кинематических пар (`PhysicsWorld` / `CadJointRecord`)**:
  - `Revolute`: вращательный шарнир с фиксацией оси вращения, пределами углов и возможностью подключения мотора скорости с моментом насыщения.
  - `Prismatic`: поступательный ползун/слайдер с направляющей осью, лимитами перемещения и мотором силы/скорости.
  - `Spherical`: шаровой сферический шарнир (3 степени свободы вращения).
  - `Fixed`: жесткая связка деталей (6 степеней ограничения).
  - `Gear`: редукторная кинематическая пара со связанной строкой Якобиана $\omega_b\cdot\hat{z}_b + \text{ratio}\,(\omega_a\cdot\hat{z}_a) = 0$ и честной передачей крутящего момента и реакций (включая знак для внешнего/внутреннего зацепления).
- **Приводы и точные реакции (`Pinned KKT Re-solve`)**: Плавное поддержание целевой скорости (`target_velocity`) с ограничением по пиковому моменту/силе (`max_force`) и прямое извлечение 6-компонентного силового винта реакции $\boldsymbol{\lambda}$ (`joint_reaction_force`, `get_part_load_cases` $\to$ `run_fea_from_simulation`).
- **Сбор телеметрии (`SimulationSummary`)**: Дискретное интегрирование с шагом $\Delta t$, нелинейная проекция на многообразие $\Phi(\mathbf{q})=\mathbf{0}$, фиксация пространственных траекторий $P(t)$, ориентаций $Q(t)$, реакций в шарнирах и событий коллизий (`Started` / `Stopped`), плюс инструменты кинематического анализа (`analyze_mechanism`, `check_interference`, `sweep_joint` с `ClosedLoopSolver`).

---

### 4.3. Конечно-элементный анализ прочности (`mcp-cad-fea`)
- **Объемная сетка (`TET4` / `TET10`)**: Автоматическая тетраэдризация триангулированной геометрии детали (`TET4`: 4 узла, 12 DoF; квадратичный `TET10`: 10 узлов, 30 DoF с 4-точечной квадратурой Гаусса 2-го порядка, устраняющий сдвиговое запирание).
- **Матрица упругости изотропного тела $D$ (Закон Гука в 3D)**:
  $$D = \frac{E}{(1+\nu)(1-2\nu)} \begin{bmatrix} 1-\nu & \nu & \nu & 0 & 0 & 0 \\ \nu & 1-\nu & \nu & 0 & 0 & 0 \\ \nu & \nu & 1-\nu & 0 & 0 & 0 \\ 0 & 0 & 0 & \frac{1-2\nu}{2} & 0 & 0 \\ 0 & 0 & 0 & 0 & \frac{1-2\nu}{2} & 0 \\ 0 & 0 & 0 & 0 & 0 & \frac{1-2\nu}{2} \end{bmatrix}$$
- **Элементная матрица жесткости**:
  $$K_e = V_e B^T D B \quad (12 \times 12)$$
  где $V_e$ — объем тетраэдра, $B$ ($6 \times 12$) — матрица градиентов формы.
- **Глобальная сборка и решатель**:
  Глобальная матрица жесткости $K$ собирается в разреженном формате CSR (Compressed Sparse Row). Граничные условия Дирихле (закрепление граней `fixed_faces` или плоскостей `fixed_plane`) и нагрузки Неймана (сосредоточенные и распределенные силы) применяются к системе $K u = F$. Решение вычисляется методом сопряженных градиентов (Conjugate Gradient) с контролем невязки и защитным таймаутом (10 с).
- **Тензор напряжений Коши и эквивалентные напряжения по Мизесу**:
  $$\sigma = D B u_e = [\sigma_x, \sigma_y, \sigma_z, \tau_{xy}, \tau_{yz}, \tau_{zx}]^T$$
  $$\sigma_{vM} = \sqrt{\frac{1}{2} \left[ (\sigma_x - \sigma_y)^2 + (\sigma_y - \sigma_z)^2 + (\sigma_z - \sigma_x)^2 + 6(\tau_{xy}^2 + \tau_{yz}^2 + \tau_{zx}^2) \right]}$$
- **Коэффициент запаса прочности (Factor of Safety)**:
  $$FoS = \frac{\sigma_{\text{yield}}}{\max(\sigma_{vM})}, \quad \text{Verdict} = \begin{cases} \text{"PASS"}, & FoS \ge 1.0 \\ \text{"FAIL"}, & FoS < 1.0 \end{cases}$$

---

### 4.4. Визуализация и рендеринг (`mcp-cad-viewer`)
- **Графический стек**: Построен на **WGPU 22** поверх нативных графических бэкендов Windows (DirectX 12 / Vulkan).
- **Headless Offscreen Buffer**: Рендеринг кадра в текстуру `wgpu::TextureFormat::Rgba8Unorm` с соблюдением выравнивания строк видеопамяти по 256 байт (`COPY_BYTES_PER_ROW_ALIGNMENT`).
- **Шейдеры WGSL**:
  - `cad_mesh.wgsl`: Blinn-Phong затенение твердых тел с направленным светом и контурным каркасом ребер.
  - `fea_heatmap.wgsl`: Процедурная интерполяция напряжений по цветовой градиентной шкале:
    $$\text{Синий } (0.0) \longrightarrow \text{Циан } (0.25) \longrightarrow \text{Зеленый } (0.5) \longrightarrow \text{Желтый } (0.75) \longrightarrow \text{Красный } (1.0)$$
- **Кодирование изображений**: Кадры упаковываются в PNG с помощью библиотеки `image` и кодируются в Base64 для передачи мультимодальной нейросети прямо внутри ответа инструмента MCP.

---

### 4.5. Серверный слой протокола MCP (`mcp-cad-server`)
- **Спецификация**: Model Context Protocol (редакция `2024-11-05`).
- **Поддерживаемые методы**:
  - `initialize`: согласование версии протокола и манифеста возможностей сервера (`capabilities.tools`).
  - `notifications/initialized`: подтверждение готовности клиента.
  - `ping`: проверка доступности.
  - `tools/list`: отдача массива из 45 строгих JSON-Schema определений инструментов.
  - `tools/call`: исполнение указанного инструмента с аргументами.
- **Поддерживаемые транспорты**:
  - **Stdio Loop**: Чтение строк JSON-RPC из `stdin` и немедленный сброс (`flush`) ответов в `stdout`.
  - **HTTP/SSE Server**: Построен на базе **Axum** и **Tower-HTTP**. Поддерживает конечные точки `GET /sse` (поток JSON-RPC + прогресса `coupled_sim`), `POST /message` и REST/SSE API сопряжённого запекания `HHT-α`: `POST /api/coupled-sim/bake`, `GET /api/coupled-sim/events`, `GET /api/coupled-sim/status[/:job_id]`, `POST /api/coupled-sim/cancel/:job_id`, `GET /api/coupled-sim/frames/[:sim_id/]:frame_index`.

---

## 5. Сквозной цикл обработки вызова инструмента (Tool Call Lifecycle)

```mermaid
sequenceDiagram
    autonumber
    actor AI as AI Agent (Claude/Cursor)
    participant T as Transport (Stdio / SSE)
    participant P as MCP Protocol Layer
    participant S as SharedState (RwLock)
    participant D as CAD/Physics/FEA/Viewer

    AI->>T: JSON-RPC "tools/call" (name, args)
    T->>P: Parse JSON request
    P->>S: state.write() / state.read()
    S->>D: Dispatch tool execution
    D-->>D: Rebuild DAG / Solve FEA / Step Physics / Render WGPU
    D-->>S: Return Result (JSON / Base64 Image)
    S-->>P: Package into ToolCallResult
    P-->>T: Format JSON-RPC 2.0 Success/Error Response
    T-->>AI: Stream payload back to Agent
```

1. Клиент (ИИ-агент) отправляет JSON-RPC запрос вызова инструмента в поток `stdin` или HTTP POST `/message`.
2. Сервер валидирует аргументы запроса по JSON-Schema.
3. Диспетчер блокирует состояние на запись, передает параметры соответствующему модулю (Core / Physics / FEA / Viewer).
4. Модуль выполняет вычисления: обновляет DAG, производит МКЭ-расчет или отрисовывает offscreen-кадр.
5. Результат упаковывается в спецификацию `ToolCallResult`:
   - Для текстовых ответов: блок `{"type": "text", "text": "..."}` со структурированным JSON.
   - Для визуальных ответов: дополнительный блок `{"type": "image", "data": "<base64>", "mimeType": "image/png"}`.
6. JSON-RPC ответ сериализуется и отправляется агенту.

---

## 6. Безопасность и отказоустойчивость

- **Никаких аварийных падений (Zero-Panic Guarantee)**: Запрещены неконтролируемые вызовы `unwrap()` в обработчиках MCP. При любых ошибках входных данных (неверный ID детали, сингулярная геометрия, вырожденный тетраэдр) клиенту возвращается структурированная ошибка `ToolCallResult::error(...)`.
- **Защита от зацикливания решателей**: Итерационный МКЭ-солвер имеет жесткий лимит итераций и максимальный таймаут (10 с). При превышении возвращается информативное сообщение об ошибке.
- **Чистота канала Stdio**: Гарантируется библиотечной конфигурацией `tracing_subscriber` с выводом строго в `stderr`.
