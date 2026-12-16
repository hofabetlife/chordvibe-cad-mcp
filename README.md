# MCP-CAD Engine: Автономная CAD/CAE система на Rust для ИИ-агентов

<div align="center">

[![Rust](https://img.shields.io/badge/rust-1.91%2B-orange.svg?logo=rust&logoColor=white)](https://www.rust-lang.org)
[![Platform](https://img.shields.io/badge/platform-Windows%20x64%20%7C%20Linux-blue.svg?logo=windows&logoColor=white)](https://www.microsoft.com/windows)
[![Dependencies](https://img.shields.io/badge/dependencies-Zero%20C%2B%2B%20%2F%20Pure%20Rust-brightgreen.svg)](Cargo.toml)
[![Protocol](https://img.shields.io/badge/MCP-2024--11--05-blueviolet.svg)](https://modelcontextprotocol.io)
[![Tools](https://img.shields.io/badge/MCP%20Tools-69%20(full%20%7C%20engineering%20%7C%20cad__basic)-blueviolet.svg)](docs/MCP_API_REFERENCE.md)
[![Tests](https://img.shields.io/badge/tests-cargo%20test%20--workspace%20%7C%20npm%20test-brightgreen.svg)](TASKS.md)
[![License](https://img.shields.io/badge/license-MIT%20%2F%20Apache--2.0-blue.svg)](LICENSE)

**Автономная инженерная среда 3D CAD/CAE на чистом Rust (Zero C++), спроектированная под прямое управление ИИ-агентами по протоколу Model Context Protocol (MCP) и дополненная тонким веб-клиентом Web Studio.**

[Быстрый старт](#-быстрый-старт-quick-start) •
[Подключение к ИИ](#-подключение-к-популярным-ии-клиентам) •
[Инструменты MCP (69)](#-сводная-таблица-инструментов-mcp-69-tools) •
[AI-Native Возможности](#-ai-native-cad-experience-новые-горизонты-для-ии-агентов) •
[Архитектура](#-архитектура-системы) •
[Примеры промптов](#-готовые-промпты-для-ии-агентов)

</div>

---

## 🚀 Что такое MCP-CAD Engine?

Традиционные CAD-пакеты (SolidWorks, ANSYS, FreeCAD) созданы для человека с мышью и графическим интерфейсом. Они сложны для автоматизации, а нейросетевые полигональные генераторы (text-to-3D) создают «визуальные меши», непригодные для точного машиностроения, кинематики и МКЭ.

**MCP-CAD Engine** устраняет этот разрыв: это единое автономное инженерное ядро на **чистом Rust (Zero C++ dependency)** с 63 инструментами MCP и тонким клиентом **Web Studio** (React + Three.js), предоставляющее мультимодальным моделям (Claude, Antigravity, Cursor, локальным LLM) интерфейс профессионального конструктора и расчётчика:

```mermaid
flowchart LR
    A["📐 Проектирование<br/>(Solid DAG, manifold-rust CSG, 2D-эскизы, Z-Sculpt)"] --> B["⚙️ Сборка и кинематика<br/>(mate_parts, f64 Index-2 DAE, Z-up)"]
    B --> C["🧪 Анализ прочности<br/>(МКЭ TET10/TET4, сборки, HHT-α)"]
    C --> D["👁️ Визуальный аудит<br/>(WGPU PNG, multiview_2x2, clip_plane)"]
    D --> E["🖨️ Экспорт в производство<br/>(STEP AP214, 3MF, GLB, STL)"]
    D -.->|"Итерация<br/>(CRUD / CBO)"| A

    style A fill:#e1f5fe,stroke:#0288d1,stroke-width:2px
    style B fill:#e8f5e9,stroke:#388e3c,stroke-width:2px
    style C fill:#fff3e0,stroke:#f57c00,stroke-width:2px
    style D fill:#ede7f6,stroke:#512da8,stroke-width:2px
    style E fill:#fce4ec,stroke:#c2185b,stroke-width:2px
```

---

## ✨ Ключевые возможности

1. **Параметрическое Solid DAG-моделирование, ядро `manifold-rust` (`ADR-0001`), эскизы и скульптинг**:
   - **Pure-Rust CSG на базе `manifold-rust`**: булевы операции (`boolean_union`, `boolean_difference`, `boolean_intersection`), вырезы отверстий (`cut_hole` с опцией `through` и шпоночным пазом DIN 6885) и винтовых канавок/резьбы ISO 68-1 (`cut_helical_groove`) выполняются через `MeshGLP<f64, u32>` и `CrossSection` (`clipper2-rust`) с гарантией 2-многообразности (`watertight`) и наследованием именованных граней (`face_id`).
   - **12 параметрических примитивов (`add_feature_primitive`) и 2D-эскиз (`extrude_sketch`)**: `box`, `cylinder`, `cone`, `sphere`, `polygon_prism` (DIN 934), `spur_gear` (DIN 867 / ISO 53), `revolve`, `wheel_rim`, `helix`, `coil_spring`, `sculpt_clay_sphere`, `sculpt_bust_blank`, а также выдавливание замкнутого 2D-профиля `extrude_sketch` с внутренними отверстиями `holes` и скруглением углов `corner_fillet_radius` на плоскостях `xy | xz | yz`.
   - **Массивы, чистовая обработка и быстрое CRUD-редактирование**: `linear_pattern`, `circular_pattern`, `mirror_part`, скругление/фаска рёбер (`fillet_edges`, `chamfer_edges`), оболочка (`shell_part`), трансформации (`transform_part`), редактирование/удаление/подавление шагов DAG (`modify_feature`, `manage_feature`), управление деталями (`update_part`, `clone_part`, `clear_scene`) и ленивая адаптивная тесселяция (`tessellate_part`).
   - **Органический скульптинг (`Z-Sculpt & Dyntopo`)**: кисти `sculpt_stroke` (`standard`, `clay_buildup`, `inflate`, `smooth`, `flatten`, `crease`, `move`, `snake_hook`) с симметрией XYZ / радиальной симметрией, локальным перестроением сетки Dyntopo и глобальным подразделением `subdivide_mesh` (1-в-4 со сглаживанием Таубина).

2. **AI-Native интроспекция, сборка и пакетная оптимизация**:
   - **Интроспекция геометрии (`query_part_geometry`)**: возвращает точный AABB, объём, площадь, центр масс и массив именованных граней `faces[]` (`id`, `name`, `aliases`, `role`, `kind`, `normal_or_axis`, `sample_point`) с поддержкой фильтра `where` для привязки МКЭ, сборки и финишной обработки.
   - **Инженерная сборка (`mate_parts`, `measure_distance`)**: выравнивание деталей в 1 вызов (`coincident` со смещением/заподлицо и `concentric` по оси) и точное измерение расстояния между поверхностями/гранями, угла нормалей и соосности.
   - **Транзакционность и CBO-оптимизатор**: пакетное атомарное выполнение (`batch_cad_operations`), параметрические рецепты (`apply_recipe`: `flanged_bushing`, `stepped_shaft`, `gear_transmission`, `coil_spring`) и стоимостной оптимизатор дерева операций (`optimize_feature_tree`).

3. **Динамика подвижных механизмов (`f64` Index-2 DAE, Z-up)**:
   - Полный спектр кинематических сочленений (`create_joint`, `manage_joint`): `revolute`, `prismatic`, `spherical`, `fixed` и `gear` (с прямой передачей крутящего момента).
   - **Z-up система координат в физике**: вектор гравитации в `PhysicsWorld` и `run_physics_simulation` по умолчанию равен **`[0.0, 0.0, -9.81] m/s²`** (переопределяется параметром `gravity`), для повторных прогонов предусмотрен сброс состояния `reset_physics_state`.
   - Управляемые сервоприводы (`set_joint_motor`), `TriMeshBvh`-коллизии с сухим трением Кулона, анализ подвижности (`analyze_mechanism`), проверка зазоров/интерференции (`check_interference`, `sweep_joint`), аналитическая прочность зубьев шестерён (`check_gear_strength`) и перенос пиковых реакций Лагранжа $\boldsymbol{\lambda}$ в квазистатический МКЭ (`get_part_load_cases` $\to$ `run_fea_from_simulation`).

4. **Линейный, сборочный и нелинейный МКЭ (`mcp-cad-fea`, `ADR-0002`, `ADR-005`)**:
   - **Статический МКЭ (`run_fea_analysis`)**: по умолчанию использует **`accuracy_mode: "standard"`** и квадратичную гранично-согласованную сетку **`element_order: 2` (`TET10 + fe_snap`)**; при явном выборе линейного `TET4` (`element_order: 1` / `accuracy_mode: "fast"`) выдаёт предупреждение `TET4_SHEAR_LOCKING_RISK`. Поддерживает **многотельный сборочный МКЭ** (`part_ids` + `tied_contacts`) и сходимость Ричардсона (`convergence_study`).
   - **Сопряжённая нелинейная динамика `HHT-α` (`bake_coupled_simulation`, `query_simulation_frame`)**: Co-Rotated FEM ($\mathbf{F} = \mathbf{R}\mathbf{U}$), $J_2$-пластичность фон Мизеса, контакт `Augmented Lagrangian` / `Mortar` с трением Кулона, локальное разрушение Бажанта (`ElementErosion` и `FaceSplitting`) и разреженные решатели (`SparseLdlt`, `IC(0)-PCG`, `SSOR-PCG`). Эталоны верификации — в [`docs/PHYSICS_FEA_ACCURACY.md`](docs/PHYSICS_FEA_ACCURACY.md).

5. **Единый Pure-Rust бэкенд, тонкий Three.js/React Web Studio (Фаза 6) и WGPU-рендеринг**:
   - **Завершена Фаза 6 (`Single Engine`)**: дублирующий TypeScript-движок CAD/FEA/физики полностью удалён; все геометрические, физические, МКЭ- и рендер-вычисления выполняются исключительно в Rust, а Web Studio (`React 19` + `Three.js` + `Express`/`Vite`) работает как тонкий клиент через REST/SSE/MCP API Rust-сервера.
   - **Улучшенный headless-рендеринг (`capture_viewport`, `get_fea_heatmap_image`)**: WGPU с автоматическим Pure-Rust CPU-растеризатором fallback; поддержка всех 6 ортогональных видов (`front|back|left|right|top|bottom`) + `isometric`, орбитальной и произвольной камеры (`camera_orbit`, `camera_eye`/`camera_target`), мультивид-сетки **`layout: "multiview_2x2"`**, плоскости сечения **`clip_plane`** (`mid_x|mid_y|mid_z|{origin, normal}`) и оверлея граничных условий/шарниров **`show_annotations`**, а также нативное окно `open_preview_window`.

6. **Инженерная библиотека и кастомные материалы (`create_part`, `update_part`, `define_material`)**:
   - 10 встроенных материалов (стали `1020`/`1045`/`4140`, алюминий `6061-T6`, титан `Ti-6Al-4V`, латунь `C360`, полимеры `PLA`/`PETG`/`Nylon PA12`, стекло `borosilicate_glass`) и регистрация пользовательских упругих/нелинейных материалов через `define_material`.

7. **Промышленный экспорт (`STEP`, `3MF`, `GLB`, `STL`) и профили инструментов**:
   - **`export_step`** (`monstertruck-io` / `monstertruck-step`): точный аналитический B-Rep экспорт в стандарт **ISO 10303-21 AP214** (в `mm`).
   - **`export_3mf`**: 3MF-контейнер для 3D-печати и сборок (в `mm`) с именами деталей и цветами материалов.
   - **`export_glb`**: бинарный glTF 2.0 с PBR-материалами (`glb_unit: "m" | "mm"`).
   - **`export_stl` / `import_stl`**: бинарный и ASCII STL с **`stl_unit` по умолчанию `"mm"`** (`"mm" | "m"` на экспорт; `"mm" | "m" | "auto"` на импорт).
   - **Профили и автогенерация доков**: флаг `--tool-profile <full|engineering|cad_basic>` (`69` / `66` / `40` инструментов) для экономии контекста LLM и `--dump-api-docs` для генерации справочника схем из кода.

---

## ⚡ Быстрый старт (Quick Start)

### Системные требования
- **ОС**: Windows 10 / 11 x64 или Linux (Debian / Ubuntu x86_64).
- **Компилятор**: Rust $\ge 1.91$ (зафиксирован в [`rust-toolchain.toml`](rust-toolchain.toml); зависимости в `Cargo.lock` требуют `rustc >= 1.89`, устанавливается через [rustup.rs](https://rustup.rs)).
- **Web Studio (опционально)**: Node.js $\ge 20$ для запуска тонкого клиента на порту `3000`.
- **Видеоподсистема**: Любая видеокарта с поддержкой DirectX 12 или Vulkan (в безголовом Linux автоматически подключается программный адаптер Mesa Lavapipe `WGPU_BACKEND=vulkan LIBGL_ALWAYS_SOFTWARE=1` либо встроенный CPU-растеризатор `software.rs`).

### 1. Клонирование и сборка
```powershell
git clone https://github.com/hofabetlife/chordvibe-cad-mcp.git
cd chordvibe-cad-mcp
cargo build --release -p mcp-cad-server
```
*Исполняемый файл будет собран в `./target/release/mcp-cad-server.exe`.*

### 2. Запуск в режиме Stdio (для локальных ИИ-агентов)
```powershell
cargo run --release -p mcp-cad-server -- --mode stdio
# Опционально: профиль инструментов и генерация справочника API:
cargo run --release -p mcp-cad-server -- --mode stdio --tool-profile engineering
cargo run --release -p mcp-cad-server -- --dump-api-docs > docs/MCP_API_REFERENCE.md
```
*Поддерживаемые профили `--tool-profile`: `full` (все 69 инструментов, по умолчанию), `engineering` (66 инструментов без `sculpt_stroke`/`subdivide_mesh`/`remesh_mesh`) и `cad_basic` (40 базовых инструментов моделирования, сборки, валидации, экспорта и проектов).*

### 3. Запуск в режиме HTTP / Server-Sent Events (SSE) и Web Studio
```powershell
# Rust MCP + REST/SSE сервер (порт 8080):
cargo run --release -p mcp-cad-server -- --mode sse --port 8080

# Тонкий клиент Web Studio (порт 3000, проксирует Rust-сервер):
npm install
npm run dev
```
*Сервер слушает входящие SSE-соединения на `http://127.0.0.1:8080/sse` и принимает вызовы JSON-RPC через POST на `http://127.0.0.1:8080/message`.*

### 4. Запуск на Linux / macOS и в Docker (Headless GPU / Lavapipe)
```bash
# Нативный запуск на Linux/macOS:
chmod +x ./run_server.sh
./run_server.sh --mode sse --port 8080

# Сборка и запуск в Docker-контейнере:
docker build -t mcp-cad-server .
docker run --rm -p 8080:8080 mcp-cad-server
```

---

## 🔌 Подключение к популярным ИИ-клиентам

### 1. Claude Desktop (Windows)

Конфигурационный файл Claude Desktop расположен по пути:
```
%APPDATA%\Claude\claude_desktop_config.json
```

Откройте его и добавьте секцию `cad-engine`:

```json
{
  "mcpServers": {
    "cad-engine": {
      "command": "C:\\Users\\<username>\\Documents\\chordvibe-cad-mcp\\target\\release\\mcp-cad-server.exe",
      "args": [
        "--mode",
        "stdio"
      ],
      "env": {
        "RUST_LOG": "info"
      }
    }
  }
}
```

> [!NOTE]
> Подробные инструкции, правила экранирования путей и просмотр логов доступны в [Руководстве по настройке Claude Desktop](docs/CLAUDE_DESKTOP_SETUP.md).

---

### 2. Cursor IDE

1. Откройте **Settings** (`Ctrl+,`) $\to$ вкладка **Features** $\to$ **MCP**.
2. Нажмите **+ Add New MCP Server**.
3. Заполните поля:
   - **Name**: `cad-engine`
   - **Type**: `command`
   - **Command**: `C:\Users\<username>\Documents\chordvibe-cad-mcp\target\release\mcp-cad-server.exe --mode stdio`
4. Нажмите **Save**. Зелёный индикатор подтвердит доступность всех 69 инструментов (полный Pure-Rust MCP; при необходимости добавьте `--tool-profile engineering` или `cad_basic`).

---

### 3. Antigravity и автономные агенты

- **Stdio-подключение**: Укажите бинарник `mcp-cad-server.exe` с аргументом `--mode stdio`. Все логи выводятся строго в `stderr`, сохраняя `stdout` чистым для JSON-RPC.
- **Сетевое подключение (SSE)**: Запустите сервер с ключом `--mode sse --port 8080` и подключите агент по URL `http://127.0.0.1:8080/sse`.
- **Локальный скилл агента**: Синхронизация [`SKILL.md`](SKILL.md) в локальный каталог скиллов выполняется скриптом `powershell -ExecutionPolicy Bypass -File scripts/sync-skill.ps1`.

---

## 🧠 AI-Native CAD Experience: Новые горизонты для ИИ-агентов

MCP-CAD Engine спроектирован специально для преодоления фундаментальных проблем LLM в пространственном мышлении и сетевом взаимодействии:

1. **Интроспекция геометрии и именованные грани (`query_part_geometry`)**:
   - Инструмент возвращает точный AABB, объём, площадь, центр масс и массив `faces[]` (`id`, `name`, `aliases`, `role`, `kind`, `normal_or_axis`, `sample_point`) с поддержкой фильтра `where`. Агент привязывает `run_fea_analysis` (`fixed`/`loads`), `mate_parts`, `fillet_edges`/`chamfer_edges` и `shell_part` к семантическим граням (`"cap_bottom"`, `"hole_wall:*"`, `face_id`), а не к сырым координатам.
2. **Пакетное атомарное выполнение и быстрый CRUD-откат**:
   - `batch_cad_operations` выполняет десятки шагов за один JSON-RPC вызов с полным транзакционным откатом при ошибке.
   - Ошибочный шаг или неудачный материал исправляются за 1 вызов через `manage_feature` (`delete` | `suppress` | `unsuppress`), `modify_feature`, `update_part`, `clone_part`, `manage_joint`, `reset_physics_state` и `clear_scene`.
3. **2D-эскизы, сборочные сопряжения и визуальный аудит 2×2**:
   - `extrude_sketch` строит сложные профили с отверстиями `holes` и скруглениями углов `corner_fillet_radius` на плоскостях `xy | xz | yz`; `mate_parts` стыкует детали по граням (`coincident`/`concentric`), а `capture_viewport` / `get_fea_heatmap_image` с `layout: "multiview_2x2"` и `clip_plane` отдают 4 ракурса или разрез за 1 запрос.
4. **Компактные схемы и `--tool-profile`**:
   - Профили `--tool-profile <full|engineering|cad_basic>` позволяют адаптировать размер `tools/list` под контекстное окно локальных LLM, сохраняя полную обратную совместимость парсера.
5. **Стоимостной оптимизатор дерева операций — Cost-Based CAD Query Optimizer (`optimize_feature_tree` / `EXPLAIN ANALYZE`)**:
   - Разделяет **Логический план** и **Физический план**, применяет 5 правил алгебраической и геометрической перезаписи (`R1_TRANSFORM_FUSION`, `R2_AABB_DEAD_OP_CULLING`, `R3_DEMORGAN_CSG_BATCH`, `R4_COAXIAL_REVOLVE_REDUCTION`, `R5_ANALYTICAL_PRISM_THREAD_FUSION`) с проверкой сохранения замкнутости, рода $g$ и объёма ($\Delta V / V \le 1\%$).

---

## 🛠️ Сводная таблица инструментов MCP (69 Tools)

| № | Имя инструмента | Входные параметры | Выходные данные | Назначение |
|:---:|---|---|---|---|
| **1** | `create_part` | `name: str`, `material?: str`, `part_id?: str`, `is_fixed?: bool` | `{ part_id: str }` | Создать деталь (`"ground"`/`"world"` запрещены) с заданным материалом и фиксацией |
| **2** | `list_parts` | *(нет)* | `{ parts: [...] }` | Получить список всех деталей, габариты и массу |
| **3** | `delete_part` | `part_id: str` | `{ status: "deleted" }` | Удалить деталь из сцены, физики и кэша |
| **4** | `add_feature_primitive` | `part_id: str`, `primitive_type: str`, `params: obj` | `{ feature_id: str }` | Добавить примитив (`box`, `cylinder`, `cone`, `sphere`, `polygon_prism`, `spur_gear`, `revolve`, `wheel_rim`, `helix`, `coil_spring`, `sculpt_clay_sphere`, `sculpt_bust_blank`) в DAG |
| **5** | `cut_hole` | `part_id: str`, `position: [3]`, `normal: [3]`, `radius: num`, `through?: bool`, `depth?: num`, `keyway_width?: num`, `keyway_depth?: num` | `{ feature_id: str }` | Вырезать отверстие в твердом теле (опционально сквозное и со шпоночным пазом DIN 6885) |
| **6** | `modify_feature` | `part_id: str`, `feature_id: str`, `params: obj` | `{ status: "updated", dimensions: [3] }` | Изменить параметры любого шага в истории DAG с транзакционным откатом |
| **7** | `get_feature_tree` | `part_id: str` | `{ dag: [...] }` | Получить полную историю дерева операций детали |
| **8** | `cut_helical_groove` | `part_id: str`, `helix_radius: num`, `groove_radius: num`, `pitch: num`, `height: num`, `start_z?: num`, `starts?: int`, `is_right_hand?: bool`, `profile_type?: "circular"\|"metric_60"` | `{ feature_id: str, status: "helical_groove_cut" }` | Нарезать винтовые канавки или метрическую резьбу 60° по ISO 68-1 |
| **9** | `boolean_difference` | `target_part_id: str`, `tool_part_id: str`, `keep_tool?: bool`, `new_part_id?: str` | `{ feature_id: str, status: "boolean_difference_applied" }` | Вычесть геометрию инструмента из детали (3D CSG Difference через `manifold-rust`) |
| **10** | `tessellate_part` | `part_id: str`, `quality?: "coarse"\|"medium"\|"fine"`, `chord_tolerance?: num`, `angular_tolerance_deg?: num`, `max_edge_length?: num` | `{ part_id: str, quality: str, vertices_count: int, triangles_count: int }` | Выполнить адаптивную тесселяцию детали без сброса `revision` и МКЭ |
| **11** | `create_joint` | `joint_type: str`, `part_a: str`, `part_b: str`, `anchor_a?: [3]`, `anchor_b?: [3]`, `axis?: [3]`, `axis_a?: [3]`, `axis_b?: [3]`, `limits?: [2]`, `limits_unit?: str`, `ratio?: num`, `teeth_a?: int`, `teeth_b?: int` | `{ joint_id: str }` | Создать сочленение (`revolute`, `prismatic`, `spherical`, `fixed`, `gear`) |
| **12** | `set_joint_motor` | `joint_id: str`, `target_velocity: num`, `max_force: num` | `{ status: "motor_active" }` | Включить сервопривод на `revolute` (`rad/s`, `N·m`) или `prismatic` (`m/s`, `N`) |
| **13** | `run_physics_simulation` | `duration_seconds: num`, `step_size_ms?: num`, `gravity?: [3]` | `{ success: bool, steps_simulated: int, trajectory_summary: obj, peak_joint_forces: obj, collisions: [...] }` | Провести динамическую симуляцию механизма во времени (Z-up `gravity` по умолч. `[0, 0, -9.81]`) |
| **14** | `run_fea_analysis` | `part_id?: str`, `part_ids?: [str]`, `tied_contacts?: [...]`, `fea_case?: str`, `mesh_density?: str`, `accuracy_mode?: str`, `element_order?: 1\|2`, `fixed?: [...]`, `loads?: [...]`, `convergence_study?: bool` | `{ max_von_mises_mpa: num, yield_strength_mpa: num, safety_factor: num, max_displacement_mm: num, status: "PASS"\|"FAIL", warnings: [...] }` | Выполнить 3D МКЭ-расчёт одной детали или сборки (по умолч. `standard` + `TET10`) |
| **15** | `get_fea_heatmap_image` | `part_id: str`, `camera_preset?: str`, `camera_orbit?: obj`, `camera_eye?: [3]`, `camera_target?: [3]`, `layout?: "single"\|"multiview_2x2"`, `clip_plane?: str\|obj`, `show_annotations?: bool`, `width?: int`, `height?: int` | `{ colormap_legend: obj }` + `image/png` | Получить 3D-снимок тепловой карты напряжений по Мизесу |
| **16** | `capture_viewport` | `camera_preset?: str`, `part_id?: str`, `camera_orbit?: obj`, `camera_eye?: [3]`, `camera_target?: [3]`, `layout?: "single"\|"multiview_2x2"`, `clip_plane?: str\|obj`, `show_annotations?: bool`, `width?: int`, `height?: int`, `debug_mode?: bool` | `{ camera_preset: str, format: "image/png" }` + `image/png` | Сделать оффскрин 3D-снимок сцены/детали, мультивид 2×2 или разрез |
| **17** | `open_preview_window` | `part_id?: str` | `{ status: "opened"\|"preview_window_opened" }` | Открыть или сфокусировать нативное окно 3D-просмотра |
| **18** | `import_stl` | `filepath: str`, `part_id?: str`, `name?: str`, `material?: str`, `stl_unit?: "mm"\|"m"\|"auto"` | `{ part_id: str, name: str, vertices_count: int, triangles_count: int, status: "stl_imported" }` | Импортировать 3D-модель STL в сцену (`stl_unit` по умолч. `"mm"`) |
| **19** | `export_stl` | `part_id: str`, `filepath: str`, `binary?: bool`, `quality?: "coarse"\|"medium"\|"fine"`, `chord_tolerance?: num`, `stl_unit?: "mm"\|"m"` | `{ file_path: str, triangles_count: int }` | Экспортировать деталь с валидной сеткой в STL (`stl_unit` по умолч. `"mm"`) |
| **20** | `get_simulation_metrics_json` | *(нет)* | `{ current_metrics: obj }` | Получить агрегированный отчёт телеметрии по всей сцене и расчётам |
| **21** | `query_part_geometry` | `part_id: str`, `where?: obj` | `{ part_id: str, bounding_box: obj, volume: num, surface_area: num, center_of_mass: [3], faces: [...] }` | Топологическая инспекция: AABB, объём, площадь, центр масс и именованные грани `faces[]` |
| **22** | `boolean_union` | `target_part_id: str`, `tool_part_id: str`, `keep_tool?: bool`, `new_part_id?: str` | `{ target_part_id: str, feature_id: str, status: "union_applied", vertices_count: int, triangles_count: int }` | Булево объединение двух деталей (3D CSG Union через `manifold-rust`) |
| **23** | `boolean_intersection` | `target_part_id: str`, `tool_part_id: str`, `keep_tool?: bool`, `new_part_id?: str` | `{ target_part_id: str, feature_id: str, status: "intersection_applied", vertices_count: int, triangles_count: int }` | Булево пересечение двух деталей (3D CSG Intersection через `manifold-rust`) |
| **24** | `transform_part` | `part_id: str`, `translation?: [3]`, `rotation_deg?: [3]`, `scale?: [3]`, `pivot_face?: obj`, `align_face?: obj` | `{ part_id: str, feature_id: str, status: "transformed", bounding_box: obj, volume: num }` | Применить смещение, поворот RPY, масштабирование или привязку граней к детали в DAG |
| **25** | `define_material` | `id: str`, `young_modulus_gpa: num`, `poisson_ratio: num`, `yield_strength_mpa: num`, `density_kg_m3: num`, `name?: str`, `ultimate_strength_mpa?: num`, `hardening_modulus_gpa?: num`, `fracture_strain?: num`, `fracture_energy_j_m2?: num`, `friction_coeff?: num`, `failure_mode?: "ductile"\|"brittle"` | `{ status: "material_registered", material_id: str, properties: obj }` | Зарегистрировать кастомный упругий или нелинейный материал для МКЭ и физики |
| **26** | `batch_cad_operations` | `operations: [...]` | `{ success: bool, count: int, results: [...] }` | Атомарное пакетное выполнение цепочки CAD-операций с откатом при ошибке |
| **27** | `validate_mesh` | `part_id: str`, `expected_genus?: int`, `strict_slivers?: bool` | `{ is_watertight: bool, boundary_edges_count: int, non_manifold_edges_count: int, euler_characteristic: int, genus: int, status: "PASS"\|"WARN"\|"FAIL", topology: obj, geometry: obj, angle_stats: obj }` | Топологическая диагностика замкнутости сетки (Watertight, $\chi$, род $g$, sliver gate) |
| **28** | `optimize_feature_tree` | `part_id: str`, `apply?: bool` | `{ status: "optimized", applied: bool, logical_nodes_count: int, physical_nodes_count: int, cost_reduction_pct: num, explain_analyze_text: str }` | Стоимостной оптимизатор DAG (`EXPLAIN ANALYZE`, правила `R1`–`R5`, контроль объёма $\le 1\%$) |
| **29** | `set_units` | `length_unit: "mm"\|"m"` | `{ status: "units_updated", length_unit: str }` | Переключить активную единицу длины сессии (`"mm"` по умолч. или `"m"`) |
| **30** | `save_project` | `path: str`, `project_name?: str` | `{ status: "saved", path: str, schema_version: "1.0.0", file_size_bytes: int }` | Сохранить полное состояние сцены, DAG, шарниры и требования в версионированный JSON |
| **31** | `load_project` | `path: str` | `{ status: "loaded", path: str, parts_count: int, joints_count: int }` | Транзакционно загрузить проект из JSON с пересборкой геометрии и физики |
| **32** | `set_requirements` | `requirements: [...]`, `part_id?: str`, `scope?: "part"\|"scene"`, `auto_check?: bool`, `length_unit?: str` | `{ status: "requirements_set", count: int, auto_check: bool }` | Задать инженерные требования (`bbox_max`, `bbox_min`, `mass_max`, `mesh_valid`, `min_safety_factor`, `no_interference`, `mechanism_dof`) |
| **33** | `check_requirements` | `part_id?: str`, `length_unit?: str` | `{ overall_status: "PASS"\|"FAIL"\|"STALE"\|"NOT_AVAILABLE", passed: int, failed: int, stale: int, results: [...] }` | Проверить инженерные требования с расчётом запасов и подсказок |
| **34** | `get_scene_summary` | `length_unit?: "mm"\|"m"` | `{ summary_text: str, length_unit: str, parts: [...], joints: [...], requirements: [...] }` | Компактная текстовая и JSON-сводка всей сцены для ИИ-агента |
| **35** | `get_part_load_cases` | `part_id: str`, `select?: "peak_force"\|"peak_torque"\|num`, `length_unit?: str` | `{ part_id: str, time_s: num, joint_reactions: [...], inertial_loads: obj, equilibrium_residual: obj }` | Извлечь динамические реакции в шарнирах и инерционные нагрузки из симуляции |
| **36** | `run_fea_from_simulation` | `part_id: str`, `select?: str\|num`, `load_radius?: num`, `mesh_density?: str`, `element_order?: 1\|2`, `convergence_study?: bool` | `{ max_von_mises_mpa: num, safety_factor: num, max_displacement_mm: num, source: obj, diagnostics: obj }` | Квазистатический МКЭ (`TET10` по умолч.) по нагрузкам симуляции с опорой 3-2-1 |
| **37** | `check_gear_strength` | `part_id?: str`, `module?: num`, `teeth?: int`, `face_width?: num`, `torque?: num`, `power_kw?: num`, `speed_rpm?: num`, `material?: str`, `mating_teeth?: int` | `{ bending_stress_mpa: num, bending_safety_factor: num, contact_stress_mpa: num, contact_safety_factor: num }` | Аналитическая проверка прочности зубьев прямозубых шестерён (Льюис / Барт / Герц-AGMA / ISO 6336) |
| **38** | `analyze_mechanism` | `part_ids?: [str]`, `rank_tolerance?: num`, `length_unit?: str` | `{ dof_numeric: int, dof_grubler: int, redundant_constraints: int, redundant_joint_ids: [...], joints_at_limits: [...] }` | Анализ степеней свободы (Грюблер + SVD Якобиана), упоров `limits` и связности механизма |
| **39** | `check_interference` | `part_ids?: [str]`, `ignore_adjacent?: bool`, `pairs?: [[str, str]]`, `length_unit?: str` | `{ has_interference: bool, interfering_pairs_count: int, min_clearance: num, pairs: [...] }` | Попарная проверка геометрической интерференции и зазоров |
| **40** | `sweep_joint` | `joint_id: str`, `from: num`, `to: num`, `steps: int`, `ignore_adjacent?: bool`, `angle_unit?: str`, `length_unit?: str` | `{ status: "PASS"\|"FAIL", collision_detected: bool, safe_travel_range: obj, min_clearance: num, lockup_detected: bool }` | Немутирующая развёртка хода шарнира (включая замкнутые контуры) с детекцией коллизий и заклинивания |
| **41** | `apply_recipe` | `recipe: "flanged_bushing"\|"stepped_shaft"\|"gear_transmission"\|"coil_spring"`, `params?: obj`, `length_unit?: "mm"\|"m"` | `{ status: "recipe_applied", recipe: str, created_parts: [str], created_joints: [str], details: obj }` | Атомарно построить типовой узел/сборку из параметрического рецепта с проверкой `validate_mesh` |
| **42** | `bake_coupled_simulation` | `action?: "bake"\|"status"\|"cancel"`, `accuracy_level?: "standard"\|"high"\|"ultra"`, `part_ids?: [str]`, `duration_s?: num`, `dt_ms?: num`, `wait_timeout_ms?: int` | `{ status: str, job_id: str, simulation_id: str, frame_count: int, cfl_ratio_max: num, max_energy_drift_pct: num }` | Серверное запекание сопряжённой неявной динамики `HHT-α` (контакт, пластичность, разрушение) |
| **43** | `query_simulation_frame` | `simulation_id?: str`, `frame_index?: int`, `time_s?: num`, `part_id?: str`, `include_mesh_fields?: bool`, `include_fragment_meshes?: bool` | `{ simulation_id: str, frame_index: int, time_s: num, parts: [...], detached_fragments: [...], contact_forces: [...], energy_balance: obj }` | Получить кэшированный кадр сопряжённой симуляции ($\mathbf{x}(t)$, $\sigma_{vM}$, $\bar{\varepsilon}_p$, $D$, осколки, энергии) |
| **44** | `sculpt_stroke` | `part_id: str`, `brush?: str`, `radius?: num`, `strength?: num`, `invert?: bool`, `falloff?: str`, `symmetry_x/y/z?: bool`, `radial_count?: int`, `dyntopo_enabled?: bool`, `points?: [...]` | `{ part_id: str, feature_id: str, revision: int, triangles_count: int, vertices_count: int, dyntopo_enabled: bool }` | Нанести мазок кисти Z-Sculpt с симметрией XYZ/радиальной и адаптивной топологией Dyntopo |
| **45** | `subdivide_mesh` | `part_id: str`, `iterations?: int`, `smooth_factor?: num`, `length_unit?: "mm"\|"m"` | `{ part_id: str, feature_id: str, revision: int, iterations: int, smooth_factor: num, triangles_count: int, vertices_count: int }` | Выполнить глобальное 1-в-4 подразделение сетки с объёмосохраняющим сглаживанием Таубина |
| **46** | `manage_feature` | `part_id: str`, `feature_id: str`, `action: "delete"\|"suppress"\|"unsuppress"` | `{ status: str, part_id: str, feature_id: str, revision: int }` | Удалить или временно подавить/восстановить шаг в `FeatureTree` без пересборки детали |
| **47** | `update_part` | `part_id: str`, `name?: str`, `material?: str`, `is_fixed?: bool` | `{ status: "updated", part_id: str, revision: int }` | Сменить материал, имя или статическую фиксацию детали за 1 вызов |
| **48** | `clone_part` | `source_part_id: str`, `new_part_id?: str`, `name?: str`, `translation?: [3]`, `rotation_deg?: [3]`, `is_fixed?: bool`, `copy_requirements?: bool` | `{ part_id: str, source_part_id: str }` | Глубоко клонировать деталь (DAG, материал, опционально сдвиг/поворот и требования) |
| **49** | `manage_joint` | `joint_id: str`, `action: "delete"\|"modify"`, `params?: obj` | `{ status: str, joint_id: str }` | Удалить или транзакционно изменить параметры существующего шарнира |
| **50** | `reset_physics_state` | *(нет)* | `{ status: "physics_reset", time_s: 0.0 }` | Сбросить позы, скорости, время и телеметрию `PhysicsWorld` к $t=0$, сохранив детали и моторы |
| **51** | `clear_scene` | `clear_custom_materials?: bool`, `reset_units?: bool` | `{ status: "scene_cleared" }` | Полностью очистить детали, шарниры, кэш FEA/симуляций и требования для чистого старта |
| **52** | `extrude_sketch` | `part_id: str`, `profile: [[x,y], ...]`, `holes?: [...]`, `depth: num`, `plane?: "xy"\|"xz"\|"yz"`, `corner_fillet_radius?: num`, `centered?: bool` | `{ feature_id: str, faces: [...] }` | Выдавить замкнутый 2D-эскиз с отверстиями и скруглением углов профиля |
| **53** | `linear_pattern` | `part_id: str`, `feature_id?: str`, `direction: [3]`, `count: int`, `spacing: num`, `direction_2?: [3]`, `count_2?: int`, `spacing_2?: num` | `{ feature_id: str, instances: int }` | Повторить фичу или всю деталь линейным 1D/2D-массивом |
| **54** | `circular_pattern` | `part_id: str`, `feature_id?: str`, `axis_origin?: [3]`, `axis_direction?: [3]`, `count: int`, `total_angle_deg?: num`, `radius?: num`, `pcd_diameter?: num` | `{ feature_id: str, instances: int }` | Повторить фичу или деталь круговым массивом (например, болтовой круг PCD) |
| **55** | `mirror_part` | `part_id: str`, `plane?: "xy"\|"xz"\|"yz"\|obj`, `feature_id?: str`, `keep_original?: bool` | `{ feature_id: str }` | Зеркально отразить деталь или фичу относительно плоскости с сохранением внешней ориентации нормалей |
| **56** | `mate_parts` | `moving_part_id: str`, `target_part_id: str`, `moving_face: str\|obj`, `target_face: str\|obj`, `mate_type: "coincident"\|"concentric"`, `flush?: bool`, `offset?: num`, `axial_offset?: num` | `{ status: "mated", transform: obj }` | Сборочно состыковать детали по именованным граням (`coincident` или `concentric`) |
| **57** | `measure_distance` | `part_a: str`, `part_b: str`, `face_a?: str\|obj`, `face_b?: str\|obj`, `length_unit?: str` | `{ min_surface_distance: num, centroid_distance: num, normal_angle_deg: num, is_coaxial: bool }` | Измерить точное расстояние между поверхностями/гранями, угол нормалей и соосность |
| **58** | `fillet_edges` | `part_id: str`, `radius: num`, `face_a?: str\|obj`, `face_b?: str\|obj`, `segments?: int` | `{ feature_id: str, status: "filleted" }` | Скруглить рёбра детали (включая отбор между двумя именованными гранями) |
| **59** | `chamfer_edges` | `part_id: str`, `distance: num`, `face_a?: str\|obj`, `face_b?: str\|obj` | `{ feature_id: str, status: "chamfered" }` | Снять фаски с рёбер детали (опционально между гранями `face_a`/`face_b`) |
| **60** | `shell_part` | `part_id: str`, `wall_thickness: num`, `open_faces?: [...]` | `{ feature_id: str, status: "shelled" }` | Полое выхолащивание твердого тела с заданной толщиной стенки и удалением открытых граней |
| **61** | `export_step` | `part_id: str`, `filepath: str` | `{ file_path: str, format: "STEP_AP214" }` | Экспортировать аналитический B-Rep в промышленный формат ISO 10303-21 STEP (`mm`, `monstertruck`) |
| **62** | `export_3mf` | `filepath: str`, `part_id?: str`, `part_ids?: [str]` | `{ file_path: str, format: "3MF" }` | Экспортировать деталь или сборку в 3MF (`mm`) с именами деталей и цветами материалов |
| **63** | `export_glb` | `filepath: str`, `part_id?: str`, `part_ids?: [str]`, `glb_unit?: "m"\|"mm"` | `{ file_path: str, format: "GLB" }` | Экспортировать деталь или сборку в бинарный glTF 2.0 (GLB) с PBR-материалами |
| **64** | `raycast_surface` | `part_id: str`, `origin`/`direction` \| `rays` \| `closest_points` \| `screen_points`/`pixels` | `{ ray_hits: [...], closest_hits: [...], screen_hits: [...] }` | Запросить точные координаты и нормали поверхности по лучам, точкам или пикселям вьюпорта |
| **65** | `remesh_mesh` | `part_id: str`, `voxel_size?: num`, `smooth_iterations?: int`, `reproject_strength?: num` | `{ feature_id: str, triangles_count: int, vertices_count: int }` | Водонепроницаемый воксельный Surface-Nets ремешинг для слияния деталей и устранения sliver-ов |
| **66** | `define_datum` | `part_id: str`, `name: str`, `kind?: "plane"\|"axis"`, `method?: str`, ... | `{ status: "defined", ... }` | Создать именованную базовую плоскость (offset, 3 точки, по грани, под углом) или ось |
| **67** | `loft_profiles` | `part_id: str`, `sections: [...]`, `guide_curves?: [...]`, `interpolation?: str`, `wall_thickness?: num` | `{ feature_id: str }` | 3D-лофтинг по нескольким сечениям с направляющими, сплайном и выравниванием швов |
| **68** | `sweep_profile` | `part_id: str`, `path: obj`, `profile?`/`segments?`, `orientation?: str`, `twist_deg?: num`, `scale_end?: num` | `{ feature_id: str }` | Протянуть произвольный 2D-контур (+ отверстия) вдоль 3D-кривой (RMF/Frenet/`fixed_up`) |
| **69** | `modify_body_shape` | `part_id: str`, `action: "draft"\|"rib"\|"thicken"\|"split_body"`, ... | `{ feature_id: str }` | Литейный уклон граней (`draft`), ребро жесткости (`rib`), утолщение поверхности (`thicken`) или рассечение (`split_body`) |

> [!TIP]
> Полная документация для всех 69 инструментов представлена в [`docs/MCP_API_REFERENCE.md`](docs/MCP_API_REFERENCE.md) и может быть перегенерирована напрямую из схем сервера командой `cargo run --release -p mcp-cad-server -- --dump-api-docs`.

---

## 💬 Готовые промпты для ИИ-агентов

Скопируйте любой из этих промптов в диалог с Claude Desktop или Cursor:

### Сценарий 1: Проектирование и оптимизация кронштейна под нагрузку
> *"Спроектируй в MCP-CAD L-кронштейн из авиационного алюминия `aluminum_6061_t6` с помощью `extrude_sketch` (толщина стенки 12 мм, длина полок 80×60 мм, глубина 30 мм, внутреннее скругление `corner_fillet_radius: 4` мм) и двумя крепёжными отверстиями Ø10 мм через `linear_pattern`. Закрепи опорную грань и приложи силу 800 Н к полке. Запусти МКЭ `run_fea_analysis` (`TET10`): если коэффициент запаса прочности (FoS) ниже 2.0, замени материал на сталь через `update_part`. Покажи мультивид 2×2 тепловой карты напряжений и экспортируй деталь в `./output/bracket.step` и `./output/bracket.stl`."*

### Сценарий 2: Сборка механизма с кинематическим приводом
> *"Создай в MCP-CAD кривошипно-ползунный механизм: неподвижное основание из `steel_structural_aisi1020`, вращающийся кривошип длиной 100 мм из `aluminum_6061_t6` и соединительный шатун. Соедини кривошип с основанием шарниром Revolute по оси Z, подключи мотор с угловой скоростью 6.28 рад/с (1 об/с) и ограничением момента 50 Н·м. Добавь ползун на направляющей (Prismatic). Проверь подвижность (`analyze_mechanism`) и зазоры (`sweep_joint`), проведи симуляцию на 2.0 секунды (`gravity: [0, 0, -9.81]`) и предоставь телеметрию траекторий и пиковых сил в шарнирах."*

---

## 🏛️ Архитектура системы

```mermaid
graph TD
    subgraph Client Layer
        LLM[AI Agent: Claude Desktop / Cursor / Antigravity]
        STUDIO[Web Studio Thin Client: React 19 + Three.js + Express/Vite :3000]
    end

    subgraph Transport & Server Layer
        STDIO[Stdio Server: stdin/stdout JSON-RPC, stderr logs]
        SSE[Axum HTTP/SSE & Binary REST API :8080]
        DISPATCH[MCP Dispatcher, 69 Tools & Tool Profiles]
    end

    subgraph State & Concurrency
        STATE[SharedState: Arc &lt;RwLock&lt;EngineState&gt;&gt;]
    end

    subgraph Engineering Engines Pure Rust
        CORE[mcp-cad-core: DAG FeatureTree, Sketch, Patterns, Finishing, manifold-rust CSG, Z-Sculpt, STEP/3MF/GLB/STL]
        PHYSICS[mcp-cad-physics: f64 Index-2 DAE, Z-up Joints, Motors, Collisions, Mate/Clearance]
        FEA[mcp-cad-fea: TET10+fe_snap / TET4, Assembly FEA, Co-Rotated J2, Contact, Fracture, HHT-α]
        VIEWER[mcp-cad-viewer: WGPU Offscreen & CPU Rasterizer, Multiview 2x2, Clip Plane]
    end

    LLM <-->|JSON-RPC| STDIO
    LLM <-->|HTTP/SSE| SSE
    STUDIO <-->|REST / Binary Mesh / SSE| SSE
    STDIO --> DISPATCH
    SSE --> DISPATCH
    DISPATCH --> STATE
    STATE --> CORE
    STATE --> PHYSICS
    STATE --> FEA
    STATE --> VIEWER
```

- Подробный разбор многопоточности, МКЭ-решателя и графического конвейера читайте в [`docs/ARCHITECTURE.md`](docs/ARCHITECTURE.md) и [`PROJECT_CONTEXT.md`](PROJECT_CONTEXT.md).

---

## 🧪 Тестирование и верификация

В репозитории реализован набор юнит-, интеграционных, инвариантных и контрактных тестов:
- **Инварианты примитивов, эскизов, массивов, скруглений и CSG (`mcp-cad-core`)**: проверка водонепроницаемости (`validate_mesh`), внешней ориентации нормалей, характеристики Эйлера ($\chi = 2 - 2g$), отсутствия вырожденных углов (`Sliver Gate`), паритета `manifold-rust` (`ADR-0001`), скульптинга и экспорта `STEP`/`3MF`/`GLB`/`STL`.
- **Аналитическая верификация МКЭ (`mcp-cad-fea`)**: линейная упругость `TET10`/`TET4`, многотельный сборочный МКЭ (`tied_contacts`), а также нелинейный конвейер (`Co-Rotated J2`, контакт Герца, изгиб зуба шестерни vs ISO 6336-3, локальное разрушение и динамика `HHT-α`, [`docs/PHYSICS_FEA_ACCURACY.md`](docs/PHYSICS_FEA_ACCURACY.md)).
- **Верификация кинематики и динамики (`mcp-cad-physics`)**: `f64` DAE/KKT решатель в системе Z-up, волчок Эйлера, зубчатые передачи, замкнутые механизмы, коллизии с трением Кулона, `mate_parts` / `measure_distance` и передача реакций в МКЭ.
- **Контрактное и E2E тестирование MCP (`mcp-cad-server`)**: проверка всех **69 инструментов**, профилей `--tool-profile`, паритета `SKILL.md` / `AGENT_GUIDE.md` / `tools/list`, REST/SSE API для Web Studio и соответствия схеме MCP `2024-11-05`.
- **Тонкий веб-клиент (`Web Studio`, TypeScript)**: проверка типов (`tsc --noEmit`), сборки (`vite build`) и 12 клиентских/серверных сьютов в `npm test`.

> [!IMPORTANT]
> **Требуемая версия Rust и актуальный источник истины по тестам:**
> - Для сборки и тестирования используется **Rust `1.91`** (зафиксирован в [`rust-toolchain.toml`](rust-toolchain.toml) с компонентами `rustfmt`, `clippy`; зависимости в `Cargo.lock` требуют `rustc >= 1.89`).
> - Актуальный статус прогонов и счётчики тестов по каждому этапу фиксируются в [`TASKS.md`](TASKS.md) и [`PROJECT_CONTEXT.md`](PROJECT_CONTEXT.md).

Запуск всего набора тестов (требуется **Rust $\ge 1.91$**):
```bash
# Windows (PowerShell):
cargo test --workspace --no-fail-fast

# Linux / Headless CI (с программным драйвером Vulkan Lavapipe):
WGPU_BACKEND=vulkan LIBGL_ALWAYS_SOFTWARE=1 cargo test --workspace --no-fail-fast
```
Проверка линтером Clippy и тесты тонкого клиента Web Studio (12 сьютов из [`package.json`](package.json)):
```bash
cargo clippy --workspace --all-targets -- -D warnings
npm run lint
npm run build
npm test
```

---

## 📂 Структура репозитория

```
chordvibe-cad-mcp/
├── Cargo.toml                    # Корневой workspace-манифест
├── rust-toolchain.toml           # Фиксация тулчейна Rust 1.91 (rustfmt, clippy)
├── .github/workflows/ci.yml      # GitHub Actions CI (rust, clippy, web)
├── PRD.md                        # Документ требований к продукту
├── PROJECT_CONTEXT.md            # Единый источник правды по архитектуре и контрактам
├── TASKS.md                      # Актуальный бэклог и реестр задач
├── SKILL.md                      # Операционный скилл агента (69 инструментов)
├── README.md                     # Главная страница (данный файл)
├── server.ts                     # Express/Vite сервер-прокси Web Studio (:3000)
├── docs/
│   ├── AGENT_GUIDE.md            # Руководство для ИИ-агента (координаты, единицы, Z-Sculpt)
│   ├── ARCHITECTURE.md           # Глубокий архитектурный обзор
│   ├── MCP_API_REFERENCE.md      # Справочник API инструментов (--dump-api-docs)
│   ├── CLAUDE_DESKTOP_SETUP.md   # Руководство по подключению к Claude Desktop
│   ├── UNITS.md                  # Контракт единиц измерения [DECISION-UNITS-1]
│   └── adr/                      # Архитектурные решения (ADR-0001 manifold-rust, ADR-0002 TET10+fe_snap)
├── examples/
│   ├── bracket_design.json       # Пример проекта силового L-кронштейна
│   └── crank_mechanism.json      # Пример проекта кривошипно-шатунного механизма
├── src/
│   ├── App.tsx                   # Корневой UI Web Studio
│   ├── components/               # React-панели и Three.js вьюпорт (CadViewport3D.tsx)
│   ├── hooks/                    # Тонкие клиентские хуки синхронизации с Rust
│   ├── cad/                      # Тонкие адаптеры Rust API, палитры, орбита камеры и UI-тесты
│   └── server/                   # Хранилище live-sync и проверки безопасности server.ts
└── crates/
    ├── mcp-cad-core/             # Геометрическое ядро, DAG, sketch, pattern, finishing, manifold-rust CSG, Z-Sculpt, STEP/3MF/GLB/STL
    ├── mcp-cad-physics/          # Собственный f64 Index-2 DAE/KKT-решатель (Z-up), коллизии, шарниры и сборка
    ├── mcp-cad-fea/              # Линейный/сборочный и нелинейный МКЭ-солвер (TET10+fe_snap, TET4, J2, контакт, разрушение, HHT-α)
    ├── mcp-cad-viewer/           # WGPU/WGSL оффскрин-рендерер, CPU-растеризатор fallback, multiview_2x2, clip_plane
    └── mcp-cad-server/           # MCP JSON-RPC (69 инструментов, --tool-profile, --dump-api-docs), REST/SSE и Live Sync
```

---

## 📄 Лицензия

Проект распространяется под двойной лицензией **MIT** или **Apache-2.0** по вашему выбору.
