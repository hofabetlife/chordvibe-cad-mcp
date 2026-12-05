# Отчёт по задаче P5-T39: Актуализация таблицы параметров `### 42. bake_coupled_simulation` и `### 43. query_simulation_frame` в `docs/MCP_API_REFERENCE.md` + контрактный тест

**Статус:** ✅ Выполнено  
**Дата:** 26.11.2026  

---

## 1. Описание проблемы
При аудите [`docs/MCP_API_REFERENCE.md`](../../docs/MCP_API_REFERENCE.md) в `P5-T32` было выявлено, что таблица входных параметров раздела `### 42. bake_coupled_simulation` отставала от актуальной JSON-схемы в `crates/mcp-cad-server/src/tools/mod.rs` (29 свойств) и реализации в `crates/mcp-cad-server/src/tools/coupled_sim.rs`:
1. Ряд параметров (`dt_ms`/`dt_min_ms`/`dt_max_ms`, `output_fps`/`max_frames`, `enable_plasticity`/`enable_fracture`/`enable_contact`/`corotated`/`contact_friction`, `fixed_faces`/`loads`/`initial_velocities`/`gravity`/`force_curve`) были сведены в общие строки через запятую без индивидуальных типов, диапазонов, значений по умолчанию и единиц измерения.
2. Поведение `async_mode` и `wait_timeout_ms` (ограниченное ожидание до `30000` мс по умолчанию / `120000` мс максимум с возвратом `status: "running"`, `job_id`, `progress_pct`, `frames_cached`, `estimated_remaining_ms` и `next_step`) и состав выходных полей требовали точной детализации и синхронизации с `coupled_sim.rs`.
3. Отсутствовал автоматический контрактный тест в `src/cad/cad_engine.test.ts`, проверяющий 1:1 соответствие всех параметров `bake_coupled_simulation` (29 свойств) и `query_simulation_frame` (7 свойств) между `mod.rs` и `docs/MCP_API_REFERENCE.md`.

> **Примечание о выборе задачи в среде выполнения:** задачи `P5-T21`–`P5-T26` и `P5-T38` затрагивают Rust-крейты (`mcp-cad-fea`, `mcp-cad-server`) и требуют компиляции/проверки через `cargo test`, тогда как в данном веб-контейнере отсутствует Rust-тулчейн (`cargo`/`rustc`). `P5-T39` — первая открытая задача в `TASKS.md` (зависимости `P5-T6`, `P5-T32` выполнены), которую можно полностью выполнить и верифицировать в текущем окружении.

---

## 2. Реализованное решение и верификация
1. **[`docs/MCP_API_REFERENCE.md`](../../docs/MCP_API_REFERENCE.md)** (`### 42. bake_coupled_simulation` и `### 43. query_simulation_frame`):
   - Развёрнута таблица `#### Входные параметры` раздела `### 42. bake_coupled_simulation`: каждое из **29** свойств `input_schema` в `crates/mcp-cad-server/src/tools/mod.rs:1813-1939` выделено в отдельную строку таблицы с точным типом, единицами измерения, диапазонами и значениями по умолчанию (сверенными по `coupled_sim.rs` и `HhtOptions::default()` в `crates/mcp-cad-fea/src/dynamics.rs`), включая `wait_timeout_ms`, `wait_for_new_frame`, `output_fps`, `max_frames`, `mesh_density`, `enable_plasticity`, `enable_fracture`, `enable_contact`, `corotated`, `contact_friction`, `length_unit` и актуальную семантику `async_mode` (`true` / `false` / опущено → ожидание до `wait_timeout_ms`, по умолчанию `30000` мс, максимум `120000` мс).
   - Добавлен подраздел `#### Выходные поля` для `bake_coupled_simulation` (ответы `completed`/`cancelled`, `running`, `action: "status"`, `action: "cancel"`).
   - Уточнены описания, значения по умолчанию и единицы всех **7** входных параметров раздела `### 43. query_simulation_frame` (`simulation_id`, `frame_index`, `time_s`, `part_id`, `include_mesh_fields`, `include_fragment_meshes`, `length_unit`).
2. **[`src/cad/cad_engine.test.ts`](../../src/cad/cad_engine.test.ts)**:
   - Добавлен автоматический контрактный тест `verifies P5-T39: docs/MCP_API_REFERENCE.md §42 bake_coupled_simulation and §43 query_simulation_frame match all Rust mod.rs schema properties and wait_timeout_ms/async_mode contract`, который:
     - парсит `input_schema.properties` напрямую из `crates/mcp-cad-server/src/tools/mod.rs` для `bake_coupled_simulation` (`29` свойств) и `query_simulation_frame` (`7` свойств);
     - разбирает GFM-таблицы параметров разделов `### 42` и `### 43` с проверкой корректности экранирования `\|` (строго 4 колонки) и ровно 1 выделенного параметра в каждой строке (1:1 паритет без пропусков и дублей);
     - проверяет документирование `wait_timeout_ms` (`30000` / `120000` ms), `async_mode` (`true` / `false` / ограниченное ожидание с возвратом `running`, `job_id`, `progress_pct`, `frames_cached`, `estimated_remaining_ms`), `contact_friction` (`0.2`), `max_frames` (`1..5000`, `300`/`600`/`1200`), `output_fps` (`Hz`/`1/s`) и `length_unit` (`"mm"`/`"m"`);
     - валидирует JSON-примеры запросов в обоих разделах против допустимых ключей Rust-схемы.

---

## 3. Выявленные сопутствующие проблемы (добавлены в `TASKS.md`)
- **`P5-T51 [S]`**: При сверке параметров `coupled_sim.rs` выявлены тихие пропуски валидации и несогласованность в Rust-обработчиках `bake_coupled_simulation` и `query_simulation_frame`:
  1. Отрицательный `frame_index` (например, `-1`) в `query_simulation_frame` (`crates/mcp-cad-server/src/tools/coupled_sim.rs:2576`) не проходит `as_u64()` и молча возвращает последний кадр вместо ошибки `FRAME_OUT_OF_RANGE` / `INVALID_ARGUMENT`.
  2. Отрицательные или нечисловые `contact_friction` (`coupled_sim.rs:1543-1547`), отрицательные/нецелые `max_frames` (`coupled_sim.rs:1165`) и нечисловые `dt_ms`/`dt_min_ms`/`dt_max_ms`/`output_fps`/`hht_alpha`/`wait_timeout_ms` (`coupled_sim.rs:1117-1172, 1233-1236, 2814-2818`) молча заменяются дефолтами вместо `ServerError::InvalidArgument`.
  3. Док-комментарий `CoupledAccuracyLevel::Ultra` (`coupled_sim.rs:54`) указывает `MeshDensity::Medium`, тогда как `mesh_preset()` (`coupled_sim.rs:85`) возвращает `MeshDensity::Coarse`.
  4. Поля `fixed_faces[].tolerance` и `loads[].tolerance` (`coupled_sim.rs:1299-1302, 1332-1335`) не масштабируются по `length_unit` (`let _ = unit;` на строке `1381`) и не документированы в схеме `mod.rs`.

---

## 4. Затронутые и проверенные файлы
- `docs/MCP_API_REFERENCE.md`
- `src/cad/cad_engine.test.ts`
- `TASKS.md`
- `PROJECT_CONTEXT.md`
- `docs/PROGRESS.md`
- `CHANGELOG.md`
- `docs/agent_tasks/P5-T39-report.md`

---

## 5. Результаты проверок и тестов
1. **Целевые тесты (`npx --yes tsx --test --test-name-pattern="P5-T39|P5-T32|P5-T34|P5-T27|P5-T37" src/cad/cad_engine.test.ts`)**:
   - **5/5 PASS** (`0 failed`).
2. **Полный прогон всех 11 TypeScript-сьютов (`cad_engine`, `analyze_mechanism`, `destruction_engine`, `ortho_views`, `field_colormaps`, `coupled_sim_stream`, `helix_primitive`, `live_sync_adapter`, `press_simulation`, `rust_scene_sync`, `live_sync_store`)**:
   - **119/120 PASS** (`1` предсуществующее падение в `verifies P5-T35`, заведено в `TASKS.md` как `P5-T47`).
3. **`npm run lint` (`tsc --noEmit`) & `npm run build` (`vite build`)**:
   - **PASS** (`0` ошибок).
4. **Примечание по окружению**: `cargo` и `.git` в текущем контейнере отсутствуют (Rust-код в задаче `P5-T39` не изменялся; git-коммит невозможен без каталога `.git`).
