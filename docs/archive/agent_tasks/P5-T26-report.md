# Отчёт о выполнении задачи P5-T26

- **Задача**: `P5-T26 [S]` — Валидация пустых/пробельных `name` и `part_id` в `create_part` (`crates/mcp-cad-server/src/tools/cad.rs:335-390`) и документирование `part_id` в `docs/MCP_API_REFERENCE.md`
- **Дата**: 27.11.2026
- **Статус**: ✅ DONE

## 1. Описание проблемы

Выявлено при аудите `create_part` в `P5-T19`:
1. В `crates/mcp-cad-server/src/tools/mod.rs:26` в разделе `Common errors:` указано `INVALID_ARGUMENT (empty name)`, однако обработчик `cad::create_part` (`crates/mcp-cad-server/src/tools/cad.rs`) проверял только наличие строкового поля `name` и не отклонял пустую или состоящую только из пробелов строку (`name.trim().is_empty()`), а также пустой/пробельный или нестроковый пользовательский `part_id` (и алиас `id`).
2. В таблице входных параметров `create_part` в [`docs/MCP_API_REFERENCE.md`](../MCP_API_REFERENCE.md) (`### 1. create_part`) отсутствовал необязательный параметр `part_id`, а ограничение на зарезервированные идентификаторы `"ground"` / `"world"` было ошибочно указано в строке `name`.

## 2. Выполненные изменения

### `crates/mcp-cad-server/src/tools/cad.rs`
1. В `create_part` добавлена проверка `name = raw_name.trim()` с отклонением пустых и пробельных строк (`ServerError::InvalidArgument("Argument 'name' cannot be empty")` → `ErrorEnvelope` с `code == "INVALID_ARGUMENT"`, `param == "name"`).
2. Для опционального `part_id` (и алиаса `id`) при передаче ненулевого (`!is_null()`) значения добавлена строгая проверка строкового типа и непустоты после `.trim()` (`ServerError::InvalidArgument("Argument 'part_id' cannot be empty")` / `"Argument 'part_id' must be a non-empty string"` → `ErrorEnvelope` с `code == "INVALID_ARGUMENT"`, `param == "part_id"`). При этом проверка зарезервированных ID `"ground"` / `"world"` и дубликатов `PART_ALREADY_EXISTS` также работает по обрезанному `part_id` (отклоняя, например, `"  ground  "`), а при отсутствии `part_id` или `part_id: null` сохранена автогенерация `part-<uuid>`.
3. Добавлен unit-тест `tools::cad::tests::test_p5_t26_create_part_rejects_empty_whitespace_name_and_part_id`.

### `crates/mcp-cad-server/src/tools/mod.rs`
- Обновлены верхнеуровневое описание `description` и описания свойств `name` и `part_id` в `input_schema` инструмента `create_part` с явным указанием отклонения пустых/пробельных `name`/`part_id` и зарезервированных `'ground'`/`'world'`.

### `docs/MCP_API_REFERENCE.md`
- В раздел `### 1. create_part` (`#### Входные параметры`) добавлена строка `part_id` (`string`, необязательный, с описанием алиаса `id`, автогенерации `part-<uuid>`, отклонения пустых/пробельных/нестроковых значений и зарезервированных `"ground"`/`"world"` с `INVALID_ARGUMENT`, а также `PART_ALREADY_EXISTS` для дубликатов).
- Уточнена строка `name` (отклонение пустых/пробельных строк с `INVALID_ARGUMENT`) и актуализированы примеры запроса и ответа (`part_id`, `is_fixed`, `revision`, `length_unit`, `units`).

### Тесты
- `crates/mcp-cad-server/tests/mcp_contract_tests.rs`:
  - Добавлен JSON-RPC контрактный тест `test_mcp_p5_t26_create_part_empty_name_part_id_and_docs_contract`, проверяющий отклонение пустых/пробельных `name`, пустых/пробельных/нестроковых/пробельно-зарезервированных `part_id`/`id`, неизменность сцены (`list_parts.parts_count == 0`), успешное создание детали с обрезкой пробелов и с автогенерацией `part_id`, а также наличие всех свойств `create_part` из `tools/list` (включая `part_id`) в таблице `docs/MCP_API_REFERENCE.md`.
- `src/cad/cad_engine.test.ts`:
  - Добавлен автоматический тест паритета схемы и документации `verifies P5-T26: docs/MCP_API_REFERENCE.md §1 create_part matches all Rust mod.rs schema properties including part_id and non-empty validation`.

## 3. Верификация

- `cargo test -p mcp-cad-server --lib --no-fail-fast`: **80/80 PASS** (`0 failed`, включая `tools::cad::tests::test_p5_t26_create_part_rejects_empty_whitespace_name_and_part_id`).
- `cargo test -p mcp-cad-server --test mcp_contract_tests --no-fail-fast`: **64/64 PASS** (`0 failed`, включая `test_mcp_p5_t26_create_part_empty_name_part_id_and_docs_contract`).
- `cargo clippy -p mcp-cad-server --all-targets --no-deps`: **0 предупреждений/ошибок** в `cad.rs`, `mod.rs` и `mcp_contract_tests.rs` (`1` предсуществующее `clippy::type_complexity` в `coupled_sim.rs:1312` уже заведено как `P5-T61`).
- `npx --yes tsx --test --test-name-pattern="P5-T25|P5-T26|P5-T27|P5-T32|P5-T34|P5-T39|P5-T40" src/cad/cad_engine.test.ts`: **7/7 PASS** (`0 failed`).
- `npm run lint` (`tsc --noEmit`) & `npm run build` (`vite build`): **PASS** (`0` ошибок).

## 4. Обнаруженные сопутствующие задачи (добавлены в `TASKS.md`)

1. **`P5-T64 [S]`**: Строгая ранняя валидация пустых/пробельных и невалидных по типу параметров (`filepath`/`file_path`, `name`, `part_id`/`id`, `material`, `is_fixed`) до файлового I/O в Rust `cad::import_stl` (`crates/mcp-cad-server/src/tools/cad.rs:2335-2395`) и строгая проверка булева типа `is_fixed` в `cad::create_part` (`cad.rs:391`).
