# Отчёт по задаче P5-T64: Ранняя строгая валидация параметров в Rust `import_stl` и `is_fixed` в `create_part`

**Статус:** ✅ ВЫПОЛНЕНО  
**Дата:** 02.12.2026  
**Компоненты:** `crates/mcp-cad-server/src/tools/cad.rs`, `crates/mcp-cad-server/src/tools/mod.rs`, `crates/mcp-cad-server/tests/mcp_contract_tests.rs`, `docs/MCP_API_REFERENCE.md`

---

## 1. Контекст и постановка проблемы

При аудите `cad::create_part` и `cad::import_stl` в задаче `P5-T26` были выявлены два дефекта:
1. В Rust `cad::import_stl` (`crates/mcp-cad-server/src/tools/cad.rs`):
   - Не отклонялись пустые/пробельные строки `filepath`/`file_path`, `name` и `part_id`/`id`, а также пустой/пробельный `material`.
   - Нестроковые ненулевые значения (`part_id`, `id`, `name`, `material`) и небулевое ненулевое `is_fixed` молча подменялись значениями по умолчанию; кроме того, при `filepath: null` в комбинации с валидным `file_path` цепочка `.or_else()` не переходила к `file_path`, а затенённый невалидный алиас мог быть пропущен.
   - Проверки `part_id` (зарезервированные `"ground"`/`"world"` и дубликат `PART_ALREADY_EXISTS`) и `is_fixed` выполнялись **после** `import_stl_file(path)` вместо раннего отказа до файлового I/O.
2. В Rust `cad::create_part`:
   - Небулевое ненулевое значение `is_fixed` (например, `"true"` или `1`) молча приводилось к `false` вместо возврата `ServerError::InvalidArgument`.

---

## 2. Выполненные изменения

1. **Общие строгие хелперы и ранняя валидация в `crates/mcp-cad-server/src/tools/cad.rs`**:
   - Добавлены `parse_opt_bool_strict` (отклоняющий небулевы ненулевые значения с `INVALID_ARGUMENT`, `param = "<field>"` при сохранении `Ok(None)` для опущенных и `Value::Null`) и `resolve_optional_part_id` (строго валидирующий оба алиаса `part_id` и `id` против нестроковых, пустых/пробельных значений и зарезервированных идентификаторов `"ground"`/`"world"` без молчаливого обхода затенённого алиаса).
   - В `cad::create_part` подключены `resolve_optional_part_id` и `parse_opt_bool_strict(args, "is_fixed")`.
   - В `cad::import_stl` вся валидация параметров (`filepath`/`file_path`, `name`, `material` с проверкой в `state.materials`, `part_id`/`id` с проверкой зарезервированности и дубликата `PART_ALREADY_EXISTS`, `is_fixed`, `length_unit`) перенесена **до** `resolve_workspace_path` и `mcp_cad_core::import_stl_file(path)`, с обрезкой пробелов и поддержкой `Value::Null` для опциональных полей и фолбэком `filepath: null` → `file_path`.

2. **Схема и документация (`crates/mcp-cad-server/src/tools/mod.rs`, `docs/MCP_API_REFERENCE.md`)**:
   - Обновлены описания `create_part` (`is_fixed`) и `import_stl` (`description` и свойства `filepath`, `file_path`, `part_id`, `name`, `material`, `is_fixed`) в `mod.rs` и разделах §1, §18 `docs/MCP_API_REFERENCE.md`.

3. **Тесты (`cad.rs`, `mcp_contract_tests.rs`)**:
   - Добавлен unit-тест `tools::cad::tests::test_p5_t64_import_stl_early_strict_validation_and_create_part_is_fixed`.
   - Добавлен JSON-RPC контрактный тест `test_mcp_p5_t64_import_stl_early_validation_and_create_part_is_fixed_contract`, подтверждающий возврат `ErrorEnvelope` (`INVALID_ARGUMENT`, `PART_ALREADY_EXISTS`, `UNKNOWN_MATERIAL`) **до** файлового I/O на несуществующем пути STL.

---

## 3. Верификация

- `cargo test -p mcp-cad-server --lib --no-fail-fast`: **95/95 PASS** (`0 failed`).
- `cargo test -p mcp-cad-server --test mcp_contract_tests --no-fail-fast`: **69/69 PASS** (`0 failed`).
- `cargo clippy -p mcp-cad-server --all-targets --no-deps`: **0** предупреждений в изменённом коде (сохраняются только 3 предсуществующих предупреждения скульптинга `P5-T107` и `P5-T109`).
- Целевая проверка документации `npx --yes tsx --test --test-name-pattern="P5-T25|P5-T40|P5-T52" src/cad/cad_engine.test.ts`: **3/3 PASS**.

---

## 4. Обнаруженные сопутствующие задачи (добавлены в `TASKS.md`)

1. **`P5-T111 [S]`**: В `cad::export_stl` (`crates/mcp-cad-server/src/tools/cad.rs:2991-3140`) `resolve_workspace_path` вызывается только после `part.tessellate(&settings)`, `filepath: null` блокирует `file_path`, а опциональные `binary`, `quality`, `chord_tolerance`, `angular_tolerance_deg`, `max_edge_length` молча игнорируют невалидные ненулевые JSON-типы; также в репозитории остаётся неподключённый устаревший файл `crates/mcp-cad-server/src/tools/export.rs`.
