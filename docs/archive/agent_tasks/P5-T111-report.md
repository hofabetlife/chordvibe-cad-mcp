# Отчёт о выполнении задачи P5-T111: Ранняя строгая валидация параметров и пути в Rust `export_stl` (`cad.rs`) и очистка неиспользуемого `tools/export.rs`

**Статус:** ✅ ВЫПОЛНЕНО  
**Дата:** 06.12.2026  
**Компоненты:** `crates/mcp-cad-server/src/tools/cad.rs`, `crates/mcp-cad-server/src/tools/mod.rs`, `crates/mcp-cad-server/tests/mcp_contract_tests.rs`, `docs/MCP_API_REFERENCE.md`, `docs/MIGRATION_TS_TO_RUST.md` (удалён `crates/mcp-cad-server/src/tools/export.rs`)

---

## 1. Контекст и постановка проблемы

При аудите родственного STL-обработчика `cad::export_stl` (`crates/mcp-cad-server/src/tools/cad.rs`) в ходе `P5-T64` были выявлены три дефекта:
1. Проверка безопасности пути `resolve_workspace_path` вызывалась только **после** дорогостоящей операции `part.tessellate(&settings)`; при `filepath: null` в комбинации с валидным `file_path` цепочка `.or_else()` отклоняла запрос как отсутствующий путь, а затенённый пустой/нестроковый `file_path` не проверялся.
2. Опциональные параметры `binary`, `quality`, `chord_tolerance`, `angular_tolerance_deg` и `max_edge_length` (а также `part_id`) использовали мягкое приведение `.and_then(...)`, молча игнорируя невалидные ненулевые JSON-типы (например, `binary: "false"`, `chord_tolerance: "0.1"`) или пустые строки.
3. В `crates/mcp-cad-server/src/tools/` сохранялся неподключённый устаревший файл `export.rs` без `mod export;` в `tools/mod.rs`.

---

## 2. Выполненные изменения

1. **Ранняя строгая валидация и проверка sandbox до тесселяции в `crates/mcp-cad-server/src/tools/cad.rs`**:
   - В `export_stl` подключены строгие парсеры `parse_opt_str_strict`, `parse_opt_bool_strict` и `parse_opt_f64_strict`:
     - `part_id`: обязательная непустая строка (с обрезкой пробелов, нестроковые/пустые значения отклоняются с `INVALID_ARGUMENT`, `param = "part_id"`).
     - `filepath` / `file_path`: перебор обоих алиасов с проверкой всех переданных ненулевых значений (поддержка `filepath: null` → `file_path`, отказ затенённого пустого/нестрокового `file_path`).
     - `binary`: строгий булев тип (`parse_opt_bool_strict`, дефолт `true`).
     - `quality`: строгий строковый тип с отклонением пустых/пробельных строк (дефолт `"fine"`).
     - `chord_tolerance`, `angular_tolerance_deg`, `max_edge_length`: строгий конечный `f64` (`parse_opt_f64_strict`) с проверкой `> 0.0` в `resolve_tessellation_settings`.
   - В `resolve_tessellation_settings` имена параметров `'chord_tolerance'`, `'angular_tolerance_deg'`, `'max_edge_length'` и `'quality'` заключены в одинарные кавычки, чтобы `ErrorBody.param` точно атрибутировал некорректный параметр.
   - Вызов `crate::path_safety::resolve_workspace_path(filepath, filepath_param)?` перенесён **до** `state.parts.get_mut(part_id)` и `part.tessellate(&settings)` (сохраняя нетронутыми `part.mesh`, `part.cached_settings` и `part.revision` при ошибках валидации или выходе за пределы рабочей директории, без регрессии `P2-T24`).

2. **Удаление мёртвого модуля и синхронизация схемы/документации**:
   - Удалён неиспользуемый файл `crates/mcp-cad-server/src/tools/export.rs`.
   - В `crates/mcp-cad-server/src/tools/mod.rs` (`export_stl`) и `docs/MCP_API_REFERENCE.md` (§19 `export_stl`) добавлены и задокументированы поддерживаемые параметры `file_path`, `angular_tolerance_deg`, `max_edge_length` и типичные причины `INVALID_ARGUMENT`.
   - В `docs/MIGRATION_TS_TO_RUST.md` (строка `export_stl`) актуализирована запись с удалением устаревшего примечания про `tools/export.rs`.

3. **Unit- и JSON-RPC контрактные тесты (`cad.rs`, `mcp_contract_tests.rs`)**:
   - В `crates/mcp-cad-server/src/tools/cad.rs` добавлен unit-тест `test_p5_t111_export_stl_early_strict_validation_and_sandbox_before_tessellation`, проверяющий отказ с `INVALID_ARGUMENT` и ожидаемым `param` до тесселяции (неизменность `part.mesh().triangle_count()`, `part.cached_settings` и `part.revision`), работу `filepath: null` + `file_path`, ASCII-экспорт с пользовательскими допусками и сохранение `PASS`/`stale == 0` по `P2-T24`.
   - В `crates/mcp-cad-server/tests/mcp_contract_tests.rs` добавлен сквозной JSON-RPC тест `test_mcp_p5_t111_export_stl_early_strict_validation_and_sandbox_contract`.

---

## 3. Выявленные сопутствующие проблемы (заведены в `TASKS.md`)

- **`P5-T127 [S]`**: В родственном обработчике `cad::tessellate_part` (`crates/mcp-cad-server/src/tools/cad.rs:3196-3230`) сохраняется мягкий разбор `.and_then(|v| v.as_str())` / `.and_then(|v| v.as_f64())` для `part_id`, `quality`, `chord_tolerance`, `angular_tolerance_deg` и `max_edge_length`.

---

## 4. Верификация

- `cargo test -p mcp-cad-server --lib --no-fail-fast`: **103/103 PASS** (`0 failed`).
- `cargo test -p mcp-cad-server --test mcp_contract_tests --no-fail-fast`: **75/75 PASS** (`0 failed`).
- `cargo clippy --workspace --all-targets -- -D warnings`: **0** предупреждений и **0** ошибок во всём workspace (exit code `0`).
- `npx --yes tsx --test --test-name-pattern="verifies P5-T52|verifies P5-T83|verifies P5-T39" src/cad/cad_engine.test.ts`: **3/3 PASS** (`0 failed`, включая проверку ссылок после обновления `TASKS.md`, `CHANGELOG.md`, `docs/MCP_API_REFERENCE.md`, `docs/MIGRATION_TS_TO_RUST.md` и создания отчёта).
