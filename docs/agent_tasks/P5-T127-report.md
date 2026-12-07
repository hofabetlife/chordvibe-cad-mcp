# Отчёт о выполнении задачи P5-T127: Строгая валидация JSON-типов и непустых строк в Rust `tessellate_part`

**Статус:** ✅ ВЫПОЛНЕНО  
**Дата:** 07.12.2026  
**Компоненты:** `crates/mcp-cad-server/src/tools/cad.rs`, `crates/mcp-cad-server/tests/mcp_contract_tests.rs`, `docs/MCP_API_REFERENCE.md`

---

## 1. Контекст и постановка проблемы

В рамках `P5-T111` обработчик `export_stl` был переведён на строгий разбор аргументов, однако соседний инструмент `tessellate_part` ([`crates/mcp-cad-server/src/tools/cad.rs`](../../crates/mcp-cad-server/src/tools/cad.rs)) по-прежнему читал аргументы через мягкое `.and_then(|v| v.as_str())` / `.and_then(|v| v.as_f64())`:

- невалидные по типу ненулевые значения (`quality: 123`, `chord_tolerance: "0.1"`, `angular_tolerance_deg: true`, `max_edge_length: []`) молча игнорировались, и деталь перетесселировалась с пресетом по умолчанию `medium` вместо ошибки;
- нестроковый `part_id` (`123`) диагностировался как «Missing required argument», а пустой/пробельный `part_id` уходил в поиск детали и возвращал `PART_NOT_FOUND` вместо `INVALID_ARGUMENT`;
- пустой/пробельный `quality` не отклонялся на входе;
- при ошибке `part.tessellate(&settings)` сетка, кэш тесселяции и `revision` не откатывались (в отличие от `export_stl`).

---

## 2. Выполненные изменения

1. **`tessellate_part`** переведён на общие строгие хелперы:
   - `part_id` — `parse_opt_str_strict` + обрезка пробелов и отказ для пустой строки (`INVALID_ARGUMENT`, `param: "part_id"`); отсутствие/`null` → `Missing required argument 'part_id'`;
   - `quality` — `parse_opt_str_strict` + отказ для пустой/пробельной строки; допустимые значения по-прежнему проверяет `resolve_tessellation_settings` (неизвестный пресет → `INVALID_ARGUMENT`, `param: "quality"`);
   - `chord_tolerance`, `angular_tolerance_deg`, `max_edge_length` — `parse_opt_f64_strict` (конечное число; положительность — в `resolve_tessellation_settings`).
   - Явный `null` у опциональных параметров равнозначен их отсутствию (поведение по умолчанию сохранено).
2. **Откат при ошибке тесселяции**: при `Err` из `part.tessellate(&settings)` восстанавливаются `mesh`, `cached_mesh`, `cached_settings` и `revision` (паритет с `export_stl`).
3. **Документация**: раздел `tessellate_part` в [`docs/MCP_API_REFERENCE.md`](../MCP_API_REFERENCE.md) — исправлены единицы (`chord_tolerance`/`max_edge_length` в активных `length_unit`, а не «в метрах»), добавлен параметр `length_unit`, блок «Валидация (P5-T127)» и актуальный пример ответа (`quality_applied`, `revision`, `volume`, `units`).
4. **Тесты**:
   - `tools::cad::tests::test_p5_t127_tessellate_part_strict_validation_before_tessellation` — 24 невалидных набора аргументов (типы, пустые строки, неизвестный пресет, нулевые/отрицательные допуски) отклоняются с `INVALID_ARGUMENT` и ожидаемым `param` без изменения `revision`, числа треугольников и `cached_settings`; неизвестный `part_id` → `PART_NOT_FOUND`; валидные вызовы (обрезка `part_id`/`quality`, явные `null`, пользовательские допуски) проходят, `revision` не меняется.
   - `test_mcp_p5_t127_tessellate_part_strict_validation_contract` (`tests/mcp_contract_tests.rs`) — те же проверки через JSON-RPC (`isError`, структурированный `ErrorEnvelope` с `param`, неизменность `triangles_count`/`revision` по `list_parts`).

---

## 3. Новые проблемы

- **`P5-T138`**: в `capture_viewport` / `open_preview_window` (`crates/mcp-cad-server/src/tools/render.rs`) опциональный `part_id` читается мягко — нестроковые значения молча приводят к рендеру/открытию всей сцены; `camera_preset` (`parse_camera_preset`, `fea.rs`) и `debug_mode` молча откатываются к значениям по умолчанию для нестроковых и неизвестных значений.

---

## 4. Верификация

См. итоговые цифры в заголовке [`TASKS.md`](../../TASKS.md) и в `CHANGELOG.md`:

- `cargo test -p mcp-cad-server --lib`: **108/108 PASS**;
- `cargo test -p mcp-cad-server --test mcp_contract_tests`: **79/79 PASS**;
- `cargo clippy --workspace --all-targets -- -D warnings`: **0** предупреждений, exit code `0`;
- `npm test` (все **17** TS-сьютов, включая проверку ссылок `TASKS.md`; TS-код не менялся): **224/224 PASS**.
