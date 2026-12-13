# Отчёт о выполнении задачи P5-T124: Строгая валидация JSON-типов и диапазонов параметров в Rust `sculpt_stroke` и `subdivide_mesh`

**Статус:** ✅ ВЫПОЛНЕНО  
**Дата:** 07.12.2026  
**Компоненты:** `crates/mcp-cad-server/src/tools/cad.rs`, `crates/mcp-cad-server/src/tools/mod.rs`, `crates/mcp-cad-server/tests/mcp_contract_tests.rs`, `docs/MCP_API_REFERENCE.md`

---

## 1. Контекст и постановка проблемы

При аудите инструментов скульптинга в ходе `P5-T105` выявлено, что обработчики `sculpt_stroke` и `subdivide_mesh` (`crates/mcp-cad-server/src/tools/cad.rs`) разбирали аргументы мягким приведением `.and_then(|v| v.as_f64()/as_u64()/as_bool()/as_str()).unwrap_or(default)`:
- невалидные по типу значения (`strength: "high"`, `invert: "true"`, `iterations: 1.5` или `"2"`, `brush: 7`) молча заменялись значениями по умолчанию;
- `iterations` вне `1..=3` и `radial_count` вне `1..=32` молча зажимались `.clamp(...)`;
- в `parse_sculpt_points` нечисловые компоненты `normal`/`delta` подменялись `0.0`/`1.0`, неверная длина массива или нечисловой `delta` игнорировались, а `points`, не являющийся массивом, трактовался как отсутствующий;
- `part_id` не проверялся на пустую строку, `radius: null` отклонялся как «не число», а при наличии `radius` невалидный `radius_mm` не проверялся.

Корневая причина — отсутствие в этих двух (добавленных позже прочих) обработчиках общих строгих парсеров, уже применяемых в `export_stl`, `add_feature_primitive`, `define_material` и др.

---

## 2. Выполненные изменения

1. **`crates/mcp-cad-server/src/tools/cad.rs`**:
   - Новый хелпер `require_nonempty_part_id` (обязательный непустой `part_id` с обрезкой пробелов) для обоих инструментов.
   - `sculpt_stroke`: все опциональные параметры переведены на `parse_opt_f64_strict` / `parse_opt_u64_strict` / `parse_opt_bool_strict` / `parse_opt_str_strict` (явный `null` = значение по умолчанию). Проверяются оба алиаса `radius`/`radius_mm` и `dyntopo_constant_detail`/`dyntopo_constant_mm` (приоритет первого сохранён); `radial_count` вне `1..=32` отклоняется вместо зажима; `dyntopo_split_factor` / `dyntopo_collapse_factor` должны быть конечными `> 0` (внутреннее ограничение в `mcp-cad-core::sculpt` сохранено).
   - `subdivide_mesh`: `iterations` — строгое целое в `1..=3` (без `.clamp`), `smooth_factor` — строгое конечное число в `[0.0, 1.0]`.
   - `parse_sculpt_points`: `points` должен быть массивом объектов; новый хелпер `parse_sculpt_point_vec3` требует для `position` (обязательно), `normal` и `delta` (опционально) массив ровно из 3 конечных чисел. Хорошо типизированная нулевая нормаль по-прежнему заменяется на `+Z`.
   - Сообщения об ошибках начинаются с имени параметра в кавычках (`Invalid 'brush': ...`, `Invalid 'points': points[0].normal ...`), чтобы `ErrorBody.param` атрибутировал аргумент (`brush`, `falloff`, `dyntopo_mode`, `points`).
   - Все проверки выполняются до поиска детали и изменения `FeatureTree`, поэтому отклонённые вызовы не меняют DAG и `revision`.
2. **`crates/mcp-cad-server/src/tools/mod.rs`**: в JSON-схемах `tools/list` добавлены `minimum`/`maximum` для `radial_count` (`1..32`) и `iterations` (`1..3`), обновлены описания «Common errors».
3. **`docs/MCP_API_REFERENCE.md`** (§44, §45): удалено упоминание зажима `radial_count`, задокументированы диапазоны, приоритет алиасов и блоки «Строгая валидация (`P5-T124`)».
4. **Тесты**:
   - `cad.rs`: `test_p5_t124_sculpt_stroke_and_subdivide_mesh_strict_validation` (`verifies P5-T124`) — 12 невалидных вариантов `subdivide_mesh` и 40 вариантов `sculpt_stroke` отклоняются с `INVALID_ARGUMENT` и ожидаемым `param`; DAG и `revision` не меняются; граничные `iterations: 3`, `radial_count: 32` и явные `null` принимаются с дефолтами.
   - `mcp_contract_tests.rs`: `test_mcp_p5_t124_sculpt_stroke_and_subdivide_mesh_strict_validation_contract` — схема `tools/list`, 24 невалидных JSON-RPC вызова (`ErrorEnvelope.code == "INVALID_ARGUMENT"`, корректный `param`), неизменность `revision`, успешные граничные вызовы.

---

## 3. Выявленные сопутствующие проблемы (заведены в `TASKS.md`)

- **`P5-T133 [S]`**: ветки `FeatureOp::SubdivideMesh` / `FeatureOp::SculptStroke` в Rust `modify_feature` (`cad.rs:2297-2400`) по-прежнему используют мягкое приведение и молчаливый `.clamp(...)` (`iterations: 7` → `3`, `strength: 9.0` → `2.0`, `radial_count: 100` → `32`).
- **`P5-T134 [S]`**: TS `sculpt_stroke` / `subdivide_mesh` в `src/cad/mcp_dispatcher.ts` разбирают параметры через `Number(...)`/`Boolean(...)`/`String(...)` без проверки типов и верхней границы `radial_count`.

---

## 4. Верификация

- `cargo test -p mcp-cad-server --lib --no-fail-fast`: **107/107 PASS** (`0 failed`).
- `cargo test -p mcp-cad-server --test mcp_contract_tests --no-fail-fast`: **78/78 PASS** (`0 failed`).
- `cargo clippy --workspace --all-targets -- -D warnings`: **0** предупреждений, **0** ошибок.
- `npm test` (все **17** TS-сьютов): **223/223 PASS** (TS-код не менялся; проверена синхронизация документации).
- `gear_kinematic_test` не запускался (изменения не затрагивают МКЭ; предсуществующее падение отслеживается в `P5-T131`).
