# Отчёт о выполнении задачи P5-T115: Строгая проверка строкового типа ненулевого `length_unit` в Rust `EngineState::resolve_length_unit` и TS `mcp_dispatcher.ts`

**Статус:** ✅ ВЫПОЛНЕНО  
**Дата:** 06.12.2026  
**Компоненты:** `crates/mcp-cad-server/src/state.rs`, `crates/mcp-cad-server/src/sse.rs`, `crates/mcp-cad-server/src/tools/cad.rs`, `crates/mcp-cad-server/src/tools/recipes.rs`, `crates/mcp-cad-server/tests/mcp_contract_tests.rs`, `src/cad/mcp_dispatcher.ts`, `src/cad/cad_engine.test.ts`

---

## 1. Контекст и постановка проблемы

При аудите разбора параметра `length_unit` в ходе [`P5-T76`](P5-T76-report.md) были выявлены пробелы строгой валидации JSON-типа в обоих движках:
1. В Rust [`crates/mcp-cad-server/src/state.rs`](../../crates/mcp-cad-server/src/state.rs) метод `EngineState::resolve_length_unit` (и аналогичный разбор в `bake_h` в [`crates/mcp-cad-server/src/sse.rs`](../../crates/mcp-cad-server/src/sse.rs) и `set_units` / вложенный `params.length_unit: null` в [`crates/mcp-cad-server/src/tools/cad.rs`](../../crates/mcp-cad-server/src/tools/cad.rs) и [`crates/mcp-cad-server/src/tools/recipes.rs`](../../crates/mcp-cad-server/src/tools/recipes.rs)) использовал `.and_then(|v| v.as_str())`, из-за чего ненулевые нестроковые значения (`["mm"]`, `123`, `true`, `{}`) молча игнорировались с откатом к `self.length_unit` вместо возврата `ServerError::InvalidArgument`.
2. В TypeScript [`src/cad/mcp_dispatcher.ts`](../../src/cad/mcp_dispatcher.ts) за пределами `create_joint` (в обработчиках `list_parts`, `get_feature_tree`, `boolean_difference`, `boolean_union`, `boolean_intersection`, `validate_mesh`, `analyze_mechanism`, `check_interference`, `sweep_joint`, `optimize_feature_tree`, `get_simulation_metrics_json`) сохранялось приведение `String(params.length_unit ?? 'mm')` или `params.length_unit ? String(...) : 'mm'`, пропускавшее массивы вроде `['mm']` и молча подставлявшее `'mm'` для `false`/`0`/`""`.

---

## 2. Выполненные изменения

1. **Строгий разбор `length_unit` в Rust ([`state.rs`](../../crates/mcp-cad-server/src/state.rs), [`sse.rs`](../../crates/mcp-cad-server/src/sse.rs), [`cad.rs`](../../crates/mcp-cad-server/src/tools/cad.rs), [`recipes.rs`](../../crates/mcp-cad-server/src/tools/recipes.rs))**:
   - В [`crates/mcp-cad-server/src/state.rs`](../../crates/mcp-cad-server/src/state.rs) добавлены `json_value_kind` и `LengthUnit::resolve_from_args(args, default_unit)`: `None | Some(Value::Null)` возвращает `default_unit`, `Some(Value::String(s))` парсится через `LengthUnit::parse(s)`, а любые ненулевые нестроковые значения возвращают `ServerError::InvalidArgument("Invalid 'length_unit': must be a string ('mm' or 'm'), got ...")` (маршрутизируется в [`error.rs`](../../crates/mcp-cad-server/src/error.rs) как `code = "INVALID_ARGUMENT"`, `param = "length_unit"`).
   - `EngineState::resolve_length_unit` делегирует в `LengthUnit::resolve_from_args`, а новый метод `EngineState::resolve_nested_length_unit(params, args)` проверяет `params.length_unit` только если оно присутствует и `!is_null()`, иначе проверяет `args.length_unit` (применено в `add_feature_primitive`, `cut_hole`, `modify_feature`, `cut_helical_groove` в [`cad.rs`](../../crates/mcp-cad-server/src/tools/cad.rs) и `apply_recipe` в [`recipes.rs`](../../crates/mcp-cad-server/src/tools/recipes.rs)).
   - В [`cad.rs`](../../crates/mcp-cad-server/src/tools/cad.rs) `set_units` теперь отклоняет ненулевой нестроковый `length_unit`/`unit` до фолбэка на алиас `unit`.
   - В [`sse.rs`](../../crates/mcp-cad-server/src/sse.rs) обработчик `bake_h` переведён на `LengthUnit::resolve_from_args`.

2. **Единый helper в TS [`mcp_dispatcher.ts`](../../src/cad/mcp_dispatcher.ts)**:
   - Вынесен helper `parseLengthUnitArg(raw, defaultUnit = 'mm')`, который допускает `undefined`/`null` (возвращая `defaultUnit`), требует `typeof raw === 'string'` и нормализует `'mm' | 'm'` без обрезки пробелов и без приведения `String(...)`.
   - На `parseLengthUnitArg` переведены все 10 `length_unit`-ветвей (`list_parts`, `get_feature_tree`, `boolean_difference`/`boolean_union`/`boolean_intersection`, `validate_mesh`, `create_joint`, `analyze_mechanism`, `check_interference`, `sweep_joint`, `get_simulation_metrics_json`, `optimize_feature_tree`).

3. **Автотесты**:
   - В [`crates/mcp-cad-server/src/state.rs`](../../crates/mcp-cad-server/src/state.rs) добавлен unit-тест `state::tests::test_p5_t115_resolve_length_unit_rejects_non_string_and_allows_null_or_absent`.
   - В [`crates/mcp-cad-server/tests/mcp_contract_tests.rs`](../../crates/mcp-cad-server/tests/mcp_contract_tests.rs) добавлен JSON-RPC контрактный тест `test_mcp_p5_t115_strict_length_unit_string_validation` по всем 12 затронутым инструментам (включая вложенный `params.length_unit: null` + внешний `length_unit: 123`).
   - В [`src/cad/cad_engine.test.ts`](../../src/cad/cad_engine.test.ts) добавлен тест `verifies P5-T115` по всем 12 обработчикам TS-диспетчера.

4. **Выявленная сопутствующая задача**:
   - В ходе аудита `sweep_joint` в [`src/cad/mcp_dispatcher.ts`](../../src/cad/mcp_dispatcher.ts) обнаружено, что соседний параметр `angle_unit` всё ещё использует `String(params.angle_unit ?? 'deg').toLowerCase()` вместо строгой проверки `typeof === 'string'` (в паритете с Rust `physics.rs`). Заведено в [`TASKS.md`](../../TASKS.md) как **`P5-T128`**.

---

## 3. Верификация

Все проверки выполнены после финальных правок:
- `cargo test -p mcp-cad-server --lib --no-fail-fast`: **104/104 PASS** (`0 failed`).
- `cargo test -p mcp-cad-server --test mcp_contract_tests --no-fail-fast`: **76/76 PASS** (`0 failed`).
- `cargo clippy --workspace --all-targets -- -D warnings`: **0 предупреждений, 0 ошибок** (`exit code 0`).
- `npm run lint` (`tsc --noEmit`): **0 ошибок** (`exit code 0`).
- `npm test` (все 15 TS-сьютов в `package.json`): **199/199 PASS** (`0 failed`).
- `npm run build` (`vite build`): **PASS**.
