# Отчёт о выполнении задачи P5-T107: Устранение 2 предсуществующих предупреждений `clippy` в коде скульптинга `crates/mcp-cad-server/src/tools/cad.rs`

**Статус:** ✅ ВЫПОЛНЕНО  
**Дата:** 06.12.2026  
**Компоненты:** `crates/mcp-cad-server/src/tools/cad.rs`

---

## 1. Контекст и постановка проблемы

При прогоне `cargo clippy -p mcp-cad-server --all-targets --no-deps` (зафиксировано в `P5-T60`, затем сместилось на строки `4868` и `7900` после правок в `cad.rs`) в ранее добавленном коде скульптинга присутствовали 2 предсуществующих предупреждения `clippy`, блокировавших прохождение `cargo clippy -p mcp-cad-server --all-targets --no-deps -- -D warnings`:

1. `crates/mcp-cad-server/src/tools/cad.rs:4868` (в `sculpt_stroke`, ранее строка `4708`): `clippy::manual_range_contains` на условии `if !strength.is_finite() || strength < 0.0 || strength > 2.0`.
2. `crates/mcp-cad-server/src/tools/cad.rs:7900` (в тесте `test_sculpt_clay_sphere_subdivide_and_stroke_handlers`, ранее строка `7740`): `clippy::unnecessary_mut_passed` при передаче `&mut state` в `get_feature_tree(&json!({ "part_id": "clay_1" }), &mut state)` (функция принимает `&EngineState`).

---

## 2. Выполненные изменения

1. **Идиоматическая проверка диапазона в `sculpt_stroke` ([`crates/mcp-cad-server/src/tools/cad.rs:4868`](../../crates/mcp-cad-server/src/tools/cad.rs#L4868))**:
   - Заменено условие `if !strength.is_finite() || strength < 0.0 || strength > 2.0` на `if !strength.is_finite() || !(0.0..=2.0).contains(&strength)` (строгая проверка конечности и диапазона `[0.0, 2.0]` сохранена; строгий JSON-парсинг опциональных параметров скульптинга оставлен в зоне ответственности `P5-T124`).
2. **Устранение лишней мутабельной ссылки в тесте `test_sculpt_clay_sphere_subdivide_and_stroke_handlers` ([`crates/mcp-cad-server/src/tools/cad.rs:7900`](../../crates/mcp-cad-server/src/tools/cad.rs#L7900))**:
   - Аргумент `&mut state` при вызове `get_feature_tree(&json!({ "part_id": "clay_1" }), &state)` заменён на неизменяемую ссылку `&state`.

---

## 3. Выявленные сопутствующие проблемы

Новых проблем вне скоупа не выявлено:
- Предсуществующее предупреждение `clippy::needless_range_loop` в `crates/mcp-cad-core/src/sculpt_dyntopo.rs:1219` уже отслеживается в [`TASKS.md`](../../TASKS.md) как `P5-T109`.
- Строгая валидация типов и диапазонов опциональных параметров `sculpt_stroke` / `subdivide_mesh` в `crates/mcp-cad-server/src/tools/cad.rs` уже отслеживается как `P5-T124`.

---

## 4. Верификация

- `cargo clippy -p mcp-cad-server --all-targets --no-deps -- -D warnings`: **PASS** (`0` предупреждений, `0` ошибок, exit code `0`).
- `cargo test -p mcp-cad-server --lib --no-fail-fast`: **101/101 PASS** (`0 failed`).
- `cargo test -p mcp-cad-server --test mcp_contract_tests`: **73/73 PASS** (`0 failed`).
- `npx --yes tsx --test --test-name-pattern="verifies P5-T52|verifies P5-T83" src/cad/cad_engine.test.ts`: **2/2 PASS** (`0 failed`).
