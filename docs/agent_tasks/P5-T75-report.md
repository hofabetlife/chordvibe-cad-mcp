# Отчёт о выполнении задачи P5-T75: Обработка `Value::Null` для `ratio`/`teeth_a`/`teeth_b` и отложенная регистрация тел в `state.physics_world` в Rust `create_joint`

**Статус:** ✅ ВЫПОЛНЕНО  
**Дата:** 06.12.2026  
**Компоненты:** `crates/mcp-cad-server/src/tools/physics.rs`, `crates/mcp-cad-server/tests/mcp_contract_tests.rs`

---

## 1. Контекст и постановка проблемы

При аудите `crates/mcp-cad-server/src/tools/physics.rs` в ходе `P5-T43` были выявлены два дефекта в обработчике MCP-инструмента `create_joint`:
1. В ветке `joint_type == "gear"` (`crates/mcp-cad-server/src/tools/physics.rs:294-331`) разбор параметров `ratio`, `teeth_a` и `teeth_b` через `args.get("ratio")` и `args.get("teeth_a").is_some() || args.get("teeth_b").is_some()` не трактовал JSON `null` (`Value::Null`) как опущенный параметр (в отличие от `limits`, `limits_unit`, `joint_id`, `anchor_a`/`anchor_b` и `axis*`). В результате передача `"ratio": null` с валидными `teeth_a`/`teeth_b` или `"ratio": null, "teeth_a": null, "teeth_b": null` ошибочно отклонялась с `INVALID_ARGUMENT`.
2. Регистрация тел `state.physics_world.add_part(part, !part.is_fixed)` выполнялась в `crates/mcp-cad-server/src/tools/physics.rs:163-178` **до** валидации `limits_unit`, `limits`, `anchor_*`, `axis*`, `ratio`/`teeth_*`, `joint_type`, `joint_id` и ограничений `CadJointType::build_generic_joint`. При отклонении вызова `create_joint` в `state.physics_world` оставались побочно зарегистрированные тела.

---

## 2. Выполненные изменения

1. **Корректная обработка `Value::Null` для `ratio`, `teeth_a`, `teeth_b` (`crates/mcp-cad-server/src/tools/physics.rs`)**:
   - В ветке `"gear"` введены фильтры `.filter(|v| !v.is_null())` для `ratio`, `teeth_a` и `teeth_b` (`ratio_arg`, `teeth_a_arg`, `teeth_b_arg`).
   - При `"ratio": null` и заданных `teeth_a`/`teeth_b` вычисляется `teeth_a / teeth_b`; при `"ratio": null, "teeth_a": null, "teeth_b": null` используется значение по умолчанию `1.0`; при задании только одного ненулевого `teeth_a` или `teeth_b` (в т.ч. когда второе значение `null` или отсутствует) сохраняется строгий возврат `INVALID_ARGUMENT` с соответствующим `param`.
2. **Транзакционная отложенная регистрация тел в `state.physics_world` (`crates/mcp-cad-server/src/tools/physics.rs`)**:
   - Начальный цикл по `[&part_a, &part_b]` оставлен только для read-only проверки непустой геометрии (`part.mesh.vertices.is_empty()`).
   - После полной валидации аргументов, проверки дубликата `joint_id` (`PhysicsError::JointAlreadyExists`) и предвалидации `cad_joint.build_generic_joint(None)?` выполняется ленивая регистрация ещё не добавленных деталей в `state.physics_world` с отслеживанием `newly_added_parts` и автоматическим откатом (`remove_part`) при ошибке `add_part` или `add_joint`.
3. **Автотесты (`crates/mcp-cad-server/src/tools/physics.rs`, `crates/mcp-cad-server/tests/mcp_contract_tests.rs`)**:
   - Добавлен unit-тест `test_p5_t75_create_joint_null_gear_params_and_transactional_registration` в `physics.rs`: проверяет отсутствие побочной регистрации деталей в `state.physics_world` при ошибках валидации (`limits_unit`, `limits` `[45, -45]`, нулевых `axis`/`axis_a`, неверной длины `anchor_a`, неизвестного `joint_type`, пробельного `joint_id`, неполной пары `teeth_a`/`teeth_b` с `null`, пустой геометрии, дубликата `joint_id` при частично зарегистрированном `part_a`), а также расчёт `teeth_a / teeth_b` при `ratio: null` и фолбэк `1.0` при `ratio: null, teeth_a: null, teeth_b: null`.
   - Добавлен JSON-RPC контрактный тест `test_mcp_p5_t75_create_joint_null_gear_params_and_transactional_physics_world` в `mcp_contract_tests.rs`.

---

## 3. Выявленные сопутствующие проблемы

Новых проблем вне скоупа задачи не выявлено.

---

## 4. Верификация

- `cargo test -p mcp-cad-server --lib --no-fail-fast`: **97/97 PASS** (`0 failed`).
- `cargo test -p mcp-cad-server --test mcp_contract_tests`: **70/70 PASS** (`0 failed`).
- `cargo clippy -p mcp-cad-server --all-targets`: **0** новых предупреждений (сохраняются только 2 предсуществующих в `crates/mcp-cad-server/src/tools/cad.rs:4868,7900` — `P5-T107` и 1 в `crates/mcp-cad-core/src/sculpt_dyntopo.rs:1219` — `P5-T109`).
- `npx --yes tsx --test --test-name-pattern="verifies P5-T52" src/cad/cad_engine.test.ts`: **1/1 PASS** (`0 failed`, проверка ссылок и якорей Markdown после обновления `TASKS.md` и `CHANGELOG.md`).
