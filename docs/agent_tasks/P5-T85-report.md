# Отчёт о выполнении задачи P5-T85: Строгая валидация JSON-типов оставшихся нечисловых опциональных параметров в `crates/mcp-cad-server/src/tools/coupled_sim.rs`

**Статус:** ✅ ВЫПОЛНЕНО  
**Дата:** 06.12.2026  
**Компоненты:** `crates/mcp-cad-server/src/tools/coupled_sim.rs`, `crates/mcp-cad-server/tests/mcp_contract_tests.rs`

---

## 1. Контекст и постановка проблемы

При аудите `crates/mcp-cad-server/src/tools/coupled_sim.rs` в рамках `P5-T51` было выявлено, что после перевода числовых и целочисленных опциональных параметров на `parse_opt_f64` / `parse_opt_u64` оставшиеся строковые, булевы и составные параметры (`action`, `accuracy_level`, `mass_matrix`, `linear_solver`, `mesh_density`, `enable_plasticity`, `enable_fracture`, `enable_contact`, `corotated`, `use_physics_joints`, `async_mode`/`async`, `wait_for_new_frame`, `part_ids`, `fixed_faces`, `loads`, `initial_velocities`, `force_curve.*`, `simulation_id`, `job_id`, `part_id`, `include_mesh_fields`, `include_fragment_meshes`) извлекались через `.and_then(|v| v.as_str() / .as_bool() / .as_array())`. В результате явные ненулевые значения неверного JSON-типа (например, `enable_fracture: "false"`, `action: 123`, `part_ids: "beam_1"`, `job_id: 123`) молча игнорировались с откатом к дефолтам вместо возврата `ServerError::InvalidArgument` (`INVALID_ARGUMENT`).

---

## 2. Выполненные изменения

1. **Строгие хелперы разбора JSON в `crates/mcp-cad-server/src/tools/coupled_sim.rs`**:
   - Добавлены `parse_opt_str_value`, `parse_opt_str`, `parse_opt_bool` и `parse_opt_array`: `None` и `Value::Null` трактуются как отсутствие значения (`Ok(None)`), а любые ненулевые значения неверного JSON-типа немедленно возвращают `ServerError::InvalidArgument(format!("Invalid '{field}': ..."))` с точным именем параметра в `ErrorBody.param`.
2. **Строгая валидация во всех обработчиках `coupled_sim.rs`**:
   - `parse_force_curve`: проверка, что ненулевой `force_curve` является JSON-объектом, строгий разбор `force_curve.type` через `parse_opt_str_value` и числовых подполей (`amplitude`, `duration_s`, `start_s`, `end_s`, `frequency_hz`, `phase_rad`) через `parse_opt_f64_value`.
   - `prepare_coupled_bake_from_parts_with_physics`: переведены `accuracy_level`, `initial_overlap_mode`, `mass_matrix`, `linear_solver`, `mesh_density` (включая проверку `mesh_density_opt.is_none()` для `part_mesh_density`), `enable_plasticity`, `enable_fracture`, `corotated`, `enable_contact`, `use_physics_joints`, оба алиаса `async_mode` / `async` (с проверкой затенённых невалидных алиасов), `part_ids`, `fixed_faces` (включая отказ нестроковых/необъектных элементов и строгую проверку `fixed_faces[].part_id` / `fixed_faces[].face`), `loads` (отказ необъектных элементов и проверка `loads[].part_id` / `loads[].face`) и `initial_velocities` (отказ ненулевых необъектных/немассивных значений, необъектных элементов и нестроковых `initial_velocities[].part_id`).
   - `bake_coupled_simulation`: переведены `action`, `job_id` (в ветках `"status"` и `"cancel"`) и `wait_for_new_frame`.
   - `query_cached_frame_from_manager`: переведены `simulation_id`, `part_id`, `include_mesh_fields` и `include_fragment_meshes`.
3. **Автотесты (`coupled_sim.rs` и `mcp_contract_tests.rs`)**:
   - В `coupled_sim::tests` добавлен unit-тест `test_p5_t85_strict_non_numeric_json_types_in_bake_and_query`, проверяющий отклонение неверных JSON-типов (с проверкой `code == "INVALID_ARGUMENT"` и точного `param`) для всех строковых, булевых и составных параметров, включая затенённый алиас `async`, а также корректный фолбэк при `Value::Null`.
   - В `crates/mcp-cad-server/tests/mcp_contract_tests.rs` добавлен сквозной JSON-RPC тест `test_mcp_p5_t85_coupled_sim_strict_json_types` для `bake_coupled_simulation` (`bake`, `status`, `cancel`) и `query_simulation_frame`.

---

## 3. Выявленные сопутствующие проблемы

Новых проблем вне скоупа `P5-T85` не выявлено.

---

## 4. Верификация

- `cargo test -p mcp-cad-server --lib --no-fail-fast`: **99/99 PASS** (`0 failed`, включая `tools::coupled_sim::tests::test_p5_t85_strict_non_numeric_json_types_in_bake_and_query`).
- `cargo test -p mcp-cad-server --test mcp_contract_tests`: **72/72 PASS** (`0 failed`, включая `test_mcp_p5_t85_coupled_sim_strict_json_types`).
- `cargo clippy -p mcp-cad-server --all-targets`: **0** новых предупреждений (`0` в `coupled_sim.rs` и `mcp_contract_tests.rs`; сохраняются только 3 предсуществующих предупреждения скульптинга в `cad.rs:4868, 7900` — `P5-T107` и `sculpt_dyntopo.rs:1219` — `P5-T109`).
- `npx --yes tsx --test --test-name-pattern="verifies P5-T52|verifies P5-T83" src/cad/cad_engine.test.ts`: **2/2 PASS** (`0 failed`).
