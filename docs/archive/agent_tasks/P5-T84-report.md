# Отчёт о выполнении задачи P5-T84: Маршрутизация префиксов `SIMULATION_NOT_FOUND` и `JOB_NOT_FOUND` в структурированные коды `ErrorBody` в `crates/mcp-cad-server/src/error.rs`

**Статус:** ✅ ВЫПОЛНЕНО  
**Дата:** 06.12.2026  
**Компоненты:** `crates/mcp-cad-server/src/error.rs`, `crates/mcp-cad-server/tests/mcp_contract_tests.rs`, `docs/MCP_API_REFERENCE.md`

---

## 1. Контекст и постановка проблемы

При аудите `error.rs` в `P5-T51` было выявлено, что схемы MCP-инструментов `bake_coupled_simulation` и `query_simulation_frame` (`crates/mcp-cad-server/src/tools/mod.rs:1837, 1981`) документируют коды ошибок `JOB_NOT_FOUND` и `SIMULATION_NOT_FOUND`, а обработчики `crates/mcp-cad-server/src/tools/coupled_sim.rs` (`2641, 2645, 2911, 2915, 2949, 3029, 3038`) и `crates/mcp-cad-server/src/sse.rs` (`210, 226, 495, 511`) возвращают `ServerError::InvalidArgument("SIMULATION_NOT_FOUND: ...")` / `ServerError::InvalidArgument("JOB_NOT_FOUND: ...")`. Однако в `map_invalid_argument_error` (`crates/mcp-cad-server/src/error.rs`) отсутствовали ветки распознавания этих префиксов, из-за чего JSON-RPC `ErrorEnvelope.error.code` отдавал общий код `"INVALID_ARGUMENT"` вместо структурированных `"SIMULATION_NOT_FOUND"` (`param: "simulation_id"`) и `"JOB_NOT_FOUND"` (`param: "job_id"`).

---

## 2. Выполненные изменения

1. **Маршрутизация `SIMULATION_NOT_FOUND` и `JOB_NOT_FOUND` в `crates/mcp-cad-server/src/error.rs`**:
   - В начало `map_invalid_argument_error` добавлены приоритетные ветки:
     - `SIMULATION_NOT_FOUND` (`msg.starts_with("SIMULATION_NOT_FOUND") || msg.contains("SIMULATION_NOT_FOUND:")`) → `ErrorBody` с `code = "SIMULATION_NOT_FOUND"`, `param = Some("simulation_id")`, `retryable = false` и подсказкой `hint` про запуск `bake_coupled_simulation` или пропуск `simulation_id` для чтения последней симуляции.
     - `JOB_NOT_FOUND` (`msg.starts_with("JOB_NOT_FOUND") || msg.contains("JOB_NOT_FOUND:")`) → `ErrorBody` с `code = "JOB_NOT_FOUND"`, `param = Some("job_id")`, `retryable = false` и подсказкой `hint` про проверку `job_id` или пропуск `job_id` для статуса/отмены последней задачи.
   - Размещение проверок в начале `map_invalid_argument_error` гарантирует, что пользовательские строки `simulation_id`/`job_id` в сообщении не перехватываются последующими эвристиками (например, правилами для материалов/деталей или `extract_quoted_param`).
2. **Актуализация `docs/MCP_API_REFERENCE.md`**:
   - В таблицу «Реестр стабильных кодов ошибок (`code`)» добавлены строки `SIMULATION_NOT_FOUND` (`param: simulation_id`, `retryable: false`) и `JOB_NOT_FOUND` (`param: job_id`, `retryable: false`).
3. **Автотесты (`crates/mcp-cad-server/src/error.rs`, `crates/mcp-cad-server/tests/mcp_contract_tests.rs`)**:
   - Добавлен unit-тест `test_p5_t84_to_error_body_simulation_and_job_not_found` в `error.rs`, проверяющий все варианты сообщений `SIMULATION_NOT_FOUND` и `JOB_NOT_FOUND` (включая сценарии без `id`, отмену без `job_id` и коллизионные ID).
   - Добавлен сквозной JSON-RPC контрактный тест `test_mcp_p5_t84_coupled_sim_not_found_error_codes` в `mcp_contract_tests.rs`, проверяющий вызовы `query_simulation_frame` и `bake_coupled_simulation` (`action: "status"` и `action: "cancel"`) как в пустой сессии, так и после выполненного предрасчёта `bake_coupled_simulation` с неверными `simulation_id` / `job_id`.

---

## 3. Выявленные сопутствующие проблемы

Новых проблем вне скоупа `P5-T84` не выявлено.

---

## 4. Верификация

- `cargo test -p mcp-cad-server --lib --no-fail-fast`: **98/98 PASS** (`0 failed`, включая `error::tests::test_p5_t84_to_error_body_simulation_and_job_not_found`).
- `cargo test -p mcp-cad-server --test mcp_contract_tests`: **71/71 PASS** (`0 failed`, включая `test_mcp_p5_t84_coupled_sim_not_found_error_codes`).
- `cargo clippy -p mcp-cad-server --all-targets`: **0** новых предупреждений (`0` в `error.rs` и `mcp_contract_tests.rs`; сохраняются только 3 предсуществующих предупреждения скульптинга в `cad.rs:4868, 7900` — `P5-T107` и `sculpt_dyntopo.rs:1219` — `P5-T109`).
- `npx --yes tsx --test --test-name-pattern="verifies P5-T52|verifies P5-T83" src/cad/cad_engine.test.ts`: **2/2 PASS** (`0 failed`).
