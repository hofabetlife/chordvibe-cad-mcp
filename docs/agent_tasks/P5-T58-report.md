# Отчёт по задаче P5-T58: Проброс параметров `initial_overlap_mode` и `initial_overlap_ramp_ms` в MCP-инструмент `bake_coupled_simulation`

**Статус:** ✅ ВЫПОЛНЕНО  
**Дата:** 02.12.2026  
**Компоненты:** `crates/mcp-cad-server/src/tools/coupled_sim.rs`, `crates/mcp-cad-server/src/tools/mod.rs`, `docs/MCP_API_REFERENCE.md`, `crates/mcp-cad-server/tests/mcp_contract_tests.rs`, `src/cad/cad_engine.test.ts`

---

## 1. Контекст и постановка проблемы

В рамках задачи `P5-T23` в конфигурацию нелинейного динамического решателя `HhtOptions` (`crates/mcp-cad-fea/src/dynamics.rs`) была добавлена политика обработки начального геометрического перекрытия контактных пар в момент $t = 0$:
- `InitialContactOverlapMode::Offset` (по умолчанию) — вычитает начальную глубину проникновения $g_0(s) = \max(0, -g_n(s, t=0))$ на всей траектории без искусственного ударного импульса и записывает предупреждение `"initial_contact_overlap"` в журнал `events`;
- `InitialContactOverlapMode::RampIn { duration_s }` — плавно вводит силу отталкивания по полукосинусному закону $w(t) = \tfrac{1}{2}(1 - \cos(\pi \cdot \min(1, t / T_{\text{ramp}})))$ на интервале $T_{\text{ramp}}$;
- `InitialContactOverlapMode::Strict` — применяет полный закон штрафа / Augmented Lagrangian с первого шага $t = 0$.

При этом MCP-инструмент `bake_coupled_simulation` (`crates/mcp-cad-server/src/tools/coupled_sim.rs`, `crates/mcp-cad-server/src/tools/mod.rs`) и справочник `docs/MCP_API_REFERENCE.md` (§42) не предоставляли параметров `initial_overlap_mode` и `initial_overlap_ramp_ms` в JSON-схеме MCP, оставляя доступным только дефолтный режим `Offset`.

---

## 2. Выполненные изменения

1. **Разбор, валидация и маппинг `initial_overlap_mode` и `initial_overlap_ramp_ms` (`crates/mcp-cad-server/src/tools/coupled_sim.rs`)**:
   - Импортирован `InitialContactOverlapMode` из `mcp_cad_fea::dynamics`.
   - В `prepare_coupled_bake_from_parts_with_physics` добавлен строгий разбор `initial_overlap_ramp_ms` через `parse_opt_f64(&args, "initial_overlap_ramp_ms")`:
     - при передаче нечислового ненулевого значения (`!is_null()`), `NaN`, `±∞` или значения `<= 0.0` возвращается `ServerError::InvalidArgument("initial_overlap_ramp_ms must be > 0 (milliseconds)".into())`;
     - положительное значение переводится из миллисекунд в секунды (`ramp_ms * 1e-3`).
   - Добавлен строгий регистронезависимый разбор `initial_overlap_mode`:
     - `None` или `Value::Null` → `"offset"` (`InitialContactOverlapMode::Offset`);
     - `"offset"` → `InitialContactOverlapMode::Offset`;
     - `"ramp_in"` → `InitialContactOverlapMode::RampIn { duration_s }` (с `duration_s = initial_overlap_ramp_ms * 1e-3`, либо дефолтным окном `(options.dt_initial_s * 2.0).max(0.10 * duration_s)` при отсутствии `initial_overlap_ramp_ms`);
     - `"strict"` → `InitialContactOverlapMode::Strict`;
     - нестроковые значения (`123`, `true`, массивы/объекты) или неизвестные строковые значения отклоняются с `ServerError::InvalidArgument("initial_overlap_mode must be 'offset', 'ramp_in', or 'strict'...".into())`.

2. **Синхронизация JSON-схемы MCP (`crates/mcp-cad-server/src/tools/mod.rs`)**:
   - В `bake_coupled_simulation` обновлены верхнеуровневое описание (`Units:` и `Common errors:`) и `input_schema.properties`:
     - `"initial_overlap_mode"`: `type: "string"`, `enum: ["offset", "ramp_in", "strict"]`;
     - `"initial_overlap_ramp_ms"`: `type: "number"`, с явным указанием единиц `milliseconds (ms, > 0)` (соответствует инварианту `DECISION-UNITS-1` в `sse::tests::test_p5_t6_mcp_tool_registry_contract_43_tools`).

3. **Документация (`docs/MCP_API_REFERENCE.md`)**:
   - В таблицу входных параметров раздела `### 42. bake_coupled_simulation` добавлены строки для `initial_overlap_mode` (`string`, `"offset" | "ramp_in" | "strict"`, по умолчанию `"offset"`) и `initial_overlap_ramp_ms` (`number`, мс, `> 0`, по умолчанию `max(2*dt_ms, 100*duration_s)`).

4. **Тестовое покрытие (`coupled_sim.rs`, `mcp_contract_tests.rs`, `src/cad/cad_engine.test.ts`)**:
   - В `crates/mcp-cad-server/src/tools/coupled_sim.rs` добавлен unit-тест `test_p5_t58_initial_overlap_mode_and_ramp_ms_parsing_and_validation`, проверяющий дефолт `Offset`, `null`, регистронезависимые `"offset"`, `"ramp_in"` (с явным и дефолтным `initial_overlap_ramp_ms`), `"strict"` и отклонение невалидных значений (`"invalid_mode"`, `123`, `0.0`, `-2.5`, `"fast"`).
   - В `crates/mcp-cad-server/tests/mcp_contract_tests.rs` добавлен сквозной JSON-RPC контрактный тест `test_mcp_p5_t58_bake_coupled_simulation_initial_overlap_mode_contract`.
   - В `src/cad/cad_engine.test.ts` обновлён контрактный тест `verifies P5-T39` (проверка 1:1 паритета 31 свойства `bake_coupled_simulation` между `crates/mcp-cad-server/src/tools/mod.rs` и `docs/MCP_API_REFERENCE.md` §42).

---

## 3. Верификация

- `cargo test -p mcp-cad-server --lib --no-fail-fast`: **90/90 PASS** (включая `tools::coupled_sim::tests::test_p5_t58_initial_overlap_mode_and_ramp_ms_parsing_and_validation` и `sse::tests::test_p5_t6_mcp_tool_registry_contract_43_tools`).
- `cargo test -p mcp-cad-server --test mcp_contract_tests test_mcp_p5_t58 --no-fail-fast`: **1/1 PASS** (`67/67` в полном наборе `mcp_contract_tests`).
- `npm test`: **166/166 PASS** по всем 15 TypeScript тестовым сьютам (включая `verifies P5-T39` и `verifies P5-T52`).
- `npm run lint` & `npm run build`: **PASS**.
