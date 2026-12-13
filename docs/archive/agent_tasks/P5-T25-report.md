# Отчёт о выполнении задачи P5-T25

- **Задача**: `P5-T25 [S]` — Документирование параметров `youngs_modulus_gpa` и `poissons_ratio` в JSON-схеме `check_gear_strength` (`crates/mcp-cad-server/src/tools/mod.rs`) и `docs/MCP_API_REFERENCE.md`
- **Дата**: 27.11.2026
- **Статус**: ✅ DONE

## 1. Описание проблемы

Выявлено при аудите `check_gear_strength` в `P5-T18`: обработчик `cad::check_gear_strength` (`crates/mcp-cad-server/src/tools/cad.rs:3971-4006`) поддерживает ручные переопределения модуля Юнга (`youngs_modulus_gpa` / `young_modulus_gpa`) и коэффициента Пуассона (`poissons_ratio` / `poisson_ratio`) и требует их вместе с `yield_strength_mpa`/`allowable_bending_stress_mpa` при передаче незарегистрированного пользовательского идентификатора `material`, однако оба поля отсутствовали в `input_schema.properties` инструмента `check_gear_strength` (`crates/mcp-cad-server/src/tools/mod.rs`) и в таблице входных параметров [`docs/MCP_API_REFERENCE.md`](../MCP_API_REFERENCE.md).

## 2. Выполненные изменения

### `crates/mcp-cad-server/src/tools/mod.rs`
1. В `input_schema.properties` инструмента `check_gear_strength` добавлены два опциональных числовых свойства:
   - `youngs_modulus_gpa` (`type: "number"`): переопределение модуля Юнга $E$ в `GPa` (`> 0`, с указанием алиаса `young_modulus_gpa` и обязательности при незарегистрированном пользовательском `material`);
   - `poissons_ratio` (`type: "number"`): переопределение коэффициента Пуассона $\nu$ (`dimensionless` в интервале `(-1.0, 0.5)`, с указанием алиаса `poisson_ratio` и обязательности при незарегистрированном пользовательском `material`).
2. Обновлены верхнеуровневое описание `description` (блок `Units:` и `Common errors:`) и описания свойств `material` и `yield_strength_mpa` инструмента `check_gear_strength` для полного соответствия контракту `P5-T18`.

### `docs/MCP_API_REFERENCE.md`
- В разделе `### 37. check_gear_strength` (таблица `#### Входные параметры`) добавлены строки `youngs_modulus_gpa` и `poissons_ratio` с явными типами, единицами измерения (`GPa` / безразмерный в `(-1.0, 0.5)`), алиасами и правилами ручного переопределения для незарегистрированных материалов; уточнено описание `material` и `yield_strength_mpa`.

### Тесты
- `crates/mcp-cad-server/tests/mcp_contract_tests.rs`:
  - В `test_mcp_p2_t10_initialize_instructions_and_tool_descriptions_contract` добавлена ветка проверки `check_gear_strength` на наличие `youngs_modulus_gpa` (`GPa`) и `poissons_ratio` (`dimensionless`, `(-1.0, 0.5)`) в `description` и `inputSchema`.
  - В `test_mcp_p3_t8_check_gear_strength_contract` добавлены проверки схемы `tools/list` для `youngs_modulus_gpa`/`poissons_ratio` и сквозной JSON-RPC вызов `tools/call` с незарегистрированным `material: "custom_bronze_gear"` и полным набором переопределений (`yield_strength_mpa`, `youngs_modulus_gpa`, `poissons_ratio`) с проверкой расчётного коэффициента Герца `elastic_coefficient_cp_mpa_half`.
- `src/cad/cad_engine.test.ts`:
  - Добавлен автоматический тест паритета `verifies P5-T25: docs/MCP_API_REFERENCE.md §37 check_gear_strength matches all Rust mod.rs schema properties including youngs_modulus_gpa and poissons_ratio`, проверяющий 100% соответствие всех ключей схемы `check_gear_strength` из `mod.rs` таблице параметров в `docs/MCP_API_REFERENCE.md`.

## 3. Верификация

- `cargo test -p mcp-cad-server --test mcp_contract_tests --no-fail-fast`: **63/63 PASS** (`0 failed`, включая расширенные `test_mcp_p2_t10_initialize_instructions_and_tool_descriptions_contract` и `test_mcp_p3_t8_check_gear_strength_contract`).
- `cargo test -p mcp-cad-server --lib -- check_gear_strength`: **4/4 PASS** (`0 failed`).
- `cargo clippy -p mcp-cad-server --all-targets --no-deps`: **0 предупреждений/ошибок** в `mod.rs` и `mcp_contract_tests.rs` (`1` предсуществующее `clippy::type_complexity` в `coupled_sim.rs:1312` уже заведено как `P5-T61`).
- `npx --yes tsx --test --test-name-pattern="P5-T25|P5-T27|P5-T32|P5-T34|P5-T39|P5-T40" src/cad/cad_engine.test.ts`: **6/6 PASS** (`0 failed`).
- `npm run lint` (`tsc --noEmit`) & `npm run build` (`vite build`): **PASS** (`0` ошибок).

## 4. Обнаруженные сопутствующие задачи (добавлены в `TASKS.md`)

1. **`P5-T62 [S]`**: Строгая валидация типов и диапазонов параметров в Rust `check_gear_strength` (`crates/mcp-cad-server/src/tools/cad.rs:3880-4090`): обработка отрицательного `torque` (приводит к отрицательному $\sigma_b$ и обнулению $\sigma_H = 0$ в `gear_strength.rs:212`), валидация `allowable_bending_stress_mpa > 0`, `allowable_contact_stress_mpa > 0`, `mating_teeth >= 3`, `0 < pressure_angle_deg < 90`, строгая проверка неизвестного `manufacturing_method` и нечисловых ненулевых опциональных переопределений.
2. **`P5-T63 [S]`**: Пропуск отключённых узлов (`!node.enabled`) при извлечении `AddSpurGear` из `part.dag` в `check_gear_strength` (`crates/mcp-cad-server/src/tools/cad.rs:3817-3832`) и формирование текста допущения коэффициента Барта $K_v$ в `GearStrengthReport::assumptions` (`crates/mcp-cad-core/src/gear_strength.rs:414`) в соответствии с фактическим `manufacturing_method` (`CommercialCut` / `PrecisionGround` / `Static`).
