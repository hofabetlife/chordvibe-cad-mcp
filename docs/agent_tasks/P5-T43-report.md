# Отчёт о выполнении задачи P5-T43

- **Задача**: `P5-T43 [S]` — Добавление `limits_unit` в JSON-схему `create_joint`, исправление описания `ratio` (`mod.rs:389-473`) и строгая валидация `limits_unit` в `physics.rs:232-245`
- **Дата**: 28.11.2026
- **Статус**: ✅ DONE

---

## 1. Описание проблемы

Выявлено при аудите `create_joint` в `P5-T34`:
1. Обработчик `crates/mcp-cad-server/src/tools/physics.rs:232` принимал опциональный параметр `limits_unit` (`"deg"` или `"rad"`), однако в `input_schema.properties` и блоке `Units:` описания `description` инструмента `create_joint` (`crates/mcp-cad-server/src/tools/mod.rs:389-473`) поле `limits_unit` отсутствовало.
2. В `crates/mcp-cad-server/src/tools/mod.rs:452` (а также в подсказке ошибки `crates/mcp-cad-server/src/error.rs:469`) описание `ratio` указывало инвертированную формулу `(omega_a / omega_b)`, тогда как физический решатель (`crates/mcp-cad-physics/src/joint.rs:79`, `solver.rs:1158`) накладывает связь $\omega_B \cdot \hat{\mathbf{z}}_B = -\text{ratio}\,(\omega_A \cdot \hat{\mathbf{z}}_A)$, а `physics.rs:333` вычисляет `ratio = teeth_a / teeth_b` (т.е. $\omega_b = -\text{ratio} \cdot \omega_a$, $-\omega_b / \omega_a$).
3. В `crates/mcp-cad-server/src/tools/physics.rs:232-245` неизвестные и нестроковые значения `limits_unit` (например, `"degrees"`, `"foo"`, `""`, числа) не отклонялись, а молча трактовались как `"deg"`.

---

## 2. Выполненные изменения

### `crates/mcp-cad-server/src/tools/mod.rs`
- В `ToolDefinition` для `create_joint` (строки `387–479`):
  - В `input_schema.properties` добавлено свойство `limits_unit` (`"type": "string"`, `"enum": ["deg", "rad"]`, описание с указанием значения по умолчанию `"deg"` и регистронезависимости).
  - В `description` (блок `Units:` и `Common errors:`) и в описание свойства `limits` добавлено документирование `limits_unit` (`'deg'` / `'rad'`) и отклонения неподдерживаемых значений с `INVALID_ARGUMENT`.
  - В `description` и в описании свойства `ratio` исправлена формула передаточного отношения на `omega_b = -ratio * omega_a, i.e. -omega_b / omega_a` (с указанием `positive = counter-rotating external mesh; computed as teeth_a / teeth_b if omitted`).

### `crates/mcp-cad-server/src/tools/physics.rs`
- В `create_joint` (строки `232–250`) добавлена строгая регистронезависимая валидация `limits_unit`:
  - `None | Some(Value::Null)` → `"deg"` (по умолчанию);
  - нестроковые значения отклоняются с `ServerError::InvalidArgument("Argument 'limits_unit' must be a string ('deg' or 'rad')")`;
  - строки после `.to_ascii_lowercase()` допускают только `"deg"` и `"rad"`; любые иные значения (включая `"degrees"`, `"radians"`, `"foo"`, `""`, `"   "`, `" deg "`) отклоняются с `ServerError::InvalidArgument("Unsupported limits_unit '{raw}'. Supported values for 'limits_unit' are 'deg' and 'rad'.")` независимо от наличия `limits` и типа шарнира.

### `crates/mcp-cad-server/src/error.rs`
- В `map_invalid_argument` (строки `466–470`, `491–495`):
  - Добавлена маршрутизация ошибок `limits_unit` (`Unsupported limits_unit` / `'limits_unit'`) в `ErrorEnvelope` с `code == "INVALID_ARGUMENT"`, `param == "limits_unit"` и подсказкой `"Supported values for 'limits_unit' are 'deg' (default) and 'rad'."`.
  - В ветке `ratio` обновлена подсказка на `omega_b = -ratio * omega_a, i.e. -omega_b / omega_a` и расширено сопоставление на `msg.contains("'ratio'")`, чтобы и нечисловые значения `ratio` получали корректную подсказку формулы.

### `docs/MCP_API_REFERENCE.md`
- В таблице `### 11. create_joint` (строка `712`) уточнена строка `limits_unit`: регистронезависимый разбор `"deg"` / `"rad"` и отклонение иных/нестроковых значений с `INVALID_ARGUMENT`, `param: "limits_unit"`.

### Тесты
- [`crates/mcp-cad-server/tests/mcp_contract_tests.rs`](../../crates/mcp-cad-server/tests/mcp_contract_tests.rs): добавлен JSON-RPC контрактный тест `test_mcp_p5_t43_create_joint_limits_unit_and_ratio_contract` (без предупреждений `clippy::type_complexity`), проверяющий:
  1. наличие `limits_unit` (`type: "string"`, `enum: ["deg", "rad"]`), корректного блока `Units:` и формулы `omega_b = -ratio * omega_a` (без инвертированной `omega_a / omega_b`) в ответе `tools/list`;
  2. отклонение 10 невалидных значений `limits_unit` (неизвестные строки, пробелы, пустая строка, числа, булевы, массивы, объекты) как с `limits`, так и без `limits`, с `code == "INVALID_ARGUMENT"`, `param == "limits_unit"` и подсказкой `'deg'` / `'rad'`;
  3. корректную подсказку `omega_b = -ratio * omega_a` для невалидных `ratio` (`0.0` и нечислового `"not_a_number"`);
  4. точное сохранение СИ-радиан для всех 6 валидных вариантов `limits_unit` (опущен, `null`, `"deg"`, `"DEG"`, `"rad"`, `"RAD"`);
  5. отклонение невалидного `limits_unit: "mm"` и сохранение масштабирования по `length_unit` для призматического шарнира.
- [`src/cad/cad_engine.test.ts`](../../src/cad/cad_engine.test.ts): тест `verifies P5-T34` подтверждает наличие `limits_unit` и формулы `omega_b = -ratio * omega_a` в `crates/mcp-cad-server/src/tools/mod.rs` и синхронизацию с `docs/MCP_API_REFERENCE.md`.

---

## 3. Верификация

1. **Нативные Rust-тесты `mcp-cad-server`**:
   - `cargo test -p mcp-cad-server --lib --no-fail-fast -- error::tests tools::physics::tests`: **28/28 PASS** (`0 failed`); полный `--lib`: **81/81 PASS** (`0 failed`).
   - `cargo test -p mcp-cad-server --test mcp_contract_tests --no-fail-fast`: **65/65 PASS** (`0 failed`, включая `test_mcp_p5_t43_create_joint_limits_unit_and_ratio_contract` и `test_mcp_p2_t10_initialize_instructions_and_tool_descriptions_contract`).
2. **Статический анализ Rust (`clippy`)**:
   - `cargo clippy -p mcp-cad-server --all-targets --no-deps`: **0 предупреждений и 0 ошибок** в `mod.rs`, `physics.rs`, `error.rs` и `mcp_contract_tests.rs` (единственное предсуществующее `clippy::type_complexity` в `coupled_sim.rs:1312` уже заведено как `P5-T61`).
3. **TypeScript-тесты и веб-сборка**:
   - Целевые тесты `P5-T34|P5-T44` (`src/cad/cad_engine.test.ts`): **2/2 PASS** (`0 failed`).
   - Полный прогон всех 12 TS-сьютов (`npx --yes tsx --test src/cad/cad_engine.test.ts src/cad/__tests__/*.test.ts src/server/__tests__/*.test.ts`): **137/137 PASS** (`0 failed`).
   - `npm run lint` (`tsc --noEmit`) & `npm run build` (`vite build`): **PASS** (`0` ошибок).

---

## 4. Обнаруженные сопутствующие задачи (добавлены в `TASKS.md`)

1. **`P5-T75 [S]`**: В `crates/mcp-cad-server/src/tools/physics.rs`:
   - строки `294–331`: ветка `joint_type == "gear"` проверяет `args.get("ratio")` и `args.get("teeth_a").is_some() || args.get("teeth_b").is_some()` без отсечения `Value::Null`, поэтому явный `"ratio": null` при заданных `teeth_a`/`teeth_b` (или `"teeth_a": null, "teeth_b": null`) ошибочно возвращает `INVALID_ARGUMENT` вместо расчёта `teeth_a / teeth_b` или дефолта `1.0` (в отличие от остальных опциональных полей `limits`, `limits_unit`, `joint_id`, `anchor_a`/`anchor_b`, `axis*`);
   - строки `163–178`: `state.physics_world.add_part(part, !part.is_fixed)` вызывается **до** валидации `limits_unit`, `limits`, `anchor_*`, `axis*`, `ratio`/`teeth_*`, `joint_type` и `joint_id`, из-за чего отклонённый с ошибкой вызов `create_joint` оставляет побочную мутацию в `state.physics_world`.
