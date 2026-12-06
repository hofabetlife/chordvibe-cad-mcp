# Отчёт о выполнении задачи P5-T110: Строгая валидация типов и диапазона `pressure_angle_deg` для `spur_gear` в Rust `add_feature_primitive` и `modify_feature`

**Статус:** ✅ ВЫПОЛНЕНО  
**Дата:** 06.12.2026  
**Компоненты:** `crates/mcp-cad-server/src/tools/cad.rs`, `crates/mcp-cad-server/src/tools/mod.rs`, `crates/mcp-cad-server/tests/mcp_contract_tests.rs`, `docs/MCP_API_REFERENCE.md`

---

## 1. Контекст и постановка проблемы

При аудите родственных обработчиков шестерён в ходе `P5-T62` было выявлено, что в `add_feature_primitive` (`primitive_type == "spur_gear"`) и `modify_feature` (`FeatureOp::AddSpurGear`) в `crates/mcp-cad-server/src/tools/cad.rs` параметры `module`/`m`, `teeth`/`z`, `pressure_angle_deg`/`pressure_angle`, `face_width`/`width`/`b` и опциональные размеры (`bore_radius`, `bore_diameter`, `keyway_width`, `keyway_depth`, `hub_diameter`, `hub_length`) разбирались через мягкие вызовы `.and_then(|v| v.as_f64())` / `.as_u64()`:
- невалидные ненулевые JSON-типы и затенённые алиасы в `modify_feature` молча игнорировались (и сохраняли предыдущие значения DAG), а в `add_feature_primitive` необязательные поля вроде `pressure_angle_deg: "20"` или `hub_diameter: "25"` молча откатывались к значениям по умолчанию;
- диапазон `0.0 < pressure_angle_deg < 90.0` не валидировался на уровне сервера (в `primitives.rs:2345` значения вне `(0, 89)` молча откатывались к `20.0°`), а невалидные `module <= 0`, `face_width <= 0` и `teeth < 3` доходили до `part.rebuild()` и возвращали `INVALID_PARAMETER` вместо `INVALID_ARGUMENT`.

---

## 2. Выполненные изменения

1. **Единый строгий парсер параметров `spur_gear` в `crates/mcp-cad-server/src/tools/cad.rs`**:
   - Добавлен helper `parse_opt_nonneg_f64_strict` для опциональных неотрицательных конечных `f64` полей (`None` / `Value::Null` → `Ok(None)`, нечисловые значения или `< 0.0` → `ServerError::InvalidArgument`).
   - Вынесены `SpurGearDefaults` и общий helper `parse_spur_gear_feature_op`, переиспользуемый в обоих обработчиках — `add_feature_primitive("spur_gear")` и `modify_feature(FeatureOp::AddSpurGear)`:
     - строгий разбор `module`/`m` (`parse_opt_f64_aliases_strict`) с проверкой `module > 1e-9` м;
     - строгий разбор `teeth`/`z` (`parse_opt_u64_aliases_strict`) с проверкой `usize::try_from` и `teeth >= 3`;
     - строгий разбор `pressure_angle_deg`/`pressure_angle` (`parse_opt_f64_aliases_strict`, дефолт `20.0` при создании и сохранение существующего значения при модификации для `None`/`null`) с проверкой `0.0 < pressure_angle_deg < 90.0`;
     - строгий разбор `face_width`/`width`/`b` (`parse_opt_f64_aliases_strict`) с проверкой `face_width > 1e-9` м;
     - строгий разбор `bore_radius`, `bore_diameter`, `keyway_width`, `keyway_depth`, `hub_diameter`, `hub_length` через `parse_opt_nonneg_f64_strict` (с проверкой затенённых алиасов `bore_radius`/`bore_diameter`).

2. **Схема инструментов и документация (`crates/mcp-cad-server/src/tools/mod.rs`, `docs/MCP_API_REFERENCE.md`)**:
   - В `crates/mcp-cad-server/src/tools/mod.rs` уточнены описания `teeth` (`>= 3`), `pressure_angle_deg` (`(0.0, 90.0)`), `module` / `face_width` (`> 0`) в `add_feature_primitive` и список типичных причин `INVALID_ARGUMENT` в `modify_feature`.
   - В `docs/MCP_API_REFERENCE.md` (§4 `add_feature_primitive` и §6 `modify_feature`) задокументированы допустимые диапазоны параметров `spur_gear`.

3. **Unit- и JSON-RPC контрактные тесты (`cad.rs`, `mcp_contract_tests.rs`)**:
   - В `crates/mcp-cad-server/src/tools/cad.rs` добавлен unit-тест `test_p5_t110_spur_gear_add_and_modify_strict_types_and_ranges`, проверяющий отказ с `ErrorBody.code == "INVALID_ARGUMENT"` и ожидаемым `param` для граничных/отрицательных/нечисловых значений и затенённых алиасов, неизменность DAG и `part.revision` при ошибке, а также сохранение/обновление значений при `null` и валидных переопределениях.
   - В `crates/mcp-cad-server/tests/mcp_contract_tests.rs` добавлен сквозной JSON-RPC тест `test_mcp_p5_t110_spur_gear_add_and_modify_strict_validation`.

---

## 3. Выявленные сопутствующие проблемы (заведены в `TASKS.md`)

- **`P5-T126 [S]`**: В `crates/mcp-cad-core/src/primitives.rs:2345` (`create_spur_gear_with_settings`) условие диапазона угла зацепления задано как `pressure_angle_deg > 0.0 && pressure_angle_deg < 89.0`, из-за чего граничные значения `[89.0, 90.0)`, проходящие валидацию `(0.0, 90.0)` в `cad.rs` (`add_feature_primitive`, `modify_feature`, `check_gear_strength`), молча подменяются на `20.0°` при генерации геометрии.

---

## 4. Верификация

- `cargo test -p mcp-cad-server --lib --no-fail-fast`: **102/102 PASS** (`0 failed`).
- `cargo test -p mcp-cad-server --test mcp_contract_tests --no-fail-fast`: **74/74 PASS** (`0 failed`).
- `cargo clippy -p mcp-cad-server --all-targets -- -D warnings`: **0** предупреждений и **0** ошибок (exit code `0`).
- `npx --yes tsx --test --test-name-pattern="verifies P5-T52|verifies P5-T83" src/cad/cad_engine.test.ts`: **2/2 PASS** (`0 failed`, выполняется после обновления документации).
