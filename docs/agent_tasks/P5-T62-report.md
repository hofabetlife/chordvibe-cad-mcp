# Отчёт по задаче P5-T62: Строгая валидация типов и диапазонов параметров в Rust `check_gear_strength`

**Статус:** ✅ ВЫПОЛНЕНО  
**Дата:** 02.12.2026  
**Компоненты:** `crates/mcp-cad-server/src/tools/cad.rs`, `crates/mcp-cad-server/src/error.rs`, `crates/mcp-cad-server/src/tools/mod.rs`, `crates/mcp-cad-server/tests/mcp_contract_tests.rs`, `docs/MCP_API_REFERENCE.md`

---

## 1. Контекст и постановка проблемы

При аудите `cad::check_gear_strength` в задаче `P5-T25` были выявлены три группы контрактных дефектов:
1. Отрицательный крутящий момент `torque < 0` проходил проверку `torque_nm.abs() <= 1e-12`, что приводило к отрицательным `tangential_force_n`, `bending_stress_mpa`, `bending_safety_factor` и молчаливому обнулению `contact_stress_mpa = 0.0` в `gear_strength.rs:212`.
2. Не проверялись физические диапазоны `allowable_bending_stress_mpa > 0`, `allowable_contact_stress_mpa > 0`, `mating_teeth >= 3` (`mating_teeth: 0` обнулял контактное напряжение) и `0 < pressure_angle_deg < 90`.
3. Нечисловые/нецелые ненулевые значения опциональных полей и алиасов (`module`, `teeth`, `face_width`, `torque`, `power_watts`, `power_kw`, `speed_rpm`, `pressure_angle_deg`, `allowable_bending_stress_mpa`, `allowable_contact_stress_mpa`, `yield_strength_mpa`, `youngs_modulus_gpa`, `poissons_ratio`, `mating_teeth`, `part_id`, `material`, `mating_material`), а также неизвестные или пустые строки `manufacturing_method` молча игнорировались или приводились к значению по умолчанию вместо возврата `ServerError::InvalidArgument`.

Дополнительно в ходе тестирования выявлен конфликт маршрутизации ошибок в `crates/mcp-cad-server/src/error.rs`: правило `if msg.contains("angle_deg")` (предназначенное для `revolve`) перехватывало сообщения о `pressure_angle_deg`, подменяя `ErrorBody.param` на `"angle_deg"` вместо `"pressure_angle_deg"`.

---

## 2. Выполненные изменения

1. **Строгие парсеры и валидация в `crates/mcp-cad-server/src/tools/cad.rs`**:
   - Добавлены `parse_opt_f64_aliases_strict`, `parse_opt_u64_strict`, `parse_opt_u64_aliases_strict`, `parse_opt_str_aliases_strict` и `parse_gear_manufacturing_method` (включая проверку всех затенённых алиасов, чтобы невалидный алиас не мог быть пропущен).
   - В `check_gear_strength` переведены на строгий разбор `part_id`, `module`/`m`, `teeth`/`z`/`tooth_count`, `face_width`/`b`/`width`, `pressure_angle_deg`/`pressure_angle`/`alpha`, `speed_rpm`/`rotational_speed_rpm`/`rpm`/`n`, `torque`/`torque_nm`/`t`, `power_watts`/`power_w`/`power`, `power_kw`, `manufacturing_method`/`manufacturing_process`/`quality`/`finish`, `material`, `allowable_bending_stress_mpa`/`allowable_bending_mpa`, `yield_strength_mpa`, `youngs_modulus_gpa`/`young_modulus_gpa`, `poissons_ratio`/`poisson_ratio`, `mating_teeth`/`mating_z`/`pinion_teeth`/`gear_teeth`, `mating_material` и `allowable_contact_stress_mpa`/`allowable_contact_mpa`.
   - Зафиксирована единая политика для `torque`: неположительные значения (`<= 1e-12`, включая `0.0` и `< 0.0`, а также неположительные `power_watts`/`power_kw`) отклоняются с `INVALID_ARGUMENT`.
   - Добавлены проверки диапазонов: `0.0 < pressure_angle_deg < 90.0`, `mating_teeth >= 3`, `allowable_bending_stress_mpa > 0`, `allowable_contact_stress_mpa > 0`, непустые `part_id`/`material`/`mating_material` и отклонение неизвестных/пустых `manufacturing_method` (при сохранении фолбэка на дефолты для `null` или отсутствующих опциональных полей).

2. **Исправление маршрутизации `pressure_angle_deg` в `crates/mcp-cad-server/src/error.rs`**:
   - Условие для `revolve` ограничено `!msg.contains("pressure_angle_deg")`, чтобы ошибки `pressure_angle_deg` корректно получали `param = "pressure_angle_deg"`.

3. **Схема и документация (`crates/mcp-cad-server/src/tools/mod.rs`, `docs/MCP_API_REFERENCE.md`)**:
   - В `mod.rs` (`check_gear_strength`) и `docs/MCP_API_REFERENCE.md` (§37) уточнены диапазоны `torque > 0`, `power_watts/power_kw > 0`, `pressure_angle_deg` в `(0.0, 90.0)`, `mating_teeth >= 3`, `allowable_bending_stress_mpa > 0`, `allowable_contact_stress_mpa > 0` и строгий отказ неизвестного `manufacturing_method`.

4. **Тесты (`cad.rs`, `error.rs`, `mcp_contract_tests.rs`)**:
   - Добавлен unit-тест `tools::cad::tests::test_p5_t62_check_gear_strength_strict_types_and_ranges` (25 кейсов диапазонов, 4 кейса неположительной мощности, нечисловые/нецелые/нестроковые типы по всем параметрам, затенённый невалидный алиас и явный `null`-фолбэк).
   - Расширен `error::tests::test_to_error_body_revolve_angle_deg` проверкой `param == "pressure_angle_deg"`.
   - Расширен JSON-RPC контрактный тест `test_mcp_p3_t8_check_gear_strength_contract` 18 невалидными вызовами с проверкой `ErrorEnvelope.error.code == "INVALID_ARGUMENT"` и `param`.

---

## 3. Верификация и выявленные проблемы

- `cargo test -p mcp-cad-server --lib --no-fail-fast`: **93/93 PASS** (`0 failed`).
- `cargo test -p mcp-cad-server --test mcp_contract_tests --no-fail-fast`: **68/68 PASS** (`0 failed`).
- `cargo clippy -p mcp-cad-server --all-targets --no-deps`: **0** предупреждений в изменённом коде (`check_gear_strength`, `error.rs`, `mod.rs`, `mcp_contract_tests.rs`); в `mcp-cad-server` сохраняются только 2 предсуществующих предупреждения скульптинга в `cad.rs` (`P5-T107`).
- Целевая проверка паритета документации `npx --yes tsx --test --test-name-pattern="P5-T25|P5-T40|P5-T52" src/cad/cad_engine.test.ts`: **3/3 PASS** (`P5-T32` имеет предсуществующее падение счётчика `45 !== 43`, уже заведённое как `P5-T105`).
- **Выявленная сопутствующая проблема (добавлена в `TASKS.md` как `P5-T110`)**: в `add_feature_primitive` (`"spur_gear"`) и `modify_feature` (`AddSpurGear`) в `crates/mcp-cad-server/src/tools/cad.rs` параметры `pressure_angle_deg`, `module`, `teeth`, `face_width` и опциональные размеры ступицы/шпоночного паза по-прежнему используют мягкий `.and_then(|v| v.as_f64())`/`.as_u64()` и не валидируют `0.0 < pressure_angle_deg < 90.0` (из-за чего `primitives.rs` молча подменяет угол на `20.0°` вне `(0, 89)`).
