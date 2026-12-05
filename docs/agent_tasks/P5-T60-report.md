# Отчёт по задаче P5-T60: Строгая валидация типов ненулевых (`!is_null()`) опциональных параметров Фазы 5 и `name` в Rust `define_material`

**Статус:** ✅ ВЫПОЛНЕНО  
**Дата:** 02.12.2026  
**Компоненты:** `crates/mcp-cad-server/src/tools/cad.rs`, `crates/mcp-cad-server/tests/mcp_contract_tests.rs`

---

## 1. Контекст и постановка проблемы

В обработчике `tools::cad::define_material` (`crates/mcp-cad-server/src/tools/cad.rs`) опциональные поля `name`, `failure_mode`, `ultimate_strength_pa`, `ultimate_strength_mpa`, `hardening_modulus_pa`, `hardening_modulus_gpa`, `fracture_strain`, `fracture_energy_j_m2` и `friction_coeff` извлекались через `args.get(...).and_then(|v| v.as_f64())` / `.as_str()`.  
Из-за этого передача ненулевого значения неверного JSON-типа (например, `failure_mode: 123`, `name: 123`, `hardening_modulus_gpa: "abc"`, `fracture_strain: true`, `friction_coeff: {}`) молча игнорировалась и заменялась значением по умолчанию вместо возврата `ServerError::InvalidArgument`. Кроме того, пустое/пробельное строковое `name` могло регистрировать невалидный псевдоним материала в `state.materials` в обход `Material::validate()`.

---

## 2. Выполненные изменения

1. **Строгие вспомогательные парсеры в `crates/mcp-cad-server/src/tools/cad.rs`**:
   - Добавлены `parse_opt_f64_strict(args, field)` и `parse_opt_str_strict(args, field)`:
     - при отсутствии ключа или явном `Value::Null` возвращают `Ok(None)` (сохраняя обратную совместимость фолбэка к значениям по умолчанию);
     - при наличии ненулевого значения несоответствующего типа (или нечислового/неконечного `f64`) возвращают `Err(ServerError::InvalidArgument("Invalid '<field>': ..."))`, что маршрутизируется в `ErrorEnvelope` с `code == "INVALID_ARGUMENT"` и `param == Some("<field>")`.

2. **Обновление `cad::define_material` (`crates/mcp-cad-server/src/tools/cad.rs`)**:
   - `name`: проверяется через `parse_opt_str_strict`; пустые и состоящие только из пробелов строки отклоняются с `InvalidArgument("Invalid 'name': cannot be empty")`, валидное значение обрезается по краям (`trim()`).
   - `failure_mode`: проверяется через `parse_opt_str_strict`, ошибки разбора `FailureMode::parse` оборачиваются с указанием `'failure_mode'` для точного заполнения `ErrorBody.param`.
   - Парные алиасы `ultimate_strength_pa`/`ultimate_strength_mpa` и `hardening_modulus_pa`/`hardening_modulus_gpa`: оба поля пары строго разбираются через `parse_opt_f64_strict` **до** применения приоритета `*_pa` → `*_mpa`/`*_gpa`, что исключает пропуск невалидного типа затенённого алиаса.
   - `fracture_strain`, `fracture_energy_j_m2`, `friction_coeff`: переведены на `parse_opt_f64_strict`.

3. **Тесты (`cad.rs` и `mcp_contract_tests.rs`)**:
   - Добавлен unit-тест `tools::cad::tests::test_p5_t60_define_material_strict_optional_parameter_types` (нестроковые/пустые `name` и `failure_mode`, нечисловые ненулевые значения всех 7 числовых параметров Фазы 5, затенённые алиасы с невалидным типом, отсутствие мутации `state.materials` при ошибке, фолбэк при явном `null`).
   - Расширен JSON-RPC контрактный тест `test_mcp_define_material` в `crates/mcp-cad-server/tests/mcp_contract_tests.rs` (проверки `ErrorEnvelope.error.code == "INVALID_ARGUMENT"` и `param`, отсутствие регистрации материала при отказе, успешная регистрация при явных `null`).

4. **Документация**:
   - В `docs/MCP_API_REFERENCE.md` (§25 `define_material`) уточнена строгая проверка JSON-типов ненулевых опциональных параметров.

---

## 3. Верификация и выявленные проблемы

- `cargo test -p mcp-cad-server --lib --no-fail-fast`: **92/92 PASS** (`0 failed`, включая `test_p5_t60_define_material_strict_optional_parameter_types`).
- `cargo test -p mcp-cad-server --test mcp_contract_tests --no-fail-fast`: **68/68 PASS** (`0 failed`, включая расширенный `test_mcp_define_material`).
- `cargo clippy -p mcp-cad-server --all-targets --no-deps`: **0** предупреждений в изменённом коде (`define_material`, `mcp_contract_tests.rs`).
  - Выявлены 2 предсуществующих предупреждения `clippy` в ранее добавленном коде скульптинга в `crates/mcp-cad-server/src/tools/cad.rs` (`4708`: `clippy::manual_range_contains`; `7740`: `clippy::unnecessary_mut_passed` в тесте) — заведены в `TASKS.md` как **`P5-T107`**.
  - Выявлен пробел TS-паритета в `src/cad/materials.ts` и `src/cad/mcp_dispatcher.ts` (для `name` и оставшихся параметров Фазы 5 в `normalizeMaterialSpec` / `define_material` используется мягкое приведение `Number(...)` / `String(...)`, допускающее `""` → `0`, `true` → `1` и нестроковое `name`) — заведено в `TASKS.md` как **`P5-T108`**.
