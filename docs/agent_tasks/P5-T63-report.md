# Отчёт по задаче P5-T63: Пропуск отключённых узлов `AddSpurGear` в `check_gear_strength` и динамическое допущение $K_v$ в `GearStrengthReport::assumptions`

**Статус:** ✅ ВЫПОЛНЕНО  
**Дата:** 02.12.2026  
**Компоненты:** `crates/mcp-cad-core/src/gear_strength.rs`, `crates/mcp-cad-server/src/tools/cad.rs`, `docs/MCP_API_REFERENCE.md`

---

## 1. Контекст и постановка проблемы

При аудите `check_gear_strength` и `evaluate_gear_strength` в задаче `P5-T25` были выявлены два дефекта:
1. В `crates/mcp-cad-server/src/tools/cad.rs` цикл `for node in &part.dag.nodes` при извлечении геометрических параметров из `FeatureOp::AddSpurGear` не проверял флаг `node.enabled`, из-за чего отключённый узел шестерни в DAG мог подставлять неактуальные значения `module`, `teeth`, `face_width` и `pressure_angle_deg`.
2. В `crates/mcp-cad-core/src/gear_strength.rs` строка допущения коэффициента Барта $K_v$ в `GearStrengthReport::assumptions` была зашита константой `"Barth dynamic velocity factor Kv assumes commercially cut/milled spur gears in SI units: Kv = (6.1 + V) / 6.1."` даже при `GearManufacturingMethod::PrecisionGround` (`(15.2 + V) / 15.2`) или `GearManufacturingMethod::Static` (`Kv = 1.0`).

---

## 2. Выполненные изменения

1. **Динамический текст допущения $K_v$ в `crates/mcp-cad-core/src/gear_strength.rs`**:
   - В `evaluate_gear_strength` строка `kv_assumption` формируется по фактическому `params.manufacturing_method`, наличию `params.speed_rpm` и значению `v_m_s`:
     - `GearManufacturingMethod::Static` → `"Barth dynamic velocity factor Kv assumes quasi-static/low-speed loading: Kv = 1.0."`;
     - `GearManufacturingMethod::CommercialCut` → формула `Kv = (6.1 + V) / 6.1` (с явной фиксацией `Kv = 1.0` при отсутствии `speed_rpm` или `V = 0 m/s`);
     - `GearManufacturingMethod::PrecisionGround` → формула `Kv = (15.2 + V) / 15.2` (с явной фиксацией `Kv = 1.0` при отсутствии `speed_rpm` или `V = 0 m/s`).
   - Добавлен unit-тест `gear_strength::tests::test_p5_t63_dynamic_kv_assumptions_text`, проверяющий все режимы (`CommercialCut`, `PrecisionGround`, `Static`, опущенный `speed_rpm` и `speed_rpm = 0.0`).

2. **Пропуск отключённых узлов в `crates/mcp-cad-server/src/tools/cad.rs`**:
   - В `cad::check_gear_strength` добавлена проверка `if !node.enabled { continue; }` перед сопоставлением `FeatureOp::AddSpurGear`.
   - Добавлен unit-тест `tools::cad::tests::test_p5_t63_check_gear_strength_skips_disabled_dag_nodes_and_dynamic_kv_assumptions`, проверяющий:
     - пропуск отключённого первого узла `AddSpurGear` и выбор следующего активного узла с его параметрами;
     - отказ (`INVALID_ARGUMENT`, `param = "module"`) при отключении всех узлов `AddSpurGear` без явных геометрических аргументов;
     - работу с явными параметрами и наследование материала детали при отключённых узлах, а также динамические строки `assumptions` для `precision_ground` и `static`.

3. **Синхронизация документации (`docs/MCP_API_REFERENCE.md`)**:
   - В разделе `### 37. check_gear_strength` приведён в соответствие пример ответа для запроса с `"manufacturing_method": "static"` (`"Barth dynamic velocity factor Kv assumes quasi-static/low-speed loading: Kv = 1.0."`).

---

## 3. Верификация

- `cargo test -p mcp-cad-core --no-fail-fast`: **146/146 PASS** (`--lib`: **89/89**, `csg_invariants`: **10/10**, `dag_tests`: **16/16**, `primitive_invariants`: **25/25**, `tessellation_tests`: **6/6**).
- `cargo test -p mcp-cad-server --lib --no-fail-fast`: **94/94 PASS** (`0 failed`).
- `cargo test -p mcp-cad-server --test mcp_contract_tests --no-fail-fast`: **68/68 PASS** (`0 failed`).
- `cargo clippy -p mcp-cad-core -p mcp-cad-server --all-targets --no-deps`: **0** предупреждений в изменённом коде (`gear_strength.rs`, `cad.rs` в части `check_gear_strength`); сохраняются только предсуществующие предупреждения скульптинга (`P5-T107`, `P5-T109`).
- Целевая проверка документации `npx --yes tsx --test --test-name-pattern="P5-T25|P5-T40|P5-T52" src/cad/cad_engine.test.ts`: **3/3 PASS**.
