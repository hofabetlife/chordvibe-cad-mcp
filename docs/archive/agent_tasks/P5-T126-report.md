# Отчёт о выполнении задачи P5-T126: Согласование диапазона `pressure_angle_deg` (`< 90.0` вместо `< 89.0`) в `create_spur_gear_with_settings`

**Статус:** ✅ ВЫПОЛНЕНО  
**Дата:** 07.12.2026  
**Компоненты:** `crates/mcp-cad-core/src/primitives.rs`, `crates/mcp-cad-core/src/dag.rs`, `crates/mcp-cad-core/tests/dag_tests.rs`

---

## 1. Контекст и постановка проблемы

Серверный контракт (`crates/mcp-cad-server/src/tools/cad.rs`: `add_feature_primitive`, `modify_feature`, `check_gear_strength`) и [`docs/MCP_API_REFERENCE.md`](../MCP_API_REFERENCE.md) допускают угол зацепления `0.0 < pressure_angle_deg < 90.0`. Однако генератор меша `create_spur_gear_with_settings` ([`crates/mcp-cad-core/src/primitives.rs`](../../crates/mcp-cad-core/src/primitives.rs)) принимал только `pressure_angle_deg > 0.0 && pressure_angle_deg < 89.0`, а всё остальное молча заменял на `20.0°`. В результате значения из диапазона `[89.0, 90.0)` проходили валидацию сервера, но деталь строилась с профилем `20°`, а `check_gear_strength` считал прочность для заявленного угла — расхождение геометрии и расчёта.

Дополнительно ветка `AddSpurGear` в `FeatureTree::evaluate` ([`dag.rs`](../../crates/mcp-cad-core/src/dag.rs)) проверяла только конечность `pressure_angle_deg`, поэтому прямые пользователи ядра (минуя `cad.rs`) получали ту же молчаливую подмену для `0`, отрицательных значений и `>= 90`.

---

## 2. Выполненные изменения

1. **`create_spur_gear_with_settings`** — условие заменено на `pressure_angle_deg.is_finite() && pressure_angle_deg > 0.0 && pressure_angle_deg < 90.0`. Граничные углы (`89.0`, `89.5`, `89.99`) теперь используются как есть; проверено, что меш остаётся замкнутым многообразием (`validate_mesh(.., Some(0))` = `PASS`, положительный объём, конечные координаты) — существующие ограничения `theta_at_r` (`min_tip_half_angle`, `0.70·trough_half_angle`) удерживают профиль корректным при `tan α → ∞`. Защитный фолбэк `20°` прямого API примитива сохранён только для значений вне контракта.
2. **`FeatureTree::evaluate` (`AddSpurGear`)** — добавлен явный отказ `CadError::InvalidParameter("Spur gear parameter 'pressure_angle_deg' must be in range (0.0, 90.0) degrees, got …")` для значений вне `(0.0, 90.0)` вместо молчаливой подмены. Путь MCP не меняется: `cad.rs` отклоняет такие значения раньше с тем же диапазоном.
3. **Тесты**:
   - `primitives::tests::test_p5_t126_spur_gear_pressure_angle_upper_bound_matches_contract` — для `88.9`, `89.0`, `89.5`, `89.99` меш отличается от профиля `20°`, валиден и имеет положительный объём; для `0`, `-5`, `90`, `120`, `NaN`, `+∞` используется фолбэк `20°`. Без исправления тест падает (проверено временным откатом условия к `< 89.0`).
   - `tests/dag_tests.rs::test_p5_t126_dag_spur_gear_pressure_angle_contract_range` — `89.0`/`89.5` вычисляются в валидный меш, отличный по объёму от `20°`; `0`, `-5`, `90`, `95`, `NaN` отклоняются с `InvalidParameter`.
4. `docs/MCP_API_REFERENCE.md` уже описывает диапазон `(0.0, 90.0)` и не менялся. Обновлены `TASKS.md`, `CHANGELOG.md`, `PROJECT_CONTEXT.md` (§7.3).

---

## 3. Новые проблемы

- **`P5-T137`**: TS-ядро (`createSpurGearMesh` и ветка `spur_gear` в `evaluateFeatureTree`, `src/cad/primitives.ts`) не проверяет тип и диапазон `pressure_angle_deg` (`Number(p.pressure_angle_deg ?? p.pressure_angle ?? 20)`): значения `0`, `-10`, `90`, `120`, `NaN` молча порождают меш с иной геометрией без ошибки (проверено прямым вызовом `createSpurGearMesh`).

---

## 4. Верификация

- `cargo test -p mcp-cad-core`: **148/148 PASS** (`--lib` `90/90`, `csg_invariants` `10/10`, `dag_tests` `17/17`, `primitive_invariants` `25/25`, `tessellation_tests` `6/6`).
- `cargo test -p mcp-cad-server --lib`: **107/107 PASS**; `cargo test -p mcp-cad-server --test mcp_contract_tests`: **78/78 PASS**.
- `cargo clippy --workspace --all-targets -- -D warnings`: **0** предупреждений, exit code `0`.
- `npm test` (все **17** TS-сьютов, включая проверку ссылок `TASKS.md`; TS-код не менялся): **224/224 PASS** (`0 failed`).
