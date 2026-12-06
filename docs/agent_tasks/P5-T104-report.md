# Отчёт по задаче P5-T104: Проброс опций `FractureTopologyMode::FaceSplitting` и телеметрии самоконтакта трещин в `bake_coupled_simulation` и `query_simulation_frame`

**Статус:** ✅ ВЫПОЛНЕНО  
**Дата:** 06.12.2026  
**Компоненты:** `crates/mcp-cad-server/src/tools/coupled_sim.rs`, `crates/mcp-cad-server/src/tools/mod.rs`, `docs/MCP_API_REFERENCE.md`, `crates/mcp-cad-server/tests/mcp_contract_tests.rs`, `src/cad/cad_engine.test.ts`

---

## 1. Контекст и постановка проблемы

В рамках задачи `P5-T57` решатель `mcp-cad-fea` (`HhtOptions`, `DynamicBodyFrame`, `DynamicHhtReport` в `crates/mcp-cad-fea/src/dynamics.rs`) получил поддержку топологического режима разрушения `FractureTopologyMode::FaceSplitting` для сеток `TET4`/`TET10` с односторонним Augmented Lagrangian самоконтактом берегов трещин:
- опции `fracture_topology_mode` (`ElementErosion` | `FaceSplitting`), `face_split_normal_alignment` (`[0.0, 1.0]`, по умолчанию `0.35`), `crack_max_penetration_tol` (`> 0`, по умолчанию `1e-5` м) и `crack_self_contact_friction` (`>= 0`, по умолчанию `0.0`);
- сводные поля `total_split_faces` и `max_crack_self_penetration_m` в `DynamicHhtReport`;
- покадровые поля `split_face_count`, `max_crack_self_penetration_m` и `crack_self_contact_force_n` в `DynamicBodyFrame`.

Однако MCP-инструменты `bake_coupled_simulation` и `query_simulation_frame` (`crates/mcp-cad-server/src/tools/coupled_sim.rs`, `crates/mcp-cad-server/src/tools/mod.rs`) и справочник `docs/MCP_API_REFERENCE.md` (§42, §43) использовали только `HhtOptions::default()` (`ElementErosion`), не принимали новые параметры и не возвращали телеметрию расщепления/самоконтакта трещин.

---

## 2. Выполненные изменения

1. **Разбор, строгая валидация и маппинг опций `FaceSplitting` (`crates/mcp-cad-server/src/tools/coupled_sim.rs`)**:
   - Импортирован `FractureTopologyMode` из `mcp_cad_fea::fracture`.
   - В `prepare_coupled_bake_from_parts_with_physics` добавлен строгий разбор:
     - `fracture_topology_mode` через `parse_opt_str`: `None`/`Value::Null` → `ElementErosion`, регистронезависимые `"element_erosion"` / `"face_splitting"`, нестроковые/неизвестные значения отклоняются с `ServerError::InvalidArgument` (`INVALID_ARGUMENT`, `param: "fracture_topology_mode"`);
     - `face_split_normal_alignment` через `parse_opt_f64`: проверяется диапазон `[0.0, 1.0]` (`INVALID_ARGUMENT`, `param: "face_split_normal_alignment"`);
     - `crack_max_penetration_tol` через `parse_opt_f64`: проверяется `> 0.0` и масштабируется по активной единице длины `tol_scale = unit.to_meters_factor()` (`mm` → м, `m` → м; `INVALID_ARGUMENT`, `param: "crack_max_penetration_tol"`);
     - `crack_self_contact_friction` через `parse_opt_f64`: проверяется `>= 0.0` (`INVALID_ARGUMENT`, `param: "crack_self_contact_friction"`).
2. **Проброс сводной и покадровой телеметрии `FaceSplitting` (`crates/mcp-cad-server/src/tools/coupled_sim.rs`)**:
   - В `BakedPartFrame` и `convert_snapshot_to_cache` добавлены `split_face_count`, `max_crack_self_penetration_m` и `crack_self_contact_force_n` (с `#[serde(default)]`).
   - В `BakedSimulationRecord`, `IncrementalBakeBuilder::{new, push_frame, apply_report_metadata}` и `format_baked_summary_json` проброшены `fracture_topology_mode` (через helper `fracture_topology_mode_str`), `total_split_faces` и `max_crack_self_penetration_m`.
   - В `query_cached_frame_from_manager` добавлены `fracture_topology_mode` на верхнем уровне кадра и `split_face_count`, `max_crack_self_penetration_m`, `crack_self_contact_force_n` в каждый элемент `parts[]` (при обоих значениях `include_mesh_fields`).
3. **Синхронизация JSON-схемы MCP (`crates/mcp-cad-server/src/tools/mod.rs`)**:
   - В `bake_coupled_simulation` добавлены 4 свойства (`fracture_topology_mode`, `face_split_normal_alignment`, `crack_max_penetration_tol`, `crack_self_contact_friction`) с явными единицами измерения (`length_unit` / `mm` / `m` и `dimensionless`) и обновлены `Units:` / `Common errors:`.
   - В `description` инструмента `query_simulation_frame` задокументированы `fracture_topology_mode`, `split_face_count`, `max_crack_self_penetration_m` (`m`) и `crack_self_contact_force_n` (`N`).
4. **Документация и контрактные тесты (`docs/MCP_API_REFERENCE.md`, `coupled_sim.rs`, `mcp_contract_tests.rs`, `src/cad/cad_engine.test.ts`)**:
   - Обновлены разделы `### 42. bake_coupled_simulation` (35 входных параметров и сводные выходные поля) и `### 43. query_simulation_frame` (описание и раздел `#### Выходные поля`) в `docs/MCP_API_REFERENCE.md`.
   - В `coupled_sim::tests` добавлены unit-тесты `test_p5_t104_face_splitting_options_parsing_and_validation` и `test_p5_t104_face_splitting_telemetry_in_summary_and_frame`.
   - В `crates/mcp-cad-server/tests/mcp_contract_tests.rs` добавлен сквозной JSON-RPC тест `test_mcp_p5_t104_face_splitting_options_and_telemetry_contract`, проверяющий `tools/list`, отклонение невалидных значений через `ErrorEnvelope` (`INVALID_ARGUMENT` с точным `param`), запуск `bake_coupled_simulation` в режиме `"face_splitting"` с реальным расщеплением граней (`total_split_faces > 0`, отсутствие `element_erosion`) и выдачу телеметрии в `query_simulation_frame` (`eroded_element_count == 0`, `split_face_count > 0`, `max_crack_self_penetration_m`, `crack_self_contact_force_n`).
   - В `src/cad/cad_engine.test.ts` обновлён контрактный тест `verifies P5-T39` (ожидание 35 свойств `bake_coupled_simulation` и проверка 4 новых строк в `docs/MCP_API_REFERENCE.md` §42).

---

## 3. Выявленные сопутствующие проблемы (заведены в `TASKS.md`)

- **`P5-T123 [S]`**: При работе `bake_coupled_simulation` в режиме `fracture_topology_mode: "face_splitting"` с параметрами `CoupledAccuracyLevel::default_hht_options` (`rayleigh_mass_alpha = 0.0`, `rayleigh_stiffness_beta = 0.0`) после первичного расщепления граней на шагах с активным внешним циклом Augmented Lagrangian самоконтакта трещины (`al_iter >= 1`, например при разгрузке/смыкании берегов) итерации Ньютона–Рафсона могут останавливаться с `SolverConvergenceFailed` (остаточная невязка `~8.77e-4..2.58e-3` при допуске `5e-5`), тогда как прямой тест `test_p5_t57` в `mcp-cad-fea` сходится с явным демпфированием `rayleigh_mass_alpha = 60.0`, `rayleigh_stiffness_beta = 2e-5`.

---

## 4. Верификация

- `cargo test -p mcp-cad-server --lib --no-fail-fast`: **101/101 PASS** (`0 failed`, включая `test_p5_t104_face_splitting_options_parsing_and_validation`, `test_p5_t104_face_splitting_telemetry_in_summary_and_frame` и `test_p5_t6_mcp_tool_registry_contract_45_tools`).
- `cargo test -p mcp-cad-server --test mcp_contract_tests`: **73/73 PASS** (`0 failed`, включая `test_mcp_p5_t104_face_splitting_options_and_telemetry_contract`).
- `cargo clippy -p mcp-cad-server --all-targets`: **0** новых предупреждений (сохраняются только предсуществующие `P5-T107` в `crates/mcp-cad-server/src/tools/cad.rs:4868,7900` и `P5-T109` в `crates/mcp-cad-core/src/sculpt_dyntopo.rs:1219`).
- `npx --yes tsx --test --test-name-pattern="verifies P5-T39|verifies P5-T52|verifies P5-T83" src/cad/cad_engine.test.ts`: **3/3 PASS** (`0 failed`).
