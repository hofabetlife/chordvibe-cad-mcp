# Отчёт по задаче P5-T55: Устранение предсуществующих предупреждений `cargo clippy -p mcp-cad-fea --all-targets` (`contact.rs`, `dynamics.rs`, `sparse_solver.rs`)

**Статус:** ✅ Выполнено  
**Дата:** 30.11.2026  

---

## 1. Описание проблемы
При прогоне `cargo clippy -p mcp-cad-fea --all-targets` в `P5-T21` (на `rustc 1.91.1`) в крейте `mcp-cad-fea` были зафиксированы предсуществующие предупреждения, блокирующие строгий гейт CI (`cargo clippy --workspace --all-targets -- -D warnings`).

При фактическом прогоне `cargo clippy -p mcp-cad-fea --all-targets` перед правками `P5-T55` обнаружено **`15` активных предупреждений** (из `16` исходных в `P5-T21` два `clippy::needless_borrow` в `dynamics.rs` были устранены ранее в `P5-T23`, но в том же `P5-T23` добавился ручной `impl Default` для `InitialContactOverlapMode`, вызывающий `clippy::derivable_impls`):
1. **`crates/mcp-cad-fea/src/contact.rs`**: `clippy::too_many_arguments` (`9/7`) в `DeformedSurfaceMesh::closest_point_signed_self_contact`.
2. **`crates/mcp-cad-fea/src/dynamics.rs`** (`6` предупреждений):
   - `clippy::derivable_impls` на ручном `impl Default for InitialContactOverlapMode`;
   - `clippy::needless_range_loop` при расчёте узлового поля фон Мизеса (`nodal_von_mises_pa`) и в `AndersonAccelerator::step`;
   - `clippy::too_many_arguments` (`8/7`) в `SavedLsState::save_with_dy`;
   - два `clippy::if_same_then_else`: вычисление `pass_weight` (`if is_self_contact { 0.5 } else if *symmetric { 0.5 } else { 1.0 }`) и `let max_reuse = if is_stale_prev_step { 8 } else { 8 };` в цикле Ньютона.
3. **`crates/mcp-cad-fea/src/sparse_solver.rs`** (`8` предупреждений `clippy::needless_range_loop`): в `build_supernodes` (построение графа смежности, инициализация `u_cols0`, обход столбцов `upper_col_row`, заполнение `col_to_orig_snode`, обход уровней `meta`, построение `child_map`) и в векторном обновлении итерации PCG.

---

## 2. Реализованное решение
Все `15` предупреждений устранены идиоматическим рефакторингом без единого подавления `#[allow(...)]`:

1. **[`crates/mcp-cad-fea/src/contact.rs`](../../crates/mcp-cad-fea/src/contact.rs)** и **[`crates/mcp-cad-fea/src/lib.rs`](../../crates/mcp-cad-fea/src/lib.rs)**:
   - Введена публичная структура параметров самоконтакта `SelfContactSearchParams` (`max_search_dist`, `min_ref_dist`, `max_normal_dot`, `contact.rs:439`), реэкспортированная из `lib.rs`.
   - Сигнатура `DeformedSurfaceMesh::closest_point_signed_self_contact` (`contact.rs:1135`) сгруппирована с `9` до `7` аргументов за счёт передачи `params: SelfContactSearchParams`.
2. **[`crates/mcp-cad-fea/src/dynamics.rs`](../../crates/mcp-cad-fea/src/dynamics.rs)**:
   - Обновлены все `4` точки вызова `closest_point_signed_self_contact` (`dynamics.rs:3738, 3850, 4314, 4349`) под `SelfContactSearchParams`.
   - `InitialContactOverlapMode` (`dynamics.rs:121`): ручной `impl Default` заменён на `#[derive(..., Default)]` с `#[default]` на варианте `Offset`.
   - Заменены два `needless_range_loop`: `nodal_von_mises_pa.iter_mut().enumerate()` (`dynamics.rs:1993`) и `gamma.iter().zip(self.dg_hist.iter()).take(m_cap)` в `AndersonAccelerator::step` (`dynamics.rs:2229`).
   - Введена внутренняя структура `TrialKinematicsRef<'a>` (`dynamics.rs:2629`) и вспомогательный метод `copy_trials_from`, сократившие сигнатуры `SavedLsState::copy_from_trials` (`dynamics.rs:2651`) и `SavedLsState::save_with_dy` (`dynamics.rs:2685`, с `8` до `3` аргументов) и обновлённые в точках вызова.
   - Упрощено выражение `pass_weight` (`dynamics.rs:4259`): `if is_self_contact || *symmetric { 0.5 } else { 1.0 }` с поясняющим комментарием о симметричном разделении вклада пары.
   - **Анализ ветки `is_stale_prev_step` (`dynamics.rs:6437`)**: проверено намерение выражения `let max_reuse = if is_stale_prev_step { 8 } else { 8 };`. Выяснено, что повторное использование устаревшего фактора `LDL^T` с предыдущего шага (`last_ldlt_age >= 1`) уже строго и раздельно ограничивается более жёстким критерием сжатия невязки `contraction_ok` (`r_norm <= 0.72 * prev_r_norm` либо `rel_res <= 5e-4 && r_norm <= 0.90 * prev_r_norm`), поэтому верхний предел повторных применений намеренно единый (`8`). Ветвление заменено на именованную константу `const MAX_CACHED_LDLT_REUSE: usize = 8;` с явным комментарием, сохраняя точное численное и скоростное поведение решателя.
3. **[`crates/mcp-cad-fea/src/sparse_solver.rs`](../../crates/mcp-cad-fea/src/sparse_solver.rs)**:
   - Все `8` циклов `needless_range_loop` переписаны на идиоматические итераторы и срезы (`var_adj.iter().enumerate()` на `239`, `u_cols0.iter().enumerate()` на `431`, срезы `&upper_col_row[...]` на `565`/`593`, `col_to_orig_snode[start..start + w].fill(s_id)` на `674`, `&meta[level_start[lv]..level_start[lv + 1]]` на `726`, `rows_i[q0..q].iter().enumerate()` на `761` и четырёхпоточный `zip` в PCG на `1962`).

---

## 3. Выявленные сопутствующие проблемы (добавлены в `TASKS.md`)
- **`P5-T102 [S]`**: При рефакторинге `DeformedSurfaceMesh::closest_point_signed_self_contact` (`crates/mcp-cad-fea/src/contact.rs:1135`) и ветки `is_self_contact` (`body_a == body_b`) в `crates/mcp-cad-fea/src/dynamics.rs` обнаружено, что данный код не покрыт ни одним не-`#[ignore]` unit- или интеграционным тестом в `mcp-cad-fea` (`contact.rs` не содержит `mod tests`, а тесты `spring_benchmark.rs` помечены `#[ignore]` и не проверяют `DeformablePair` самоконтакта).

---

## 4. Результаты проверок и тестов
- `cargo clippy -p mcp-cad-fea --all-targets -- -D warnings` (`rustc 1.91.1`): **PASS (код выхода `0`, `0` предупреждений, `0` ошибок)**.
- `cargo clippy --workspace --all-targets --message-format=short`: **`0` предупреждений** в `mcp-cad-core`, `mcp-cad-physics`, `mcp-cad-fea`, `mcp-cad-viewer` (во всём workspace остаётся только `1` предсуществующее предупреждение `clippy::type_complexity` в `crates/mcp-cad-server/src/tools/coupled_sim.rs:1362`, уже отслеживаемое в `P5-T61`).
- Полный прогон всех `81` не-`#[ignore]` тестов `mcp-cad-fea` (**81/81 PASS**, `0 failed`):
  - `cargo test -p mcp-cad-fea --lib`: **32/32 PASS**;
  - `cargo test -p mcp-cad-fea --test dynamic_hht_tests`: **9/9 PASS**;
  - `cargo test -p mcp-cad-fea --test deformable_contact_tests`: **5/5 PASS**;
  - `cargo test -p mcp-cad-fea --test nonlinear_elastoplastic_tests`: **4/4 PASS**;
  - `cargo test -p mcp-cad-fea --test fea_tests`: **14/14 PASS**;
  - `cargo test -p mcp-cad-fea --test local_fracture_tests`: **8/8 PASS**;
  - `cargo test -p mcp-cad-fea --test phase5_verification_suite`: **6/6 PASS**;
  - `cargo test -p mcp-cad-fea --test fea_benchmarks`: **3/3 PASS**;
  - `cargo test -p mcp-cad-fea --doc`: **0 passed; 0 failed**.
- Проверка ссылок документации и TypeScript-тестов (`npm test`): **166/166 PASS** (`0 failed`, включая `verifies P5-T52`), `npm run lint` & `npm run build`: **PASS**.
