# Отчёт о выполнении задачи P5-T102: Unit- и интеграционные тесты самоконтакта (`closest_point_signed_self_contact` и `DeformablePair` с `body_a == body_b` в `HHT-α`)

**Статус:** ✅ ВЫПОЛНЕНО  
**Дата:** 06.12.2026  
**Компоненты:** `crates/mcp-cad-fea/src/contact.rs`, `crates/mcp-cad-fea/src/dynamics.rs`, `crates/mcp-cad-fea/tests/dynamic_hht_tests.rs`

---

## 1. Контекст и постановка проблемы

При рефакторинге в `P5-T55` было отмечено, что публичный метод `DeformedSurfaceMesh::closest_point_signed_self_contact` (`crates/mcp-cad-fea/src/contact.rs:1135`, принимающий `SelfContactSearchParams`) и ветки самоконтакта `is_self_contact` (`body_a == body_b`) в `detect_initial_contact_overlaps`, `decay_initial_contact_overlaps_after_step` и `evaluate_dynamic_contacts` (`crates/mcp-cad-fea/src/dynamics.rs`) не были покрыты ни одним не-`#[ignore]` unit- или интеграционным тестом в `mcp-cad-fea` (`contact.rs` не содержал модуля `tests`, а тесты `spring_benchmark.rs` помечены `#[ignore]`).

---

## 2. Выполненные изменения

1. **Unit-тесты `DeformedSurfaceMesh::closest_point_signed_self_contact` в `crates/mcp-cad-fea/src/contact.rs` (`#[cfg(test)] mod tests`)**:
   - Добавлен конструктор параметрического U-профиля `make_u_profile_tet4` и 2 unit-теста:
     - `test_p5_t102_self_contact_excludes_incident_and_filters_min_ref_dist`: проверяет возврат `None` на пустом BVH, гарантированный отсев смежных треугольников с вершиной `slave_nid` даже при `min_ref_dist = 0.0` (проекция идёт на противоположную стенку полки на 6 мм, а не на инцидентные треугольники с расстоянием 0), а также отсев ближних треугольников той же полки фильтром `min_ref_dist = 0.018` м.
     - `test_p5_t102_self_contact_normal_filter_and_u_profile_gap_sign`: проверяет положительный знак `signed_gap` (`+4` мм) при сближении полок U-профиля без пересечения, отрицательный знак `signed_gap` (`-2` мм) при взаимопроникновении, фильтр сонаправленных/строго ограниченных нормалей (`max_normal_dot`) и отсечение по `max_search_dist`.
2. **Unit-тест веток `is_self_contact` в `crates/mcp-cad-fea/src/dynamics.rs` (`mod tests`)**:
   - Добавлен тест `test_p5_t102_self_contact_overlap_decay_and_pass_weight_half`, напрямую проверяющий:
     - детектирование начального перекрытия (`0.2` мм) в `detect_initial_contact_overlaps` при `body_a == body_b == 0`;
     - монотонную очистку смещений `offsets` после расхождения полок в `decay_initial_contact_overlaps_after_step`;
     - точное равенство симметричного веса `pass_weight = 0.5` в `evaluate_dynamic_contacts` (`ratio = 0.500000000000` относительно однопроходного двутельного контакта `symmetric: false`, совпадение суммарных сил и контактной энергии с `symmetric: true`, а также соблюдение III закона Ньютона `net_res_y ≈ 0`).
3. **Быстрые не-`#[ignore]` интеграционные тесты `solve_dynamic_hht_coupled` в `crates/mcp-cad-fea/tests/dynamic_hht_tests.rs`**:
   - `test_p5_t102_dynamic_hht_u_profile_self_contact_prevents_interpenetration`: моделирует сжатие деформируемого U-профиля из `nylon_pa12` (`DeformablePair { body_a: 0, body_b: 0, ... }`) в `solve_dynamic_hht_coupled`, подтверждая предотвращение взаимопроникновения по сравнению с контрольным расчётом без контакта (`min_y_self > 0.0110` м при полке `y = 0.012` м против `min_y_no_contact < 0.009` м), активацию отталкивающей контактной силы (`> 100` Н) и ограничение проникновения (`< 0.8` мм).
   - `test_p5_t102_dynamic_hht_self_contact_symmetric_pass_weight_half`: сквозная проверка `solve_dynamic_hht_coupled` при плоском самоконтакте `body_a == body_b == 0` (`symmetric: false`) против двутельных контролей (`symmetric: true` и `symmetric: false`), подтверждающая симметричные встречные силы (`|up_self - down_self| / up_self < 1e-4`), совпадение с `symmetric: true` (`< 1%`) и отношение `~0.5` к однопроходной силе `symmetric: false`.

---

## 3. Сопутствующие наблюдения

- При проектировании теста отмечено, что если ширина полки по `Z` меньше `max_search` (`2.0 * h`), а зазор между полками превышает `min_self_ref_dist`, дефолтный радиус поиска может связать противоположные боковые `Z`-стенки двух полок. Для таких тонкостенных деталей достаточно либо ширины `> max_search`, либо явного `search_distance`. Это штатное поведение параметризации `SelfContactSearchParams`, отдельных дефектов в коде `contact.rs` / `dynamics.rs` не выявлено.
- При запуске `cargo clippy -p mcp-cad-fea --all-targets -- -D warnings` без `--no-deps` срабатывает только предсуществующее предупреждение `clippy::needless_range_loop` в зависимости `crates/mcp-cad-core/src/sculpt_dyntopo.rs:1219` (уже заведено как `P5-T109`). С `--no-deps` предупреждений `0`.

---

## 4. Верификация

- `cargo clippy -p mcp-cad-fea --all-targets --no-deps -- -D warnings`: **PASS** (`0` предупреждений и ошибок).
- `cargo test -p mcp-cad-fea --no-fail-fast`: **93/93 PASS** (`0 failed`, `4` предсуществующих `#[ignore]` в `spring_benchmark.rs`):
  - `--lib`: **38/38 PASS** (включая 3 новых unit-теста `test_p5_t102_*`);
  - `deformable_contact_tests`: **5/5 PASS**;
  - `dynamic_hht_tests`: **13/13 PASS** (включая 2 новых интеграционных теста `test_p5_t102_*`);
  - `fea_benchmarks`: **3/3 PASS**;
  - `fea_tests`: **14/14 PASS**;
  - `local_fracture_tests`: **10/10 PASS**;
  - `nonlinear_elastoplastic_tests`: **4/4 PASS**;
  - `phase5_verification_suite`: **6/6 PASS**;
  - `spring_benchmark`: **0/0** (`4 ignored`).
