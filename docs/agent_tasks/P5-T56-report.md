# Отчёт по задаче P5-T56: Перевод `compute_consistent_face_moments` на `t6_consistent_area_and_first_moments` (`T6_DUNAVANT_GP6`) и фильтрацию по нормали (`boundary.rs`)

**Статус:** ✅ Выполнено  
**Дата:** 01.12.2026  

---

## 1. Описание проблемы
Выявлено при аудите `crates/mcp-cad-fea/src/boundary.rs` в ходе `P5-T21`:
- Функция `compute_consistent_face_moments` (`crates/mcp-cad-fea/src/boundary.rs:2848`, используемая для распределения сил и моментов шарниров по именованной грани в `build_simulation_boundary_conditions` / `P3-T7`) вычисляла интегралы для квадратичных граней `T6` только по плоским аналитическим формулам без учёта кривизны и смещённых серединных узлов (`T6_DUNAVANT_GP6`) и строила центроид поверхности по плоским линейным треугольникам.
- Отсутствовала фильтрация внешних треугольников по соосности нормали (`|face_n · avg_normal| >= 0.35` для плоских граней, `|face_n · cad_n| >= 0.35` для криволинейных гранично-согласованных граней) и адаптивный допуск `local_tol` / проверка `corners_close` / отбор ближайшего плоского слоя на `conforming_mesh`, из-за чего могли захватываться примыкающие перпендикулярные боковые грани или торцы.
- В `distribute_force_and_moment_with_moments` использовалось спектральное псевдообращение с грубым порогом `1e-9` без одношаговой полировки дискретной статики, что при масштабе криволинейных граней могло оставлять невязку равнодействующей/момента выше `1e-12`.

---

## 2. Реализованное решение
Все изменения выполнены в [`crates/mcp-cad-fea/src/boundary.rs`](../../crates/mcp-cad-fea/src/boundary.rs):

1. **Согласованная финализация моментов `finalize_consistent_face_moments`**:
   - Детерминированно собирает отсортированные уникальные узлы всех принятых граней (`node_first_moments` + `node_weights`), вычисляет точный центроид поверхности $\mathbf{c} = (\sum_i \mathbf{p}_i) / (\sum_i w_i)$ и центрированные первые моменты $\mathbf{q}_i = \mathbf{p}_i - w_i \mathbf{c}$ с одношаговой полировкой невязки $\sum_i \mathbf{q}_i = \mathbf{0}$ (не затрагивая угловые узлы плоских `T6` с $w_i = 0$).
2. **Рефакторинг `compute_consistent_face_moments`**:
   - Добавлен анализ геометрии `cad_triangles` (`tri_normals`, `avg_normal`, `cad_centroid`, признак планарности `is_planar`), идентичный `integrate_conforming_surface_moment`.
   - Для `TET10` переведена на `t6_consistent_area_and_first_moments(p0, p1, p2, m0, m1, m2)` (точные замкнутые формулы для плоских `T6` и 6-точечная квадратура Дунаванта 4-го порядка `T6_DUNAVANT_GP6` для криволинейных и смещённых граней `T6`) с оценкой квадратичного центроида `quad_centroid`.
   - Для `TET4` переведена на `t3_consistent_area_and_first_moments(p0, p1, p2)`.
   - Для гранично-согласованных сеток (`mesh.is_boundary_conforming()`) реализованы локально-адаптивный допуск `local_tol`, проверка `corners_close`, фильтрация по нормали (`|face_n · avg_normal| >= 0.35` для плоских и `|face_n · cad_n| >= 0.35` для криволинейных граней) и отбор ближайшего плоского слоя (`nd <= min_nd + 1e-4`).
   - Для структурированных/воксельных сеток добавлена фильтрация по нормали (`|face_n · avg_normal| >= 0.35`) для плоских граней.
3. **Усиление численной точности `distribute_force_and_moment_with_moments`**:
   - Переведено на `solve_3x3_svd_pseudoinverse` (порог `max_sv * 1e-12`).
   - Добавлена одношаговая полировка дискретной статики (уточнение момента $\Delta\boldsymbol{\theta} = \mathbf{J}^{+}\Delta\mathbf{M}$ и удаление остатка округления равнодействующей пропорционально $w_i / W$ без возмущения момента, поскольку $\sum_i w_i (\mathbf{x}_i - \mathbf{c}) \equiv \mathbf{0}$ для `T3`, плоских и криволинейных `T6`).
4. **Новый unit-тест `test_p5_t56_compute_consistent_face_moments_curved_tet10_cylinder_and_sphere`**:
   - Проверяет гранично-согласованный `TET10`-цилиндр (боковая криволинейная стенка `side` и плоский торец `cap_top`): строгий отсев узлов примыкающих граней фильтром нормалей, активацию `T6_DUNAVANT_GP6` (ненулевые угловые веса, площадь криволинейной `T6` строго точнее плоской хордовой площади), нулевую сумму $\sum \mathbf{q}_i < 10^{-14}$, чистый 3D-момент (`net_f < 1e-12`, `m_err < 1e-12`) и комбинированную силу + 3D-момент (`< 1e-12`).
   - Проверяет двоякокриволинейную гранично-согласованную `TET10`-сферу (`net_f < 1e-12`, `m_err < 1e-12`) и сквозной вызов `build_simulation_boundary_conditions` (`net_f < 1e-11`, `net_m < 1e-11`).
   - Проверяет фильтрацию по нормали на структурированных `TET4`/`TET10`-сетках при передаче всех узлов сетки в `matched` (строгое исключение перпендикулярных боковых граней, точная площадь и статика `< 1e-12`).

---

## 3. Выявленные сопутствующие проблемы (добавлены в `TASKS.md`)
- **`P5-T103 [S]`**: В `build_simulation_boundary_conditions` (`crates/mcp-cad-fea/src/boundary.rs:3690-3703`) объёмные узловые веса `vol_weights` для сил Даламбера и гравитации на сетках `TET10` вычисляются по линейному 4-узловому якобиану и делятся равномерно (`vol / 10.0`) между угловыми и серединными узлами вместо учёта криволинейного якобиана `TET10` (4-точечная квадратура Гаусса) и квадратичного HRZ-распределения масс (как в `dynamics.rs`).

---

## 4. Результаты проверок и тестов
- `cargo clippy -p mcp-cad-fea --all-targets -- -D warnings` (`rustc 1.91.1`): **PASS (`0` предупреждений, `0` ошибок)**.
- `cargo test -p mcp-cad-fea --lib`: **33/33 PASS** (`7.60s`, включая `test_p5_t56_compute_consistent_face_moments_curved_tet10_cylinder_and_sphere`).
- `cargo test -p mcp-cad-fea --test fea_tests`: **14/14 PASS** (`37.35s`).
- `cargo test -p mcp-cad-fea --test deformable_contact_tests`: **5/5 PASS** (`8.91s`).
- `cargo test -p mcp-cad-fea --test dynamic_hht_tests`: **9/9 PASS** (`3.77s`).
- `cargo test -p mcp-cad-fea --test local_fracture_tests`: **8/8 PASS** (`82.64s`).
- `cargo test -p mcp-cad-fea --test nonlinear_elastoplastic_tests`: **4/4 PASS** (`11.70s`).
- Регрессия `run_fea_from_simulation` (`P3-T7`) в `mcp-cad-server`:
  - `cargo test -p mcp-cad-server --lib tools::fea::tests`: **7/7 PASS** (`5.19s`);
  - `cargo test -p mcp-cad-server --test mcp_contract_tests test_mcp_p3_t7_run_fea_from_simulation_contract`: **1/1 PASS** (`0.23s`).
- TypeScript-сьюты (`npm test`, включая `verifies P5-T52` проверку ссылок документации), `npm run lint` и `npm run build`: подтверждено после обновления документации.
