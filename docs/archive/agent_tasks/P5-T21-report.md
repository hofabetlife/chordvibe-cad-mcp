# Отчёт по задаче `P5-T21`: Согласованное `T3`/`T6`-интегрирование линейного поля усилий в `NeumannLoad::SurfaceTrianglesMoment` (`boundary.rs`)

- **Дата выполнения**: 26.11.2026
- **Статус**: ✅ DONE

---

## 1. Реализованные изменения

### 1.1. Согласованные нулевые и первые моменты треугольников `T3` и `T6` (`crates/mcp-cad-fea/src/boundary.rs`)
- Добавлены структуры `T3AreaFirstMoments` / `T6AreaFirstMoments` и функции `t3_consistent_area_and_first_moments` / `t6_consistent_area_and_first_moments`:
  - для `T3` (`TET4`) вычисляются точные интегралы $w_k = A/3$ и первые моменты $\mathbf{p}_k = \int_T N_k^{(3)}(\mathbf{x})\,\mathbf{x}\,dA = \frac{A}{12}(2\mathbf{v}_k + \sum_{j \neq k}\mathbf{v}_j)$ с проверкой разбиения единицы $\sum w_k = A$ и $\sum \mathbf{p}_k = A\mathbf{c}_T$;
  - для прямолинейных треугольников `T6` (`mid_err <= 1e-14 * max_edge`) вычисляются точные замкнутые формулы без плавающего шума: $w_{\text{corner}} = 0$, $w_{\text{mid}} = A/3$, при этом первые моменты на угловых узлах **ненулевые**: $\mathbf{p}_a = \frac{A}{60}(2\mathbf{v}_a - \mathbf{v}_b - \mathbf{v}_c)$, на серединах рёбер — $\mathbf{p}_{ab} = \frac{A}{15}(2\mathbf{v}_a + 2\mathbf{v}_b + \mathbf{v}_c)$;
  - для криволинейных граней `T6` или граней со смещёнными серединными узлами выполняется интегрирование 6-точечной симметричной квадратурой Дунаванта 4-го порядка `T6_DUNAVANT_GP6`, обеспечивающее точное разбиение единицы $\sum w_k = A_{\text{curved}}$ и $\sum \mathbf{p}_k = \int_T \mathbf{x}\,dA$.

### 1.2. Согласованный расчёт узловых сил момента и точная статика (`boundary.rs`)
- Добавлена вспомогательная функция `solve_3x3_svd_pseudoinverse` (масштабно-инвариантное SVD-обращение с порогом `max_sv * 1e-12`) для устойчивого решения $3\times 3$ системы даже для плоских или осесимметричных граней.
- Реализована `apply_consistent_moment_from_node_integrals`:
  - для линейного поля поверхностных усилий $\mathbf{t}(\mathbf{x}) = \boldsymbol{\theta} \times (\mathbf{x} - \mathbf{c})$ согласованные узловые силы имеют вид $\mathbf{f}_i = \boldsymbol{\theta} \times \mathbf{q}_i$, где $\mathbf{q}_i = \mathbf{p}_i - w_i \mathbf{c}$ — центрированный первый момент базисной функции узла ($\sum_i \mathbf{q}_i = \mathbf{0} \implies \sum_i \mathbf{f}_i = \mathbf{0}$ автоматически);
  - вектор $\boldsymbol{\theta}$ определяется из точного $3\times 3$ тензора дискретной инерции $\mathbf{J}\boldsymbol{\theta} = \mathbf{M}$, где $\mathbf{J} = \sum_i ((\mathbf{r}_i \cdot \mathbf{q}_i)\mathbf{I}_3 - \mathbf{q}_i \mathbf{r}_i^T)$, что сводится к $\alpha(\hat{\mathbf{m}} \times \mathbf{r})$ вдоль главных осей (чистое кручение, чистый изгиб по главной оси) и сохраняет все 3 компоненты момента даже при двухосном/косом моменте на асимметричном сечении ($I_y \neq I_z$) или криволинейной поверхности;
  - добавлено одношаговое уточнение дискретного момента ($\Delta\boldsymbol{\theta}$) и компенсация микроневязки равнодействующей (`~1e-12 Н` от округления IEEE-754) на ближайшем к центроиду узле с ненулевым весом, гарантируя $\sum_i \mathbf{f}_i = \mathbf{0}$ (`< 1e-12`) и $\sum_i \mathbf{r}_i \times \mathbf{f}_i = \mathbf{M}$ (`< 1e-12`) без потери точности.

### 1.3. Замена сосредоточенной формулы в `NeumannLoad::SurfaceTrianglesMoment`
- В `NeumannLoad::SurfaceTrianglesMoment` (`crates/mcp-cad-fea/src/boundary.rs:764-813`) сосредоточенная узловая формула `f_i = w_i * scale * (m_axis × r_i)` заменена на:
  - `integrate_conforming_surface_moment` при `mesh.is_boundary_conforming()` (с фильтрацией по нормали, слою плоскости и локальному допуску по ребру для `TET4`/`TET10`);
  - `integrate_structured_surface_moment` для структурированных/воксельных сеток (с тем же согласованным интегрированием `T3`/`T6` и защитным точечным фолбэком для вырожденного набора узлов без поверхностных треугольников).

### 1.4. Исправление предсуществующего блокера компиляции (`crates/mcp-cad-fea/src/contact.rs:1129`)
- В `closest_point_signed_self_contact` исправлена предсуществующая опечатка имени типа `ref_positions: &[crate::tetra_mesh::FeNode]` → `ref_positions: &[crate::tetra_mesh::TetNode]` (`E0412`), блокировавшая сборку и запуск всех тестов крейта `mcp-cad-fea`.

### 1.5. Новые unit-тесты (`crates/mcp-cad-fea/src/boundary.rs`, `mod tests`)
1. `test_p5_t21_t6_consistent_first_moments_flat_and_curved` — проверяет точные аналитические первые моменты угловых и серединных узлов плоского `T6` и точность 6-точечной квадратуры `T6_DUNAVANT_GP6` на изогнутом `T6` с контролем $\sum \mathbf{f}_i = \mathbf{0}$ и $\sum \mathbf{r}_i \times \mathbf{f}_i = \mathbf{M}$ (`< 1e-12`).
2. `test_p5_t21_pure_bending_surface_triangles_moment_tet4_and_tet10` — проверяет все 4 конфигурации `{structured_TET4, structured_TET10, conforming_TET4, conforming_TET10}` на чистом изгибе балки прямоугольного сечения (включая косой двухосный момент `[0, 120, 80] Н·м` при $I_y \neq I_z$): статика `< 1e-12`, ненулевые угловые силы на `TET10`, точное воспроизведение квадратичного 3D-поля перемещений (`< 1e-6`) и узловых напряжений фон Мизеса (`< 1e-5`) во всех узлах на `TET10`.
3. `test_p5_t21_pure_torsion_cylindrical_shaft_tet4_and_tet10` — проверяет чистое кручение цилиндрического вала (`R = 25 мм`, `L = 200 мм`, `T = 250 Н·м`) через `SurfaceTrianglesMoment` на `conforming_TET4` и `conforming_TET10`: статика `< 1e-12`, ненулевые касательные силы на угловых узлах `TET10`, совпадение угла закручивания с аналитическим $\phi = TL/(GJ)$ (`< 3%`) и максимального $\sigma_{vM}$ на торце `cap_top` (`< 8%`) без деградации угловых узлов.

---

## 2. Результаты верификации

1. `cargo test -p mcp-cad-fea --lib test_p5_t21` (5 последовательных прогонов): **5/5 × (3/3 PASS)** (100% детерминированность).
2. `cargo test -p mcp-cad-fea --lib`: **28/28 PASS** (`5.57s`).
3. Интеграционные сьюты `mcp-cad-fea` (**66/66 PASS**, `0 failed`):
   - `fea_tests`: **14/14 PASS** (`25.51s`);
   - `fea_benchmarks`: **3/3 PASS** (`138.64s`);
   - `deformable_contact_tests`: **5/5 PASS** (`13.39s`);
   - `dynamic_hht_tests`: **6/6 PASS** (`1.83s`);
   - `local_fracture_tests`: **6/6 PASS** (`32.54s`);
   - `nonlinear_elastoplastic_tests`: **4/4 PASS** (`8.73s`).
4. `cargo check -p mcp-cad-server --tests` & `cargo test -p mcp-cad-server --lib tools::fea::tests`: **PASS** (`7/7 PASS`, `5.17s`; успешная компиляция всех 5 крейтов workspace).
5. `cargo clippy -p mcp-cad-fea --all-targets 2>&1 | grep "boundary\.rs"`: **0 предупреждений** в `boundary.rs`.
6. `npm run lint` & `npm run build`: **PASS**.

---

## 3. Выявленные сопутствующие проблемы (добавлены в `TASKS.md`)

- **`P5-T55 [S]`**: При прогоне `cargo clippy -p mcp-cad-fea --all-targets` выявлено `16` предсуществующих предупреждений вне `boundary.rs`: `contact.rs:1124` (`too_many_arguments` 9/7 в `closest_point_signed_self_contact`), `dynamics.rs` (`needless_range_loop` на строках `1967, 2203`, `too_many_arguments` на `2648`, `if_same_then_else` на `3914` и подозрительное `let max_reuse = if is_stale_prev_step { 8 } else { 8 };` на `5790`, `needless_borrow` на `5550, 5692`) и `sparse_solver.rs` (`8` предупреждений `needless_range_loop` на строках `239, 431, 565, 593, 674, 728, 763, 1961`).
- **`P5-T56 [S]`**: Функция `compute_consistent_face_moments` (`crates/mcp-cad-fea/src/boundary.rs:2848`, используется в `build_simulation_boundary_conditions` / `P3-T7`) по-прежнему использует только плоские замкнутые формулы для граней `T6` без квадратуры `T6_DUNAVANT_GP6` для криволинейных/смещённых квадратичных граней и без фильтрации по соосности нормали (`face_n · avg_normal >= 0.35`); следует перевести её на переиспользование `t6_consistent_area_and_first_moments` и фильтрацию по нормали.
