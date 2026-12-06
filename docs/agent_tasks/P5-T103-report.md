# Отчёт о выполнении задачи P5-T103: Изопараметрическое интегрирование объёма и HRZ-согласованные узловые веса `vol_weights` для `TET10` в `build_simulation_boundary_conditions`

**Статус:** ✅ ВЫПОЛНЕНО  
**Дата:** 06.12.2026  
**Компоненты:** `crates/mcp-cad-fea/src/element.rs`, `crates/mcp-cad-fea/src/dynamics.rs`, `crates/mcp-cad-fea/src/boundary.rs`, `crates/mcp-cad-fea/src/lib.rs`

---

## 1. Контекст и постановка проблемы

При аудите `build_simulation_boundary_conditions` (`crates/mcp-cad-fea/src/boundary.rs:3690-3703`) в `P5-T56` было выявлено, что для квадратичных сеток `TET10` (`mesh.is_tet10()`) объёмные узловые веса `vol_weights`, используемые для расчёта сил Даламбера/гравитации и проекции инерционной разгрузки, вычислялись по линейному 4-узловому якобиану (`((p1 - p0) × (p2 - p0) · (p3 - p0)).abs() / 6.0`) и делились равномерно (`vol / 10.0`) между угловыми и серединными узлами. На криволинейных гранично-согласованных сетках `TET10` это занижало объём искривлённых граничных элементов и завышало долю объёмной нагрузки на угловых узлах вместо согласованного HRZ-распределения (`1/36` на угловых узлах, `4/27` на серединных).

---

## 2. Выполненные изменения

1. **Общие изопараметрические и HRZ-хелперы `TET10` в `crates/mcp-cad-fea/src/element.rs` (реэкспорт в `lib.rs`)**:
   - Вынесена и открыта единая функция `tet10_hrz_lumped_fraction(local_node: usize) -> f64` (`1/36` для углов `0..4`, `4/27` для серединных узлов `4..10`); в `crates/mcp-cad-fea/src/dynamics.rs` удалён локальный дубликат и подключён импорт из `crate::element`.
   - Выделен общий внутренний расчёт $3 \times 3$ матрицы Якоби и производных `tet10_jacobian_and_dn_dxi(positions, l)` (переиспользован в `tet10_min_gauss_jacobian_ratio` и `compute_tet10_jacobian_and_gradients` без дублирования).
   - Добавлена функция `tet10_isoparametric_volume(positions: &[[f64; 3]; 10]) -> f64`, интегрирующая $\det J(\mathbf{L}^{(q)})$ по 4-точечной квадратуре Гаусса `TET10_GAUSS_POINTS` с весом `TET10_GAUSS_WEIGHT_REF = 1.0 / 24.0` (с поддержкой равномерно инвертированной нумерации вершин и безопасным линейным фолбэком при вырожденном элементе).
2. **Обновление расчёта `vol_weights` в `crates/mcp-cad-fea/src/boundary.rs`**:
   - Вынесена публичная функция `compute_nodal_volume_weights(mesh: &TetrahedralMesh) -> Vec<f64>` (реэкспортирована в `lib.rs`), которая для `mesh.is_tet10()` вычисляет изопараметрический объём каждого `TET10`-элемента и распределяет его по 10 узлам с весами `tet10_hrz_lumped_fraction`, а для `TET4` сохраняет прежнее равномерное распределение `vol * 0.25`.
   - `build_simulation_boundary_conditions` переведена на вызов `compute_nodal_volume_weights(mesh)`.
3. **Unit-тест в `crates/mcp-cad-fea/src/boundary.rs` (`boundary::tests`)**:
   - Добавлен тест `test_p5_t103_tet10_isoparametric_hrz_vol_weights_and_inertial_relief`:
     - проверяет точные доли HRZ (`1/36` и `4/27`), сумму объёма (`< 1e-16`) и точный ЦМ (`< 1e-15`) на одиночном прямолинейном `TET10`;
     - проверяет строгую положительность всех `vol_weights` (`> 0`), превосходство точности изопараметрического объёма над линейным хордовым объёмом относительно аналитических $\pi R^2 H$ (цилиндр) и $\frac{4}{3}\pi R^3$ (сфера), точность ЦМ (`< 1e-4` м) и трансляционную эквивариантность ЦМ (`< 1e-14` м) на криволинейных гранично-согласованных `TET10`-сетках;
     - проверяет сквозной вызов `build_simulation_boundary_conditions` с полными силами Даламбера (`linear_acceleration`, `angular_acceleration`, `angular_velocity`, `gravity`) и нагрузкой шарнира на криволинейном `TET10`-цилиндре (невязки $\sum \mathbf{F} < 10^{-11}$ и $\sum \mathbf{M} < 10^{-11}$) с последующим `analyze_mesh` (`equilibrium_error_pct < 1e-6%`, `moment_equilibrium_error_pct < 1e-6%`, `||R|| < 1e-5` Н, без регрессии `P3-T7`).

---

## 3. Сопутствующие наблюдения

- Новых дефектов вне скоупа задачи не выявлено.
- При запуске `cargo clippy -p mcp-cad-fea --all-targets -- -D warnings` без `--no-deps` сохраняется только предсуществующее предупреждение в `crates/mcp-cad-core/src/sculpt_dyntopo.rs:1219` (`P5-T109`). С `--no-deps` предупреждений `0`.

---

## 4. Верификация

- `cargo clippy -p mcp-cad-fea --all-targets --no-deps -- -D warnings`: **PASS** (`0` предупреждений и ошибок).
- `cargo test -p mcp-cad-fea --no-fail-fast`: **94/94 PASS** (`0 failed`, `4` предсуществующих `#[ignore]` в `spring_benchmark.rs`):
  - `--lib`: **39/39 PASS** (включая новый `test_p5_t103_tet10_isoparametric_hrz_vol_weights_and_inertial_relief`);
  - `deformable_contact_tests`: **5/5 PASS**;
  - `dynamic_hht_tests`: **13/13 PASS**;
  - `fea_benchmarks`: **3/3 PASS**;
  - `fea_tests`: **14/14 PASS**;
  - `local_fracture_tests`: **10/10 PASS**;
  - `nonlinear_elastoplastic_tests`: **4/4 PASS**;
  - `phase5_verification_suite`: **6/6 PASS**;
  - `spring_benchmark`: **0/0** (`4 ignored`).
- `cargo test -p mcp-cad-server --lib --no-fail-fast`: **99/99 PASS** (включая оба `test_p3_t7_run_fea_from_simulation_*`).
- `cargo test -p mcp-cad-server --test mcp_contract_tests`: **72/72 PASS** (включая `test_mcp_p3_t7_run_fea_from_simulation_contract`).
- `npx --yes tsx --test --test-name-pattern="verifies P5-T52|verifies P5-T83" src/cad/cad_engine.test.ts`: **2/2 PASS** (после обновления `TASKS.md` и `CHANGELOG.md`).
