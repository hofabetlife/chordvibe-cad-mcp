# Отчёт по задаче P5-T57: Поддержка квадратичных сеток `TET10` и динамического интегратора `HHT-α` (`dynamics.rs`) для `FractureTopologyMode::FaceSplitting` и самоконтакта берегов внутренних трещин

**Статус:** ✅ Выполнено  
**Дата:** 01.12.2026  

---

## 1. Описание проблемы
Выявлено при реализации `P5-T22`:
- Построение пар внутренних расщеплённых граней `CrackFacePair`, расщепление внутренних граней в `apply_face_splitting_step_with_map` (`crates/mcp-cad-fea/src/fracture.rs:1254`) и стэнсилы одностороннего самоконтакта берегов трещин `CrackSelfContactStencil` (`crates/mcp-cad-fea/src/contact.rs`) работали только для линейных сеток `TET4` (`!mesh.is_tet10()`). Для квадратичных сеток `TET10` не было дублирования и перепривязки серединных узлов на расщеплённых 6-узловых гранях (`T6`) и построения `T6`-стэнсилов самоконтакта.
- В динамическом контактно-деформируемом интеграторе `HHT-α` (`crates/mcp-cad-fea/src/dynamics.rs`) при `enable_fracture = true` поддерживался только режим удаления элементов `FractureTopologyMode::ElementErosion`, тогда как режим `FractureTopologyMode::FaceSplitting` (с нулевой потерей массы `mass_eroded_kg == 0.0` и односторонним Augmented Lagrangian самоконтактом берегов внутренних трещин) ещё не был подключён.

---

## 2. Реализованное решение
Изменения выполнены в [`crates/mcp-cad-fea/src/contact.rs`](../../crates/mcp-cad-fea/src/contact.rs), [`crates/mcp-cad-fea/src/fracture.rs`](../../crates/mcp-cad-fea/src/fracture.rs) и [`crates/mcp-cad-fea/src/dynamics.rs`](../../crates/mcp-cad-fea/src/dynamics.rs):

1. **Поддержка 6-узловых квадратичных граней `T6` (`TET10`) в `CrackFacePair` и `CrackSelfContactStencil` (`contact.rs`)**:
   - Добавлены функции `tet10_mid_edge_slot(c0, c1)` (отображение пары локальных углов тетраэдра `0..4` в слот серединного узла `4..10` канонической нумерации `TET10`) и `t6_sub_triangles(t6: [usize; 6]) -> [[usize; 3]; 4]` (конформное разбиение 6-узловой квадратичной грани `T6` на 4 линейных суб-треугольника).
   - В `CrackFacePair` добавлена поддержка `TET10`: методы `face_a_nodes_t6`, `face_b_nodes_matched_t6`, `face_b_nodes_outward_t6` и проверка `has_duplicated_node` по всем 6 узлам грани `T6`.
   - В `CrackSelfContactStencil` добавлены поля `area_fraction: f64`, `master_elem: usize` и `master_parent_face: [usize; 3]`. Для `TET4` доля площади составляет `1/6` на каждый из 3 углов двух берегов; для `TET10` на каждом из двух берегов создаются 6 стэнсилов с весами конформного `P1`-субразбиения `1/24` для 3 угловых узлов и `1/8` для 3 серединных узлов ($3 \cdot \frac{1}{24} + 3 \cdot \frac{1}{8} = \frac{1}{2}$ на берег, строгое разбиение единицы $\sum w_k = 1$ по обоим берегам с учётом прогиба серединных узлов).
   - Всем 4 суб-треугольникам одной грани `T6` назначается единая гладкая внешняя нормаль родительской грани (`master_parent_face`), что исключает скачки нормали на внутренних рёбрах суб-треугольников и обеспечивает быструю квадратичную сходимость Ньютона–Рафсона во внутреннем цикле Augmented Lagrangian.
   - В `extract_component_surface_mesh` (`fracture.rs`) добавлена защита от выворота деформированного якобиана тетраэдров при экстремальном послеразрывном отскоке осколков, гарантирующая строго замкнутые (`is_valid_solid = true`) поверхностные сетки всех отделившихся фрагментов.

2. **Расщепление внутренних граней `TET10` с дублированием серединных узлов (`fracture.rs`)**:
   - В `build_crack_face_pair`, `compute_face_splitting_stiffness_scales` и `apply_face_splitting_step_with_map` снято ограничение `!mesh.is_tet10()`.
   - При расщеплении внутренней грани `TET10` в набор затрагиваемых узлов `touched_nodes` включаются все 6 узлов `T6` обоих берегов (3 угловых и 3 серединных).
   - Для каждого незакреплённого узла (углового или серединного), чья окрестность активных элементов распадается по нерасщеплённым граням на $\ge 2$ сектора, создаются дубликаты узла для секторов `1..` с синхронной перепривязкой индексов как в `mesh.tet10_elements[e_idx]`, так и в `mesh.elements[e_idx].node_indices` (для угловых слотов `0..4`). Общие для смежных расщеплённых граней серединные узлы получают ровно один согласованный дубликат на каждый связный сектор элементов (без «висячих» узлов).

3. **Подключение `FractureTopologyMode::FaceSplitting` и самоконтакта трещин в динамический интегратор `HHT-α` (`dynamics.rs`)**:
   - В `HhtOptions` добавлены поля `fracture_topology_mode: FractureTopologyMode` (по умолчанию `ElementErosion`), `face_split_normal_alignment: f64` (`0.35`), `crack_max_penetration_tol: f64` (`1e-5` м) и `crack_self_contact_friction: f64` (`0.0`) с `#[serde(default)]`.
   - В `DynamicBodyFrame` добавлены поля `split_face_count`, `max_crack_self_penetration_m`, `crack_self_contact_force_n`; в `DynamicHhtReport` — `total_eroded_elements`, `total_split_faces`, `max_crack_self_penetration_m` и `conservation_checks: Vec<ConservationCheck>`.
   - В `BodyRuntime` добавлены `split_faces`, `crack_pairs`, `crack_stencils` (с полным сохранением и откатом в `BodyCheckpoint` при адаптивной бисекции шага `dt`) и выбор закона деградации жёсткости `compute_face_splitting_stiffness_scales`.
   - Во внутренний цикл шага `HHT-α` встроен внешний цикл Augmented Lagrangian (`max_crack_al_iters = 16`) с функцией `evaluate_dynamic_crack_self_contacts` (вклад односторонних сил самоконтакта берегов в вектор внутренних сил и $(1 + \alpha)\mathbf{K}_c$ в касательную матрицу, включая line search), обновлением множителей Лагранжа `update_crack_self_contact_multipliers`, адаптивной эскалацией штрафа и автоматической бисекцией шага `dt` при превышении `crack_max_penetration_tol`.
   - При достижении порога разрушения ($D \ge 1$) в режиме `FaceSplitting` элементы остаются активными (`mass_eroded_kg == 0.0`), вызывается `apply_face_splitting_step_with_map` с расширением векторов `u`, `v`, `a`, `f_int_prev`, `f_ext_prev`, `nodal_forces`, `active_nodes`, перестройкой `DynamicElements`, матриц масс (`Consistent` / `HRZ Lumped`) и демпфирования Рэлея (`rebuild_rayleigh_k0`), выделением отделившихся фрагментов через `partition_fractured_body` с записью `ConservationCheck` и события `"face_splitting"`, а также перестройкой `crack_stencils`.

4. **Новые unit- и интеграционные тесты (`fracture.rs`, `local_fracture_tests.rs`, `dynamic_hht_tests.rs`)**:
   - `fracture::tests::test_p5_t57_tet10_face_splitting_mid_edge_duplication_and_conformity`: проверяет частичное (1 грань `T6`) и полное (сквозной разрез 2 тетраэдров `TET10`) расщепление с точным дублированием угловых и серединных узлов и конформностью общих рёбер.
   - `fracture::tests::test_p5_t57_tet10_unilateral_t6_crack_self_contact_zero_tension_and_compression_balance`: проверяет нулевую силу при раскрытии (`gap > 0`), активацию при чистом прогибе серединных узлов (`gap_mid < 0` при `gap_corner == 0`) и точное соблюдение III закона Ньютона ($\|\mathbf{F}_A + \mathbf{F}_B\| < 10^{-10}$).
   - `test_p5_t57_tet10_single_body_face_splitting_open_and_close` (`local_fracture_tests.rs`): раскрытие надрезанной балки `TET10` из боросиликатного стекла при изгибе (`split_faces = 3, eroded = 0`) и последующее смыкание берегов `T6` при обратном изгибе со сжатием (`close_Fc = 255.2 N`, `max_pen = 2.84e-9 м <= 1e-5 м`, `is_valid_solid = true`).
   - `test_p5_t57_tet10_face_splitting_severance_zero_mass_loss` (`local_fracture_tests.rs`): полное разделение растягиваемого образца `TET10` (`split_faces = 5, eroded = 0, frags = 1, mass_eroded_kg == 0.0, max_mass_rel_err == 0.00e0`).
   - `test_p5_t57_dynamic_hht_face_splitting_crack_open_and_closure_tet4` (`dynamic_hht_tests.rs`): динамический цикл `HHT-α` со знакопеременным изгибом (`split_faces = 11, eroded = 0, mass_eroded_kg == 0.0, peak_crack_Fc = 2421.3 N, max_pen = 1.56e-7 м <= 1e-5 м`).
   - `test_p5_t57_dynamic_hht_face_splitting_tet10_crack_open_and_closure` (`dynamic_hht_tests.rs`): динамический цикл `HHT-α` на квадратичной сетке `TET10` с согласованной матрицей масс (`split_faces = 20, eroded = 0, mass_eroded_kg == 0.0, peak_crack_Fc = 3737.5 N, max_pen = 3.30e-7 м <= 1e-5 м`).

---

## 3. Выявленные сопутствующие проблемы (добавлены в `TASKS.md`)
- **`P5-T104 [S]`**: Проброс новых опций `fracture_topology_mode` (`"element_erosion" | "face_splitting"`), `face_split_normal_alignment`, `crack_max_penetration_tol`, `crack_self_contact_friction` и полей отчёта/кадра (`total_split_faces`, `max_crack_self_penetration_m`, `split_face_count`, `crack_self_contact_force_n`) в MCP-инструменты `bake_coupled_simulation` и `query_simulation_frame` (`crates/mcp-cad-server/src/tools/coupled_sim.rs`, `tools/mod.rs`) и `docs/MCP_API_REFERENCE.md`.

---

## 4. Результаты проверок и тестов
- `cargo clippy -p mcp-cad-fea --all-targets -- -D warnings` (`rustc 1.91.1`): **PASS (`0` предупреждений, `0` ошибок)**.
- `cargo test -p mcp-cad-fea --lib`: **35/35 PASS** (`7.43s`, включая 2 новых unit-теста `P5-T57`).
- `cargo test -p mcp-cad-fea --test dynamic_hht_tests`: **11/11 PASS** (`11.13s`, включая 2 новых динамических теста `P5-T57` для `TET4` и `TET10`).
- `cargo test -p mcp-cad-fea --test local_fracture_tests`: **10/10 PASS** (`98.16s`, включая 2 новых интеграционных теста `P5-T57` для `TET10`).
- `cargo test -p mcp-cad-fea --test deformable_contact_tests --test fea_tests --test nonlinear_elastoplastic_tests`: **5/5 + 14/14 + 4/4 PASS**.
- `cargo check --workspace --tests`: **PASS** (все крейты воркспейса успешно собираются с расширенными структурами `HhtOptions`, `DynamicBodyFrame` и `DynamicHhtReport`).
- TypeScript-сьюты (`npm test`, включая `verifies P5-T52` проверку ссылок документации), `compile_applet` и `lint_applet`: **PASS**.
