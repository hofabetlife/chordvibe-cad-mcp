# Отчёт по задаче `P5-T22`: Самоконтакт берегов внутренних трещин и ограничение повторного невыровненного расщепления граней в `FractureTopologyMode::FaceSplitting` (`fracture.rs`, `contact.rs`)

- **Дата выполнения**: 27.11.2026
- **Статус**: ✅ DONE

---

## 1. Реализованные изменения

### 1.1. Ограничение повторного невыровненного расщепления граней в `FaceSplitting` (`crates/mcp-cad-fea/src/fracture.rs`)
- В `apply_face_splitting_step_with_map` (`crates/mcp-cad-fea/src/fracture.rs:1254-1500`):
  - введено ограничение `MAX_SPLITS_PER_ELEM = 2` и отслеживание существующих нормалей расщепления элемента `elem_split_normals` с функцией `conflicts_with_existing`, запрещающей одновременное расщепление противоположных по нормали трещины сторон одного элемента (`prev_side * cand_side < -0.15`);
  - невыровненный резервный проход (fallback при `align < min_normal_alignment`) строго ограничен **только первичным разрушением** (`if !split_any_for_e && !already_has_split`), а также сохранена защита от изоляции 1-элементных осколков (`unsplit_deg <= 1`);
  - каждое расщепление внутренней грани регистрирует пару противоположных граней трещины `CrackFacePair` (`build_crack_face_pair`, с локальными индексами вершин `face_a_local` / `face_b_local`, инвариантными к последующему дублированию узлов);
  - добавлена функция `compute_face_splitting_stiffness_scales` (`fracture.rs:1203-1238`), сохраняющая полную объёмную жёсткость (`1.0`) для элементов с уже физически раскрытыми берегами трещины (`has_open_split_face`), исключая выворот/схлопывание мягких элементов при повторном смыкании трещины под сжатием.

### 1.2. Односторонний самоконтакт (Augmented Lagrangian, нулевое растяжение) берегов внутренних трещин (`crates/mcp-cad-fea/src/{contact.rs, fracture.rs}`)
- В `crates/mcp-cad-fea/src/contact.rs` (`2354-3080`):
  - добавлены структуры `CrackFacePair`, `CrackSelfContactStencil`, `EvaluatedCrackSelfContact` и проектор `project_crack_corner_onto_bank` (с поддержкой проскальзывания угла берега за пределы исходного парного треугольника на соседние грани противоположного берега трещины);
  - реализованы функции `build_crack_self_contact_stencils_for_body` (с warm-start переносом `lambda_n`, `lambda_t`, `eps_n`, `eps_t` после топологических перестроек), `evaluate_crack_self_contact_for_body` / `evaluate_crack_self_contact_points`, `measure_crack_self_penetration_for_body` / `measure_crack_self_penetration` и `update_crack_self_contact_multipliers`;
  - односторонний закон исключает любое растягивающее взаимодействие на раскрытой трещине ($g_n > 0 \implies t_n = 0, \mathbf{t}_t = \mathbf{0}$) и генерирует симметричный сжимающий отпор с трением Кулона и согласованной касательной жёсткостью при смыкании ($g_n < 0$).
- В `evaluate_multibody_system` (`contact.rs:3437-3494`) и `MaskedContactSession` (`contact.rs:4035-4263`, `5270-5296`) самоконтакт трещин интегрирован в цикл Augmented Lagrangian Ньютона–Рафсона с сохранением/откатом в `SessionSnapshot` при адаптивной бисекции шага и учётом проникновения в `worst_pen`.
- В `solve_single_body_masked_equilibrium` (`fracture.rs`) и `solve_deformable_contact_with_fracture` (`fracture.rs:2863-3150`) подключён самоконтакт берегов трещины; в отчётные структуры `FractureStepReport`, `FractureReport`, `FractureContactStepReport`, `FractureContactReport` добавлены поля `max_crack_self_penetration_m` и `crack_self_contact_force_n` с `#[serde(default)]` для полной обратной совместимости десериализации.

### 1.3. Стабилизация AL-эскалации штрафов и бисекции шага в многотельном контакте (`crates/mcp-cad-fea/src/contact.rs`)
- В `MaskedContactSession::solve_step_substep` (`contact.rs:4735-4760`): критерий стагнации `lam_stalled` ограничен условиями `newton_converged && worst_pen > 0.1 * options.max_penetration_tol`, а `prev_rel_lam_change` сбрасывается в `f64::INFINITY` при несошедшемся Ньютоне, что предотвращает паразитную эскалацию штрафов `eps_n/eps_t` при микро-дребезге множителей на уже соблюдённом допуске проникновения.
- В цикле бисекции шага (`contact.rs:5083-5143`): флаг `accept_soft_al` требует `(is_final_target || bisections >= 1)`, а ветка `fracture_bisection_stalled` теперь проверяет `fb_res.pen_ok == true` перед восстановлением `fallback_full_step` (в противном случае фиксируется валидный бисектированный подшаг `&sub_hubs, lambda_next`), что устранило ложное пробитие контакта и паразитную эрозию стальной шестерни в режиме `Benchmark 5(c)` сьюта `phase5_verification_suite`.

### 1.4. Новые unit- и интеграционные тесты (`crates/mcp-cad-fea/src/fracture.rs`, `tests/local_fracture_tests.rs`)
1. `fracture::tests::test_p5_t22_no_repeated_unaligned_fallback_splitting` — подтверждает расщепление только выровненных с нормалью трещины граней (`|n_face · x| >= 0.35`) при первом проходе и строго `0` паразитных расщеплений на повторных проходах `1..=4`.
2. `fracture::tests::test_p5_t22_unilateral_crack_self_contact_zero_tension_and_compression_balance` — проверяет строго нулевую силу при раскрытии трещины (`t_n == 0.0`) и точное равновесие по III закону Ньютона при сжатии (`|(f_left + f_right)| < 1e-9 * |f_right|`).
3. `local_fracture_tests::test_p5_t22_face_splitting_crack_closure_under_bending_and_compression` (Test 7) — однотельное раскрытие надрезанной балки из боросиликатного стекла и последующее закрытие трещины обратным изгибом/сжатием: `split_faces = 9`, `eroded = 0`, `frags = 0`, `open_Fc = 0.0 N`, `close_Fc = 4872.5 N`, `max_pen = 2.03e-7 m <= 1.0e-5 m`, восстановление изгибной жёсткости `uy_closed/uy_intact = 1.222`, замкнутая сетка (`boundary_edges = 0`, `is_valid_solid = true`).
4. `local_fracture_tests::test_p5_t22_multibody_face_splitting_crack_closure_and_clean_severance` (Test 8) — многотельный деформируемый контакт стальной траверсы и надрезанной стеклянной балки с реверсом нагрузки: `split_faces = 1`, `eroded = 0`, `frags = 0`, `close_Fc = 153.8 N`, `max_pen = 5.85e-9 m <= 1.0e-5 m`, замкнутая сетка (`boundary_edges = 0`, `is_valid_solid = true`).

---

## 2. Результаты верификации

Все прогоны выполнены **после финальных правок и удаления всех отладочных `eprintln!`** (`grep -rn "eprintln!" crates/mcp-cad-fea/src/`: 0 совпадений):

1. `cargo clippy -p mcp-cad-fea --all-targets`: **0 ошибок**, **0 предупреждений** в `fracture.rs`, `local_fracture_tests.rs`, `phase5_verification_suite.rs` и новом коде `contact.rs` (остаются только `16` предсуществующих предупреждений, уже учтённых в `P5-T55`).
2. `cargo test -p mcp-cad-fea --lib --no-fail-fast`: **30/30 PASS** (`6.16s`).
3. `cargo test -p mcp-cad-fea --test local_fracture_tests --no-fail-fast -- --nocapture`: **8/8 PASS** (`66.15s`):
   - `Test 1..4 (P5-T5)`: все PASS (`ElementErosion` `eroded = 36, frags = 3, err <= 1.57e-15`; `FaceSplitting` `split_faces = 93, frags = 11, mass_eroded = 0.000 kg, err <= 1.12e-15`);
   - `Test 5..6 (P5-T13)`: все PASS (`bisections = 3, substeps = 4, Fn = 8182.3 N, max_pen = 4.27e-9 m`; многотельный `FaceSplitting`: `split_faces = 24, eroded = 0, frags = 5, mass_eroded = 0.000 kg, mass_err = 8.26e-16, p_err = 2.87e-17, l_err = 4.91e-17`);
   - `Test 7..8 (P5-T22)`: все PASS + `2/2` детерминированных повторных прогона `test_p5_t22` (**2/2 PASS** за `2.22s` и `2.27s`).
4. `cargo test -p mcp-cad-fea --test phase5_verification_suite --no-fail-fast -- --nocapture`: **6/6 PASS** (`160.67s`):
   - `Benchmark 1`: ошибка `0.0000%` (`468.7 ms`);
   - `Benchmark 2`: `M_p/M_y = 1.5635` (ошибка `4.24%`, `16708.6 ms`);
   - `Benchmark 3`: Герц $p_0 = 775.57\text{ МПа}$ (`2.73%`), $a = 0.3410\text{ мм}$ (`1.11%`), $\sigma_{vM,\text{sub}} = 440.5\text{ МПа}$ (`4.18%`), `max_pen = 7.40e-10 m` (`10155.3 ms`);
   - `Benchmark 4`: $\sigma_{1,\text{fillet}} = 85.25\text{ МПа}$ (`1.95%`), `Δxy = 0.10 mm` (`15786.9 ms`);
   - `p5_t16`: $\sigma_{1,\text{fillet}} = 312.91\text{ МПа}$ (`4.02%`), `Δxy = 0.28 mm` (`15177.2 ms`);
   - `Benchmark 5`: **PASS** (`150510.6 ms` — Режим 5(a) упругий `peak_F_n = 956.5 N, max_pen = 2.33e-9 m`; Режим 5(b) пластическое замятие `ε_p_res = 0.00143, D_max = 0.0000, eroded = 0, max_pen = 1.98e-8 m`; Режим 5(c) локальный скол `steel_eroded = 0, brass_eroded = 16, frags = 1, init_r = 24.11 mm, intact_teeth = 13/14, hub_intact = true, max_cons_err = 1.22e-15, max_pen = 2.04e-6 m`; Режим 5(d) HHT-α `frames = 11, peak_F_n = 3534.6 N, max_pen = 0.00e0 m, final_KE = 3.2675 J`).
5. Остальные интеграционные сьюты `mcp-cad-fea` (итого **76/76 PASS**, `0 failed`, `4 ignored` в `spring_benchmark`):
   - `deformable_contact_tests`: **5/5 PASS** (`6.27s`);
   - `dynamic_hht_tests`: **6/6 PASS** (`2.01s`);
   - `fea_tests`: **14/14 PASS** (`27.85s`);
   - `nonlinear_elastoplastic_tests`: **4/4 PASS** (`9.04s`);
   - `fea_benchmarks`: **3/3 PASS** (`83.78s`).
6. `cargo check -p mcp-cad-server --tests`: **PASS** (`4.87s`).

---

## 3. Выявленные сопутствующие проблемы (добавлены в `TASKS.md`)

- **`P5-T57 [S]`**: Построение пар трещин и стэнсилов самоконтакта берегов (`apply_face_splitting_step_with_map`, `CrackFacePair`, `build_crack_self_contact_stencils_for_body`) сейчас ограничено статическими/квазистатическими сетками `TET4` (`!mesh.is_tet10()`), тогда как для квадратичных сеток `TET10` и динамического интегратора `HHT-α` (`crates/mcp-cad-fea/src/dynamics.rs`) расщепление граней и самоконтакт берегов внутренних трещин ещё не реализованы.
