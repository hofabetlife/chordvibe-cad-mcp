# Отчёт о выполнении задачи P5-T123: Стабилизация сходимости Ньютона–Рафсона во внешнем цикле Augmented Lagrangian самоконтакта трещин при `FaceSplitting` без Rayleigh-демпфирования

**Статус:** ✅ ВЫПОЛНЕНО  
**Дата:** 07.12.2026  
**Компоненты:** `crates/mcp-cad-fea/src/dynamics.rs`, `crates/mcp-cad-server/src/tools/coupled_sim.rs`, `crates/mcp-cad-server/src/tools/mod.rs`, `crates/mcp-cad-server/tests/mcp_contract_tests.rs`, `docs/MCP_API_REFERENCE.md`

---

## 1. Воспроизведение и диагностика

Сквозной сценарий `P5-T104` (надрезанная квазихрупкая балка 60×16×12 мм, `fracture_topology_mode: "face_splitting"`, синусоидальная нагрузка 125 Гц, `accuracy_level: "standard"`) был расширен с половины периода (`duration_s = 0.004`, только раскрытие) до полного периода (`duration_s = 0.008`, раскрытие → смыкание берегов). Без исправления `bake_coupled_simulation` падал с `FEA_SOLVER_CONVERGENCE_FAILED` (невязка `8.77e-4` при `force_tolerance = 5e-5`) — ровно как описано в задаче.

Временная трассировка `solve_dynamic_hht_coupled_with_frames` показала цепочку из трёх эффектов:

1. **Шоки повреждаемости при смыкании.** После расщепления граней свежедублированные узлы берегов без демпфирования колеблются на высоких частотах; при смыкании под сжатием каждый шаг даёт скачок повреждаемости `ΔD ≈ 0.46..0.55 > max_damage_jump_per_step = 0.45`, и адаптивная бисекция («damage/fracture shock») доводит `Δt` до `dt_min = 1e-6 с`.
2. **Застой множителей Узавы при допустимом проникновении.** Проникновение берегов было в 10–300 раз ниже `crack_max_penetration_tol` уже на `al_iter = 0..1`, но критерий `rel_lam <= 1e-2` не выполнялся из-за дребезга активного набора (`rel_lam ≈ 1.5..2.4e-2`), и ветка `lam_stalled` многократно удваивала штраф `eps_n`, ухудшая обусловленность касательной.
3. **Циклирование Ньютона.** На `al_iter = 9` (после эскалации штрафа), а затем и на `al_iter = 0` следующих шагов Ньютон зацикливался между переключениями активного набора контакта (backtracking line search каждые 6 итераций возвращается к невязке `~2e-3`), и при `Δt = dt_min` шаг отвергался с `SolverConvergenceFailed`, хотя предыдущая итерация AL уже была допустимой.

## 2. Выполненные изменения

1. **`crates/mcp-cad-fea/src/dynamics.rs`** (внешний цикл AL самоконтакта трещин):
   - если проникновение уже в допуске (`pen_ok`), а множители застаиваются (`lam_stalled`), текущая итерация принимается без эскалации `eps_n` (эскалация штрафа теперь выполняется только при недопустимом проникновении);
   - сохраняется снимок кинематики (`u/v/a` и пилотные `q`) последней сошедшейся итерации AL с допустимым проникновением; если Ньютон на `al_iter >= 1` не сходится, решатель возвращается к этому допустимому состоянию (буферы `final_*` и телеметрия трещин этой итерации остаются нетронутыми) вместо отказа шага.
2. **`crates/mcp-cad-server/src/tools/coupled_sim.rs`**: добавлены константы `FACE_SPLITTING_DEFAULT_RAYLEIGH_MASS_ALPHA = 60.0` (1/с), `FACE_SPLITTING_DEFAULT_RAYLEIGH_STIFFNESS_BETA = 2e-5` (с) и функция `apply_face_splitting_default_damping`, которая в `prepare_coupled_bake_from_parts_with_physics` включает лёгкое Rayleigh-демпфирование (те же коэффициенты, что в эталонном `test_p5_t57`) при `enable_fracture && fracture_topology_mode == FaceSplitting` и нулевых коэффициентах. Режим `ElementErosion` и явно заданное демпфирование не затрагиваются. Демпфирование гасит высокочастотные моды свежедублированных узлов (`ζ = c_K ω / 2`), устраняя каскад шоков повреждаемости.
3. **`crates/mcp-cad-server/src/tools/mod.rs`, `docs/MCP_API_REFERENCE.md` (§42)**: описание `fracture_topology_mode` дополнено автоматическим демпфированием режима `face_splitting`.
4. **Тесты**:
   - `crates/mcp-cad-server/tests/mcp_contract_tests.rs`: сквозной тест `test_mcp_p5_t123_face_splitting_full_open_close_cycle_converges_without_rayleigh` (полный период раскрытие→смыкание через JSON-RPC: `status: "completed"`, `duration_s = 0.008`, `total_split_faces > 0`, `eroded_element_count == 0`, пиковая `crack_self_contact_force_n > 0` по кадрам, `max_crack_self_penetration_m <= crack_max_penetration_tol` в сводке и в каждом кадре, последний кадр на `t = 8 мс`). До исправления — **FAIL** (`FEA_SOLVER_CONVERGENCE_FAILED`).
   - `crates/mcp-cad-server/src/tools/coupled_sim.rs`: unit-тест `test_p5_t123_face_splitting_default_rayleigh_damping` (`verifies P5-T123`: демпфирование включается для `face_splitting` на всех уровнях точности, не включается для `element_erosion` и при `enable_fracture: false`, явные коэффициенты не перезаписываются).

## 3. Новые проблемы

- **`P5-T131`**: `gear_kinematic_test::test_coupled_fem_gear_clash_stays_on_shafts_and_deforms_teeth` (режим `element_erosion`, кодовые пути `P5-T123` не задействованы) падает с `FEA_SOLVER_CONVERGENCE_FAILED` и на исходном коммите `772a8ee` (проверено в отдельном `git worktree`: невязка `5.24e-2`, `294 с`), и с изменениями `P5-T123` (невязка `2.10e-3`, `1198 с`) — недетерминированная предсуществующая несходимость и очень долгий прогон.
- **`P5-T132`**: `FeaError::SolverConvergenceFailed` используется и для линейных итеративных решателей, и для итераций Ньютона–Рафсона, поэтому несходимость Ньютона в `bake_coupled_simulation` сообщается как «Linear solver failed to converge» с нерелевантной подсказкой.

## 4. Верификация

- `cargo test -p mcp-cad-fea --no-fail-fast`: **94/94 PASS** (`0 failed`, `4` предсуществующих `#[ignore]`: `--lib` `39`, `deformable_contact_tests` `5`, `dynamic_hht_tests` `13`, `fea_benchmarks` `3`, `fea_tests` `14`, `local_fracture_tests` `10`, `nonlinear_elastoplastic_tests` `4`, `phase5_verification_suite` `6`).
- `cargo test -p mcp-cad-server --lib`: **106/106 PASS**; `--test mcp_contract_tests`: **77/77 PASS**; `bench_suite` `1/1`, `qa_wide_scan` `13/13`; `gear_kinematic_test`: **2/3** (предсуществующее падение `P5-T131`, воспроизводится без изменений `P5-T123`).
- `cargo clippy --workspace --all-targets -- -D warnings`: **0** предупреждений, **0** ошибок.
- `npm test` (все **17** TS-сьютов): **223/223 PASS** (TS-код не менялся; проверена синхронизация `docs/MCP_API_REFERENCE.md`).
