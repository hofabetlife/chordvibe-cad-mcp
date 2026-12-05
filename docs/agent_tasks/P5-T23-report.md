# Отчёт о выполнении задачи P5-T23

- **Задача**: `P5-T23 [S]` — Подавление нефизического контактного удара при случайном перекрытии грубых сеток в $t=0$ и учёт геометрической жёсткости вращающихся RBE2-ступиц в `solve_dynamic_hht_coupled` (`dynamics.rs`)
- **Дата**: 27.11.2026
- **Статус**: ✅ DONE

## 1. Причины проблемы

1. **Нефизический контактный удар в $t = 0$ на грубых беззазорных сетках**:
   В `evaluate_dynamic_contacts` используется $C^1$-сглаженный квадратично-линейный штрафной закон с $\delta_{\text{smooth}} = 10^{-3} h$ и $\epsilon_n = 2 E / h$. Даже при точном касании ($g_0 = 0$) давление составляет $p_n = \frac{1}{2}\epsilon_n \delta_{\text{smooth}} = 10^{-3} E$ (~200 МПа для стали), а при случайном перекрытии грубой сетки `create_spur_gear` на $0.2\text{ мм}$ при $h = 2\text{ мм}$ — десятки гигапаскалей, что в `compute_initial_accelerations` приводит к взрыву скоростей и стагнации Ньютона.
2. **Геометрическая жёсткость вращающихся RBE2-ступиц и автоматическая эскалация $\mathbf{K}_{\text{geo}}(\boldsymbol{\sigma})$**:
   При конечных поворотах `Revolute`-пилота и высоких внутренних напряжениях ($\sigma \sim \mathcal{O}(E)$) касательная матрица Ньютона ранее опускала производную касательного вектора $\partial \mathbf{t}_i / \partial \theta = \mathbf{e} \times \mathbf{t}_i$, кинематическую кривизну ускорения/скорости $\partial \mathbf{a}_j / \partial \theta$ и $\partial \mathbf{v}_j / \partial \theta$ на ведомых узлах ступицы, а также не включала автоматически континуальную геометрическую жёсткость `include_geometric_stiffness` при росте $\sigma_{vM}/E$ или стагнации line search.

## 2. Выполненные изменения

### `crates/mcp-cad-fea/src/dynamics.rs` и `crates/mcp-cad-fea/src/lib.rs`
1. **Управление начальным перекрытием контакта в $t = 0$ (`InitialContactOverlapMode`)**:
   - Добавлен публичный (и реэкспортированный из `mcp_cad_fea`) enum `InitialContactOverlapMode`:
     - `Offset` (по умолчанию): в $t=0$ для каждого контактного узла с $g_0 < \delta_{\text{smooth}}$ фиксируется смещение $\Delta g_0 = (\delta_{\text{smooth}}(1 + 10^{-12}) - g_0)^+$ (с учётом округления IEEE-754 для строго нулевой силы $F_n(0) = 0$), после принятых шагов смещение монотонно сжимается при расхождении поверхностей с сохранением $C^1$-непрерывности;
     - `RampIn { duration_s }`: начальное смещение плавно снимается по $C^2$-косинусному закону за `duration_s`;
     - `Strict`: сохраняет прежнее строгое поведение без смещения зазора.
   - Добавлено поле `initial_overlap_mode: InitialContactOverlapMode` в `HhtOptions` (`#[serde(default)]`).
   - В `solve_dynamic_hht_coupled_with_frames` перед `compute_initial_accelerations` выполняется `detect_initial_contact_overlaps`; при обнаружении реального перекрытия ($g_0 < -10^{-12}\text{ м}$) в `report.events` записывается диагностическое событие `"initial_contact_overlap"` с числом узлов, максимальной глубиной перекрытия и выбранным режимом.
   - Смещения проброшены во все ветки `evaluate_dynamic_contacts` (`DeformableToRigid`, `DeformablePair`, включая `FrozenDeformableContact`).
2. **Симметризованная геометрическая жёсткость вращающихся `Revolute` RBE2-ступиц и автоактивация `include_geometric_stiffness`**:
   - Реализована функция `add_revolute_hub_geometric_stiffness`, добавляющая в редуцированный касательный оператор Ньютона:
     - точную кривизну остатка пилота $-\sum_{i \in \mathcal{H}} (\mathbf{e} \times \mathbf{t}_i) \cdot \mathbf{g}_i$;
     - кинематическую кривизну ускорений и скоростей ведомых узлов $\partial \mathbf{a}_j/\partial\theta = (c_0 - \dot{\theta}^2)\mathbf{t}_j + (\ddot{\theta} + 2c_1\dot{\theta})\mathbf{t}'_j$, $\partial \mathbf{v}_j/\partial\theta = c_1\mathbf{t}_j + \dot{\theta}\mathbf{t}'_j$ (точно на диагонали $(\theta,\theta)$ с взаимной компенсацией центробежного члена для свободного вращения и симметризованно на недиагональных связях согласованной массы/демпфирования Рэлея).
   - Добавлена вспомогательная функция `max_stress_to_modulus_ratio` (порог `AUTO_GEO_STIFFNESS_STRESS_RATIO = 0.01`) и автоматическая активация `step_opts.include_geometric_stiffness = true` при `options.corotated` в случаях бисекции шага, $\max(\sigma_{vM}/E) \ge 0.01$, срабатывания line search или замедления сходимости Ньютона (`iter >= 3 && r_norm > 0.5 * prev_r_norm`), с инвалидацией кэшей $LDL^T$ и истории Андерсона.
3. **Попутная гигиена**: устранены 2 предсуществующих предупреждения `clippy::needless_borrow` на `dof_sys` в `dynamics.rs` (число предупреждений `mcp-cad-fea` снижено с 16 до 15; новых предупреждений `0`).

### Тесты (`crates/mcp-cad-fea/src/dynamics.rs`, `crates/mcp-cad-fea/tests/dynamic_hht_tests.rs`)
- Unit-тесты в `dynamics::tests`:
  - `test_p5_t23_initial_overlap_offset_ramp_and_strict_policies`: проверка политик `Offset`, `RampIn` и `Strict`.
  - `test_p5_t23_revolute_hub_geometric_stiffness_matches_finite_difference`: проверка точности аналитического касательного члена $K_{\text{eff},\theta\theta}$ по центральным конечным разностям для `Lumped` и `Consistent` масс при 15% деформации, конечном повороте, HHT $\alpha = -0.05$ и демпфировании Рэлея.
- Интеграционные тесты в `tests/dynamic_hht_tests.rs`:
  - `test_p5_t23_zero_backlash_coarse_spur_gear_pair_converges_without_t0_shock`: грубая пара `create_spur_gear` (8T + 8T, $m = 4\text{ мм}$) при номинальном беззазорном межосевом расстоянии $a = m(z_1+z_2)/2 = 32\text{ мм}$ устойчиво сходится в `solve_dynamic_hht_coupled` без контактного удара в $t=0$ (`Frame 0`: 0 контактных сил, $E_k = 0$, $\sigma = 0$), с передачей вращения и момента на ведомую шестерню.
  - `test_p5_t23_initial_overlap_offset_and_ramp_in_emit_diagnostics_and_suppress_shock`: преднамеренное перекрытие $0.25\text{ мм}$ в режимах `Offset` (строгий покой $E_k < 10^{-8}\text{ Дж}$) и `RampIn` (плавное разведение без удара в $t=0$) + проверка диагностического события `"initial_contact_overlap"`.
  - `test_p5_t23_high_stress_rotating_revolute_hub_auto_geometric_stiffness`: вращающаяся упругая балка на `Revolute`-пилоте при $\sigma_{vM}/E > 3\%$ и конечном повороте $\theta > 0.25\text{ рад}$ с `include_geometric_stiffness: false` и согласованной матрицей масс.

## 3. Верификация

- `cargo test -p mcp-cad-fea --lib`: **32/32 PASS** (включая 2 новых теста `test_p5_t23_*`).
- `cargo test -p mcp-cad-fea --test dynamic_hht_tests`: **9/9 PASS** (включая 3 новых интеграционных теста `P5-T23`).
- `cargo test -p mcp-cad-fea --test fea_tests`: **14/14 PASS**.
- `cargo test -p mcp-cad-fea --test fea_benchmarks`: **3/3 PASS**.
- `cargo test -p mcp-cad-fea --test deformable_contact_tests`: **5/5 PASS**.
- `cargo test -p mcp-cad-fea --test nonlinear_elastoplastic_tests`: **4/4 PASS**.
- `cargo test -p mcp-cad-fea --test local_fracture_tests`: **8/8 PASS**.
- `cargo test -p mcp-cad-fea --test phase5_verification_suite`: **6/6 PASS** (`Benchmark 1..4` + `p5_t16` + `Benchmark 5(a..d)`).
- Итого `mcp-cad-fea`: **81/81 PASS**.
- `cargo test -p mcp-cad-server --lib sse::tests`: **6/6 PASS** (включая `test_p5_t14_bake_coupled_simulation_auto_extracts_revolute_joints_and_motor`); `cargo check -p mcp-cad-server --tests`: **PASS**.
- `cargo clippy -p mcp-cad-fea --all-targets`: **0 новых предупреждений** (`15` предсуществующих, отслеживаемых в `P5-T55`).
- `npm run lint` (`tsc --noEmit`) & `npm run build` (`vite build`): **PASS**.

## 4. Обнаруженные сопутствующие задачи

- Заведена задача **`P5-T58 [S]`** в `TASKS.md`: проброс опциональных параметров `initial_overlap_mode` (`"offset" | "ramp_in" | "strict"`) и `initial_overlap_ramp_ms` в MCP-инструмент `bake_coupled_simulation` (`crates/mcp-cad-server/src/tools/{coupled_sim.rs, mod.rs}`) и документацию `docs/MCP_API_REFERENCE.md` (сейчас инструмент использует безопасный режим по умолчанию `Offset` и возвращает диагностическое событие `"initial_contact_overlap"`, но не позволяет переопределить политику через JSON-схему).
