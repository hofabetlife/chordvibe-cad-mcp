# Отчёт о выполнении задачи P5-T51

## Цель задачи
Устранить тихие фолбэки при валидации отрицательных и нечисловых/нецелых параметров в `bake_coupled_simulation` и `query_simulation_frame`, масштабировать допуски `fixed_faces[].tolerance` и `loads[].tolerance` по активной единице длины `length_unit` (с документированием в JSON-схеме и справочнике API), синхронизировать док-комментарий `CoupledAccuracyLevel::Ultra` с `mesh_preset()` и покрыть контракт unit- и JSON-RPC тестами.

## Выполненные изменения
1. **`crates/mcp-cad-server/src/tools/coupled_sim.rs`**:
   - **Синхронизация док-комментария `CoupledAccuracyLevel::Ultra`**: исправлено описание варианта `Ultra` (`MeshDensity::Medium` → `MeshDensity::Coarse`), чтобы оно соответствовало `mesh_preset()` (`(MeshDensity::Coarse, AccuracyMode::High)`).
   - **Строгие хелперы парсинга**: добавлены `parse_opt_f64_value`, `parse_opt_f64` и `parse_opt_u64`, трактующие отсутствие поля и явный `Value::Null` как опущенное значение (`Ok(None)`), а любые нечисловые, бесконечные, отрицательные или дробные (для целочисленных `u64`) значения — как ошибку `ServerError::InvalidArgument("Invalid '<field>': ...")`.
   - **Строгая валидация параметров `bake_coupled_simulation`**:
     - В `prepare_coupled_bake_from_parts_with_physics` переведены на строгий парсинг `duration_s`, `hht_alpha`, `dt_ms`, `dt_min_ms`, `dt_max_ms`, `output_fps`, `max_frames`, `contact_friction` (валидируется заранее до построения сетки и отклоняет `< 0.0` или нечисловые значения вместо тихого фолбэка к `0.2`) и `wait_timeout_ms`.
     - В ветке `action == "status"` функции `bake_coupled_simulation` также включена строгая валидация `wait_timeout_ms` через `parse_opt_u64`.
   - **Масштабирование `tolerance` по `length_unit`**:
     - В `prepare_coupled_bake_from_parts_with_physics` вычисляется `tol_scale = unit.to_meters_factor()`, а явные `fixed_faces[].tolerance` и `loads[].tolerance` строго валидируются (`> 0.0`, конечное число) и переводятся в метры СИ (`t * tol_scale`) перед передачей в `DirichletConstraint::FixedAabbFace` и `NeumannLoad::AabbFaceForce`; удалена заглушка `let _ = unit;`.
   - **Строгая валидация `frame_index` и `time_s` в `query_cached_frame_from_manager`**:
     - Отрицательные целочисленные `frame_index` (например, `-1`) больше не проваливаются в последний кадр, а возвращают `FRAME_OUT_OF_RANGE: frame_index <neg> must be >= 0 (available frames [0..N])`.
     - Дробные и нечисловые значения `frame_index` (`0.5`, `"0"`, `true`, `[]`, `{}`) возвращают `Invalid 'frame_index': must be a non-negative integer`.
     - Явные нечисловые или отрицательные значения `time_s` возвращают `Invalid 'time_s'`.
     - Опущенные или `null` значения `frame_index` / `time_s` по-прежнему возвращают последний рассчитанный кадр.
   - **Unit-тесты (`tools::coupled_sim::tests`)**: добавлены 4 unit-теста (`test_p5_t51_ultra_mesh_preset_matches_contract`, `test_p5_t51_tolerance_scales_with_length_unit_and_rejects_invalid`, `test_p5_t51_strict_numeric_and_integer_validation_in_bake_and_status`, `test_p5_t51_query_frame_rejects_negative_and_invalid_frame_index_and_time_s`).
2. **`crates/mcp-cad-server/src/error.rs`**:
   - В `map_invalid_argument_error` добавлено отображение префикса `FRAME_OUT_OF_RANGE` в структурированный `ErrorBody` с `code == "FRAME_OUT_OF_RANGE"` и `param == Some("frame_index")`, а также unit-тест `test_p5_t51_to_error_body_frame_out_of_range`.
3. **`crates/mcp-cad-server/src/tools/mod.rs` и `docs/MCP_API_REFERENCE.md`**:
   - В верхнеуровневом `description` (`Units:`) и описаниях свойств `fixed_faces` и `loads` инструмента `bake_coupled_simulation` в `mod.rs`, а также в таблице §42 (`fixed_faces`, `loads`, `length_unit`) справочника `docs/MCP_API_REFERENCE.md` задокументировано, что опциональный положительный `tolerance` задаётся в активной единице `length_unit` (`"mm"` по умолчанию или `"m"`).
4. **`crates/mcp-cad-server/tests/mcp_contract_tests.rs`**:
   - Добавлен сквозной JSON-RPC тест `test_mcp_p5_t51_coupled_sim_strict_validation_and_tolerance_units`, проверяющий схему `tools/list`, отклонение отрицательных/нечисловых/нецелых параметров в `bake_coupled_simulation` (`bake` и `status`), отклонение невалидного `tolerance`, успешный прогон с `tolerance` в `mm`, возврат `FRAME_OUT_OF_RANGE` на `frame_index: -1`, `INVALID_ARGUMENT` на дробный/строковый/булев `frame_index` и невалидный `time_s`, а также работу `frame_index: null`.

## Верификация
- `cargo test -p mcp-cad-server --lib p5_t51 --no-fail-fast`: **5/5 PASS** (`0 failed`).
- `cargo test -p mcp-cad-server --lib --no-fail-fast`: **86/86 PASS** (`0 failed`).
- `cargo test -p mcp-cad-server --test mcp_contract_tests --no-fail-fast`: **66/66 PASS** (`0 failed`).
- `cargo clippy -p mcp-cad-server --all-targets --no-deps`: **0 новых предупреждений** (остаётся только предсуществующее `clippy::type_complexity` в `coupled_sim.rs:1362`, отслеживаемое в `P5-T61`).
- `npx --yes tsx --test --test-name-pattern="P5-T39|P5-T52" src/cad/cad_engine.test.ts`: **2/2 PASS** (`0 failed`).
- `npm run lint` (`tsc --noEmit`) & `npm run build` (`vite build`): **PASS** (`0` ошибок).

## Выявленные сопутствующие проблемы (добавлены в `TASKS.md`)
- **`P5-T84 [S]`**: В `crates/mcp-cad-server/src/error.rs` (`map_invalid_argument_error`) отсутствуют ветки маршрутизации для префиксов `SIMULATION_NOT_FOUND` и `JOB_NOT_FOUND` (которые эмитируются `coupled_sim.rs` и `sse.rs` и документированы в `mod.rs:1827, 1962`), из-за чего в JSON-RPC `ErrorEnvelope` возвращается общий код `"INVALID_ARGUMENT"` вместо `"SIMULATION_NOT_FOUND"` / `"JOB_NOT_FOUND"`.
- **`P5-T85 [S]`**: Остальные нечисловые опциональные параметры в `coupled_sim.rs` (`action`, `accuracy_level`, `mass_matrix`, `linear_solver`, `mesh_density`, булевы флаги `enable_*`/`corotated`/`use_physics_joints`/`async_mode`/`wait_for_new_frame`/`include_*`, массивы/объекты `part_ids`/`fixed_faces`/`loads`/`initial_velocities`/`force_curve.*`, строки `simulation_id`/`job_id`/`part_id`) при явной передаче значения неверного JSON-типа всё ещё молча откатываются к дефолтам через `.and_then(...)` вместо возврата `ServerError::InvalidArgument`.
