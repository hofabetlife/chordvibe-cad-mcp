# Отчёт о выполнении задачи P5-T24

- **Задача**: `P5-T24 [S]` — Синхронизация единиц Фазы 5 в верхнеуровневом `description` инструмента `define_material` и добавление алиаса `hardening_modulus_gpa` (`crates/mcp-cad-server/src/tools/{mod.rs, cad.rs}`)
- **Дата**: 27.11.2026
- **Статус**: ✅ DONE

## 1. Описание проблемы

Выявлено при аудите `define_material` в `P5-T17`:
1. Верхнеуровневая строка `description` инструмента `define_material` (`crates/mcp-cad-server/src/tools/mod.rs`) в блоке `Units:` перечисляла только 4 базовых линейно-упругих параметра (`young_modulus_gpa`, `poisson_ratio`, `yield_strength_mpa`, `density_kg_m3`) и не документировала конститутивные параметры Фазы 5 (`ultimate_strength_mpa`/`ultimate_strength_pa`, `hardening_modulus_gpa`/`hardening_modulus_pa`, `fracture_strain`, `fracture_energy_j_m2`, `friction_coeff`, `failure_mode`).
2. Для предела прочности поддерживались оба масштаба (`ultimate_strength_pa` в Па и `ultimate_strength_mpa` в МПа), тогда как модуль изотропного упрочнения $H$ принимался только в паскалях (`hardening_modulus_pa`), хотя `young_modulus_gpa` задаётся в ГПа.

## 2. Выполненные изменения

### `crates/mcp-cad-server/src/tools/mod.rs`
1. Обновлена верхнеуровневая строка `description` инструмента `define_material`:
   - В блок `Units:` добавлены все конститутивные параметры Фазы 5 с явными единицами измерения и допустимыми диапазонами (`ultimate_strength_mpa` в `MPa`, `ultimate_strength_pa` в `Pa`, `hardening_modulus_gpa` в `GPa`, `hardening_modulus_pa` в `Pa`, `fracture_strain` безразмерный, `fracture_energy_j_m2` в `J/m^2`, `friction_coeff` безразмерный, `failure_mode: 'ductile' | 'brittle'`).
   - В `Example:` добавлены `ultimate_strength_mpa` и `hardening_modulus_gpa`; расширен блок `Common errors:`.
2. В `input_schema.properties` инструмента `define_material` добавлено опциональное числовое поле `hardening_modulus_gpa` (`GPa`, `>= 0`, конвертируется в `Pa` через `* 1e9` при отсутствии `hardening_modulus_pa`), а в описании `hardening_modulus_pa` уточнён приоритет при одновременной передаче обоих полей.

### `crates/mcp-cad-server/src/tools/cad.rs`
1. В обработчике `define_material` добавлена обработка опционального аргумента `hardening_modulus_gpa` (`material.hardening_modulus_pa = h_gpa * 1.0e9`, при отсутствии `hardening_modulus_pa` — аналогично паре `ultimate_strength_pa`/`ultimate_strength_mpa`).
2. В объект `properties` JSON-ответа добавлено поле `"hardening_modulus_gpa": hardening_modulus_pa / 1.0e9`.
3. Добавлен unit-тест `tools::cad::tests::test_p5_t24_define_material_hardening_modulus_gpa_and_ultimate_strength_mpa`, проверяющий:
   - регистрацию материала с `hardening_modulus_gpa` и `ultimate_strength_mpa` и точность конвертации в `Pa` / `GPa` / `MPa` в ответе и реестре `state.materials`;
   - явное задание `hardening_modulus_gpa: 0.0` (переопределение дефолта $0.01\,E$);
   - приоритет `hardening_modulus_pa` над `hardening_modulus_gpa` при одновременной передаче;
   - отклонение отрицательного `hardening_modulus_gpa` с `ServerError::InvalidArgument`.

### Тесты и документация
- `crates/mcp-cad-server/tests/mcp_contract_tests.rs`:
  - В `test_mcp_define_material` добавлены JSON-RPC проверки регистрации материала с `hardening_modulus_gpa` + `ultimate_strength_mpa` и отклонения отрицательного `hardening_modulus_gpa`.
  - В `test_mcp_p2_t10_initialize_instructions_and_tool_descriptions_contract` добавлена ветка проверки `define_material` на наличие всех 8 параметров Фазы 5 в `description` и поля `hardening_modulus_gpa` с `GPa` в `inputSchema`.
- `docs/MCP_API_REFERENCE.md`: обновлена секция `### 25. define_material` (добавлена строка `hardening_modulus_gpa` в таблицу входных параметров, уточнён приоритет `hardening_modulus_pa` и добавлено `"hardening_modulus_gpa": 2.5` в пример JSON-ответа).
- `SKILL.md` и `PROJECT_CONTEXT.md`: синхронизированы упоминания `hardening_modulus_gpa` в описании `define_material`.
- `src/cad/cad_engine.test.ts`: в тесте `verifies P5-T27` добавлена проверка соответствия `properties.hardening_modulus_gpa` в примере ответа `MCP_API_REFERENCE.md`.

## 3. Верификация

- `cargo test -p mcp-cad-server --lib`: **79/79 PASS** (`0 failed`, включая `test_p5_t24_define_material_hardening_modulus_gpa_and_ultimate_strength_mpa`).
- `cargo test -p mcp-cad-server --test mcp_contract_tests`: **63/63 PASS** (`0 failed`, включая `test_mcp_define_material` и `test_mcp_p2_t10_initialize_instructions_and_tool_descriptions_contract`).
- `cargo clippy -p mcp-cad-server --all-targets --no-deps -- -D warnings`: **0 предупреждений/ошибок** в `mod.rs`, `cad.rs` и `mcp_contract_tests.rs` (выявлено 1 предсуществующее предупреждение `clippy::type_complexity` в `coupled_sim.rs:1312`, заведено как `P5-T61`).
- `npx --yes tsx --test --test-name-pattern="P5-T27|P5-T31|P5-T32|P5-T37|P5-T40" src/cad/cad_engine.test.ts`: **5/5 PASS**.
- `npm run lint` (`tsc --noEmit`) & `npm run build` (`vite build`): **PASS** (`0` ошибок).

## 4. Обнаруженные сопутствующие задачи (добавлены в `TASKS.md`)

1. **`P5-T59 [S]`**: Поддержка алиаса `hardening_modulus_gpa` в TypeScript `normalizeMaterialSpec` (`src/cad/materials.ts:437-442`) и возврат `hardening_modulus_gpa` / `ultimate_strength_mpa` в TS `define_material` (`src/cad/mcp_dispatcher.ts:1405-1417`) в паритете с Rust `cad.rs`.
2. **`P5-T60 [S]`**: Строгая валидация типов ненулевых (`!is_null()`) опциональных параметров Фазы 5 (`failure_mode`, `name`, `ultimate_strength_pa`/`mpa`, `hardening_modulus_pa`/`gpa`, `fracture_strain`, `fracture_energy_j_m2`, `friction_coeff`) в Rust `define_material` (`crates/mcp-cad-server/src/tools/cad.rs:3555-3599`) вместо молчаливого фолбэка на дефолты.
3. **`P5-T61 [S]`**: Устранение предсуществующего предупреждения `clippy::type_complexity` в `crates/mcp-cad-server/src/tools/coupled_sim.rs:1312` (`HashMap<String, Vec<(String, [f64; 3], Option<f64>)>>`), блокирующего `cargo clippy -p mcp-cad-server --all-targets --no-deps -- -D warnings`.
