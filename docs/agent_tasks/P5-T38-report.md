# Отчёт о выполнении задачи P5-T38

- **Задача**: `P5-T38 [S]` — Проброс нелинейных параметров Фазы 5 (`ultimate_strength_pa`, `hardening_modulus_pa`, `fracture_strain`, `fracture_energy_j_m2`, `friction_coeff`) в `LiveMaterialInfo` (`crates/mcp-cad-server/src/live_sync.rs`, `src/cad/live_sync_adapter.ts`, `src/cad/__tests__/live_sync_adapter.test.ts`)
- **Дата**: 27.11.2026
- **Статус**: ✅ DONE

## 1. Описание проблемы

Выявлено при аудите потребителей `normalizeMaterialSpec` в `P5-T31`:
- Структура `LiveMaterialInfo` в Rust (`crates/mcp-cad-server/src/live_sync.rs:76-83`) и TypeScript (`src/cad/live_sync_adapter.ts:46-53, 202-211`) содержала только 5 линейно-упругих свойств (`name`, `youngs_modulus_gpa`, `poissons_ratio`, `yield_strength_mpa`, `density_kg_m3`) и `failure_mode`, но опускала 5 нелинейных конститутивных параметров Фазы 5 (`ultimate_strength_pa`, `hardening_modulus_pa`, `fracture_strain`, `fracture_energy_j_m2`, `friction_coeff`).
- В результате при Live Sync пользовательского материала, зарегистрированного в Rust-сервере через `define_material`, эти параметры терялись при сериализации `scene.json` и заменялись расчётными дефолтами в Web Studio.

## 2. Выполненные изменения

### `crates/mcp-cad-server/src/live_sync.rs`
1. В `LiveMaterialInfo` добавлены 5 опциональных обратно совместимых полей (`#[serde(default, skip_serializing_if = "Option::is_none")]`):
   - `ultimate_strength_pa: Option<f64>`
   - `hardening_modulus_pa: Option<f64>`
   - `fracture_strain: Option<f64>`
   - `fracture_energy_j_m2: Option<f64>`
   - `friction_coeff: Option<f64>`
2. В `build_live_snapshot` все 5 полей заполняются из `p.material.*` (`Some(...)`).
3. Добавлен unit-тест `live_sync::tests::test_p5_t38_live_material_info_phase5_fields_and_legacy_compat`, проверяющий:
   - сериализацию и десериализацию `LiveSceneSnapshot` для пользовательских вязкого (`inconel_718_custom`) и хрупкого (`sic_ceramic_custom`, вкл. явные нулевые `hardening_modulus_pa: 0.0` и `friction_coeff: 0.0`) материалов с точным сохранением всех 5 нелинейных полей;
   - обратную совместимость при десериализации устаревшего 6-польного JSON `LiveMaterialInfo` (все 5 опциональных полей читаются как `None` и опускаются при обратной сериализации).

### `src/cad/live_sync_adapter.ts`
1. Интерфейс `LiveMaterialInfo` расширен опциональными полями:
   - `ultimate_strength_pa?: number | null;`
   - `hardening_modulus_pa?: number | null;`
   - `fracture_strain?: number | null;`
   - `fracture_energy_j_m2?: number | null;`
   - `friction_coeff?: number | null;`
2. В `mapRustMaterialToWebStudio` все 5 полей передаются в `normalizeMaterialSpec`, сохраняя явные значения (включая `0`) и корректный откат к `deriveNonlinearMaterialDefaults` при `undefined`/`null` в устаревших снимках.

### `src/cad/__tests__/live_sync_adapter.test.ts`
- Добавлен unit-тест `verifies P5-T38: mapRustMaterialToWebStudio preserves Phase 5 nonlinear material fields and keeps legacy fallback`, проверяющий:
  - сохранение всех 5 нелинейных параметров для пользовательского вязкого сплава (`Inconel 718 Custom`) и валидацию через `validateMaterialSpec`;
  - сохранение явных нулей (`hardening_modulus_pa: 0`, `friction_coeff: 0`) для хрупкой керамики (`SiC Ceramic Custom`);
  - обратную совместимость для устаревшего 6-польного / `null`-снимка с точным совпадением расчётных дефолтов `deriveNonlinearMaterialDefaults`.

## 3. Верификация

- `cargo test -p mcp-cad-server --lib --no-fail-fast`: **81/81 PASS** (`0 failed`, включая `live_sync::tests::test_p5_t38_live_material_info_phase5_fields_and_legacy_compat`).
- `cargo clippy -p mcp-cad-server --all-targets --no-deps`: **0 предупреждений/ошибок** в `live_sync.rs` (`1` предсуществующее `clippy::type_complexity` в `coupled_sim.rs:1312` уже заведено как `P5-T61`).
- `npx --yes tsx --test src/cad/__tests__/live_sync_adapter.test.ts src/server/__tests__/live_sync_store.test.ts`: **10/10 PASS** (`7/7` в `live_sync_adapter.test.ts` + `3/3` в `live_sync_store.test.ts`, `0 failed`).
- `npm run lint` (`tsc --noEmit`) & `npm run build` (`vite build`): **PASS** (`0` ошибок).

## 4. Обнаруженные сопутствующие задачи (добавлены в `TASKS.md`)

1. **`P5-T65 [S]`**: Обновление изменённых свойств существующих пользовательских материалов при Live Sync (`src/cad/live_sync_adapter.ts:185-200`, `src/App.tsx:1611-1619`): при повторном вызове `define_material` в Rust с тем же идентификатором `mapRustMaterialToWebStudio` возвращает раннее совпадение по `id`/`name` без обновления свойств, а `App.tsx` добавляет только отсутствующие ID (`!existingIds.has(m.id)`), оставляя в Web Studio устаревшие параметры материала до перезагрузки страницы.
