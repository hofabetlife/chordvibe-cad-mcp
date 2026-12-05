# Отчёт о выполнении задачи P5-T65: Обновление изменённых свойств существующих пользовательских материалов при Live Sync

**Статус:** ✅ ВЫПОЛНЕНО  
**Дата:** 02.12.2026  
**Компоненты:** `src/cad/live_sync_adapter.ts`, `src/App.tsx`, `src/cad/__tests__/live_sync_adapter.test.ts`

---

## 1. Контекст и постановка проблемы

При аудите цепочки Live Sync пользовательских материалов в `P5-T38` был выявлен дефект:
1. В `mapRustMaterialToWebStudio` (`src/cad/live_sync_adapter.ts:185-200`) при первом совпадении `id`/`name` (или алиаса) с элементом `existingMaterials` выполнялся ранний возврат `{ materialId: existing.id }` без сравнения линейных и нелинейных параметров Фазы 5.
2. В `applyLiveSnapshot` (`src/App.tsx:1611-1619, 1722-1730`) новые материалы добавлялись через `workingMaterials.push(...)` и фильтрацию `!existingIds.has(m.id)` в `setMaterials`, из-за чего повторный вызов `define_material` в Rust для уже существующего пользовательского материала или переопределённого пресета оставлял устаревшие параметры в Web Studio до перезагрузки страницы (включая `getMaterialById` и кэш STL-мешей).

---

## 2. Выполненные изменения

1. **Детекция расхождения свойств и upsert материалов в `src/cad/live_sync_adapter.ts`**:
   - Добавлены хелперы `materialNumbersMatch` (допуск `1e-12 + 1e-9 * max(|a|, |b|)`), `normalizeLiveFailureMode` и `hasMaterialPropertyDivergence`, проверяющие все линейно-упругие свойства (`density`, `youngsModulus`, `poissonsRatio`, `yieldStrength`), `failureMode` и присутствующие нелинейные параметры Фазы 5 (`ultimate_strength_pa`, `hardening_modulus_pa`, `fracture_strain`, `fracture_energy_j_m2`, `friction_coeff`).
   - Обновлена `mapRustMaterialToWebStudio`: при совпадении `existing` и отсутствии расхождения по-прежнему возвращается `{ materialId: existing.id }` (сохраняя обратную совместимость с legacy 6-польными снимками и неизменными пресетами); при расхождении физических свойств формируется валидный обновлённый `MaterialSpec` (с сохранением `id`, метаданных/PBR-свойств существующего пресета и пересчётом или сохранением фолбэков Фазы 5) и возвращается `{ materialId: existing.id, customMaterial: updatedMaterial }`.
   - Экспортирован чистый хелпер `upsertMaterialsList(existing, updates)`, обновляющий существующие записи по `id` на месте (без дубликатов и с сохранением порядка) и добавляющий новые.

2. **Синхронизация состояния материалов и плотности STL-кэша в `src/App.tsx`**:
   - В `applyLiveSnapshot` (`src/App.tsx`) список `workingMaterials` и состояние `materials` (`setMaterials` и `materialsRef.current`) обновлены на `upsertMaterialsList(...)`, чтобы последующие детали в том же снимке и активный каталог материалов сразу получали обновлённые свойства.
   - Для кэшированных в `liveStlCacheRef` мешей добавлен вызов `rescaleMeshForDensity(mesh, matSpec.density)`, гарантирующий пересчёт `mass` и `inertiaTensor` при изменении плотности материала без повторной загрузки STL.

3. **Unit-тесты в `src/cad/__tests__/live_sync_adapter.test.ts`**:
   - Добавлен тест `verifies P5-T65: mapRustMaterialToWebStudio and upsertMaterialsList update existing custom and overridden preset materials on divergence`, покрывающий: первичную регистрацию пользовательского сплава, идемпотентность при неизменных параметрах, обновление линейных и нелинейных свойств (вкл. `failure_mode`, нулевой `hardening_modulus_pa = 0`, `fracture_strain`), отсутствие ложного срабатывания на неизменном 11-польном пресете, переопределение встроенного пресета `steel_1045` с сохранением PBR-метаданных, legacy 6-польное обновление с сохранением `σ_u >= σ_y` и работу `upsertMaterialsList`.

---

## 3. Верификация

- `npx --yes tsx --test src/cad/__tests__/live_sync_adapter.test.ts src/server/__tests__/live_sync_store.test.ts`: **11/11 PASS** (`0 failed`, включая `verifies P5-T65`).
- `npm run lint` (`tsc --noEmit`): **0** ошибок в изменённых файлах (`src/cad/live_sync_adapter.ts`, `src/App.tsx`, `src/cad/__tests__/live_sync_adapter.test.ts`; сохраняются только 2 предсуществующие ошибки в `src/cad/__tests__/rust_scene_sync.test.ts:1239,1302`, заведённые как `P5-T106`).
- `npm run build` (`vite build`): **PASS** (`0` ошибок).
- Живая браузерная проверка (`Playwright Chromium 1440×900` на `http://localhost:3000`): последовательная отправка двух снимков `POST /api/live-sync/push` с `Inconel 718 Live` (`200 ГПа / 1035 МПа / 8190 кг/м³` → `245 ГПа / 1250 МПа / 8400 кг/м³`) подтвердила обновление массы детали (`1.02 кг → 1.05 кг`) и параметров материала в UI без перезагрузки страницы и без дублирования записи материала.
