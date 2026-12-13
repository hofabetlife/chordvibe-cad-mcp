# Отчёт о выполнении задачи P5-T74: Устранение эвристики `v > 0.5 ? v * 1e-3 : v` в `extractHelixParams` / `buildHelixKinematicsData` и ограничение `totalStrokeTarget <= jointSpan` при `jointSpan < initialGapM` (`src/cad/press_simulation.ts`)

**Статус:** ✅ ВЫПОЛНЕНО  
**Дата:** 06.12.2026  
**Компоненты:** `src/cad/press_simulation.ts`, `src/cad/__tests__/press_simulation.test.ts`

---

## 1. Контекст и постановка проблемы

При аудите `src/cad/press_simulation.ts` в ходе `P5-T47` были выявлены два дефекта:
1. В `extractHelixParams` (`src/cad/press_simulation.ts:280`) и `buildHelixKinematicsData` (`src/cad/press_simulation.ts:873`) оставалась по-параметровая эвристика `const toMeters = (v: number) => (v > 0.5 ? v * 1e-3 : v);`. Для крупногабаритных промышленных пружин с параметрами `> 0.5 м` в метрах СИ (`height`, `helix_radius`, `pitch`) значения ошибочно делились на `1000` (вплоть до отказа `buildHelixKinematicsData` из-за `rW >= R * 0.85`), а для тонкой проволоки с `wire_radius <= 0.5` в мм преобразование не выполнялось.
2. В `bakePressDestructionCache` (`src/cad/press_simulation.ts:1909-1910`) целевой ход ползуна `totalStrokeTarget = press.initialGapM + Math.min(maxAchievableCompressionM, maxNonPenetratingCompM)` не ограничивался сверху величиной `jointSpan` призматического шарнира. При `jointSpan < initialGapM` короткоходный пресс пролетал весь воздушный зазор `initialGapM` поверх предела `joint.limits`, а при `press.maxStrokeM === 0` (`bindForceN === 0`) дополнительно срабатывало ложное условие `reachesBind = effectiveMaxForceN >= 0` с генерацией фиктивного события смыкания витков и искр.

---

## 2. Выполненные изменения

1. **Единое чтение параметров спирали в метрах СИ (`src/cad/press_simulation.ts`)**:
   - Вынесены общие helper-функции `readPositiveFiniteParam` и `readHelixDagParamsInMeters(part, refAxialLengthM, refHelixRadiusM, refWireRadiusM)`. По умолчанию параметры DAG `helix` читаются строго в метрах СИ по контракту; единый масштабирующий множитель `1e-3` применяется ко всем линейным параметрам узла одновременно только если основные размеры (высота/радиус спирали/радиус проволоки/шаг) более чем в `100` раз превышают фактическую геометрию сетки в метрах СИ (legacy-нагрузки в мм, включая тонкую проволоку `wire_radius <= 0.5` мм).
   - Удалена эвристика `v > 0.5 ? v * 1e-3 : v` из `extractHelixParams` и `buildHelixKinematicsData`, обе функции экспортированы для прямого модульного тестирования.
2. **Ограничение хода ползуна и защита `reachesBind` (`src/cad/press_simulation.ts`)**:
   - Вынесен общий helper `getFinitePrismaticJointSpanM(joint)`, используемый в `detectPressAssembly` и `bakePressDestructionCache` (включая корректную обработку заблокированного шарнира с нулевым ходом `[c, c]`, `jointSpan === 0`).
   - В `bakePressDestructionCache` значение `totalStrokeTarget` ограничено сверху `jointSpanM` при наличии конечного 2-элементного кортежа `press.joint?.limits`.
   - Условие `reachesBind` защищено проверкой `press.maxStrokeM > 1e-5`, исключающей ложное срабатывание смыкания витков и искр при `jointSpan <= initialGapM`.
3. **Модульные тесты (`src/cad/__tests__/press_simulation.test.ts`)**:
   - Добавлен тест `verifies P5-T74: large helix springs (> 0.5 m) preserve SI meters without 1e-3 heuristic and short-stroke press (jointSpan < initialGapM) stops at jointSpan without false contact`, проверяющий:
     - крупную промышленную пружину (`height = 2.4 м`, `helix_radius = 0.6 м`, `pitch = 0.6 м`, `wire_radius = 0.05 м`) в `extractHelixParams`, `detectPressAssembly`, `buildHelixKinematicsData` и `bakePressDestructionCache`;
     - равномерное масштабирование legacy-параметров в мм с тонкой проволокой (`wire_radius = 0.4` мм `<= 0.5`) в `extractHelixParams` и `buildHelixKinematicsData`;
     - короткоходный пресс с `jointSpan = 0.02 м < initialGapM = 0.05 м`: остановка строго на `0.02 м`, `0` событий (`contact`/`yield_onset`/`tooth_shear`/`body_fracture`), `contactForceN === 0`, `peakStressMPa === 0`, `maxDamage === 0`;
     - заблокированный призматический шарнир `[0, 0]` (неподвижный ползун с `0` событий).

---

## 3. Выявленные сопутствующие проблемы

Новых сопутствующих проблем вне скоупа `P5-T74` не выявлено.

---

## 4. Верификация

- `npx --yes tsx --test src/cad/__tests__/press_simulation.test.ts`: **8/8 PASS** (`0 failed`).
- `npx --yes tsx --test --test-name-pattern="verifies P5-T35|verifies P5-T47" src/cad/cad_engine.test.ts`: **2/2 PASS** (`0 failed`).
- `npm test`: **175/179 PASS** (те же 4 предсуществующих падения счётчиков инструментов/воркбенчей в `src/cad/cad_engine.test.ts:509,537,1102,3218` — заведены как `P5-T105`; новых падений `0`).
- `npm run lint` (`tsc --noEmit`): **0** ошибок в изменённых файлах (сохраняются только 2 предсуществующие ошибки в `src/cad/__tests__/rust_scene_sync.test.ts:1239,1302`, заведённые как `P5-T106`).
- `npm run build` (`vite build`): **PASS** (`0` ошибок).
