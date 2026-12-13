# Отчёт о выполнении задачи P5-T112: Защита `boolean_difference` с `params.tool_mesh` в `R3` и реальный AABB в `getBaseBoundingHalfExtents` (`src/cad/query_optimizer.ts`)

**Статус:** ✅ ВЫПОЛНЕНО  
**Дата:** 06.12.2026  
**Компоненты:** `src/cad/query_optimizer.ts`, `src/cad/cad_engine.test.ts`

---

## 1. Контекст и постановка проблемы

При аудите [`src/cad/query_optimizer.ts`](../../src/cad/query_optimizer.ts) в ходе [`P5-T67`](P5-T67-report.md) были выявлены две ошибки в RBO-оптимизаторе `buildRuleOptimizedPlan`:
1. Правило `R3_DEMORGAN_CSG_BATCH` при наличии любого узла `cut_hole` (`hasCutHole = true`) безусловно удаляло **все** узлы `boolean_difference`, включая те, которые несут реальный бинарный буфер `params.tool_mesh` (независимое 3D CSG-вычитание другой детали, а не фиктивный маркер из `AI_UNOPTIMIZED_SCENARIOS`).
2. Функция `getBaseBoundingHalfExtents` возвращала зашитый полугабарит `[0.25, 0.25, 0.25]` для `stl_import`, `cone`, `revolve`, `spur_gear`, `wheel_rim` и `helix` вместо чтения `params.mesh.boundingBox` или аналитических размеров примитива, из-за чего правило `R2_AABB_DEAD_OP_CULLING` ошибочно отбрасывало валидные отверстия на крупных деталях (`> 0.5 м`).

---

## 2. Выполненные изменения

1. **Защита реальных CSG-узлов `boolean_difference` в `R3` ([`src/cad/query_optimizer.ts`](../../src/cad/query_optimizer.ts))**:
   - Добавлен helper `hasExecutableToolMesh`, проверяющий наличие валидных непустых массивов `vertices` (`length >= 9`) и `indices` (`length >= 3`) в `params.tool_mesh` (включая `TypedArray` и обычные массивы), в полном соответствии с условием исполнения CSG в `evaluateFeatureTree`.
   - В `buildRuleOptimizedPlan` правило `R3_DEMORGAN_CSG_BATCH` пропускает только маркерные `boolean_difference` без исполняемого `params.tool_mesh`, сохраняя реальные CSG-вычитания с `tool_mesh` даже при наличии узлов `cut_hole`.

2. **Реальный расчёт AABB в `getBaseBoundingHalfExtents` ([`src/cad/query_optimizer.ts`](../../src/cad/query_optimizer.ts))**:
   - Добавлены helpers `finiteOr` и `getStlMeshHalfExtents`; функция `getBaseBoundingHalfExtents` экспортирована и вычисляет консервативные полугабариты `[hx, hy, hz]` в метрах:
     - `stl_import`: из `params.mesh.boundingBox` (`max(|min|, |max|)` по каждой оси, безопасно для смещённых от нуля STL-деталей) или по `params.mesh.vertices` при отсутствии `boundingBox` (с фолбэком `[0.25, 0.25, 0.25]` при пустом `mesh`);
     - `cone`: `[max(|radius_bottom|, |radius_top|), |height| / 2, max(|radius_bottom|, |radius_top|)]`;
     - `revolve`: `[maxR, maxR, maxAbsZ]` по точкам `profile` (с учётом `inner_radius`), либо `[bulb_diameter / 2, bulb_diameter / 2, total_height / 2]` для профиля лампы;
     - `spur_gear`: `outerRadius = (teeth * 0.5 + 1.0) * module * 0.001` по X/Y и `face_width / 2 + (hasHub ? hub_length : 0)` по Z;
     - `wheel_rim`: `max(rim_diameter * 0.5 * 1.04, flange_diameter * 0.5)` по X/Y и `rim_width / 2` по Z;
     - `helix` / `coil_spring`: `[helixRadius + wireRadius, height / 2 + wireRadius, helixRadius + wireRadius]` с учётом алиасов (`coil_radius`, `mean_radius`, `mean_diameter`, `free_length`, `turns`, `active_coils`), `position` и `rotation_deg`.

3. **Автотесты ([`src/cad/cad_engine.test.ts`](../../src/cad/cad_engine.test.ts))**:
   - Добавлен тест `verifies P5-T112: R3 preserves boolean_difference with params.tool_mesh when cut_hole is present and getBaseBoundingHalfExtents computes real AABBs`, проверяющий:
     - сохранение `boolean_difference` с `Float32Array`/`Uint32Array` `params.tool_mesh` в `bestPlan.dag` при наличии `cut_hole` и нулевую погрешность объёма;
     - выборочное удаление только маркерного `boolean_difference` при одновременном наличии реального и маркерного узлов с `cut_hole`;
     - прямые вычисления `getBaseBoundingHalfExtents` для `stl_import` (центрированный, смещённый, `vertices`-only, пустой), `cone`, `revolve` (`profile` и fallback), `spur_gear`, `wheel_rim`, `helix`;
     - сквозной прогон `optimizeCadFeatureTree` на крупных (`> 0.5 м`) `stl_import`, `cone`, `revolve`, `spur_gear`, `wheel_rim` и `helix`: валидные отверстия на расстоянии `> 0.27 м` от начала координат сохраняются (`R2_AABB_DEAD_OP_CULLING` не срабатывает), а реально выходящие за габарит отверстия продолжают отсекаться.

---

## 3. Верификация

Все проверки выполнены после финальных правок:
- `npx --yes tsx --test --test-name-pattern="verifies P5-T112|verifies P5-T67|Query Optimizer|verifies P0-T9" src/cad/cad_engine.test.ts`: **2/2 PASS** (`0 failed`).
- `npm test` (все 15 TS-сьютов в `package.json`): **196/196 PASS** (`0 failed`, 100% PASS).
- `npm run lint` (`tsc --noEmit`): **PASS** (`0` ошибок во всём проекте, exit code `0`).
- `npm run build` (`vite build`): **PASS** (`0` ошибок).
- `npx --yes tsx --test --test-name-pattern="verifies P5-T52|verifies P5-T83" src/cad/cad_engine.test.ts`: проверено после обновления документации (**2/2 PASS**).
