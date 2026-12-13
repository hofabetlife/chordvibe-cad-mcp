# Отчёт о выполнении задачи P5-T101: Сброс `basePrimitiveNode = null` после `case 'transform'` в `evaluateFeatureTree` (`src/cad/primitives.ts`)

**Статус:** ✅ ВЫПОЛНЕНО  
**Дата:** 06.12.2026  
**Компоненты:** `src/cad/primitives.ts`, `src/cad/cad_engine.test.ts`

---

## 1. Контекст и постановка проблемы

В функции [`evaluateFeatureTree`](../../src/cad/primitives.ts) (`src/cad/primitives.ts`) для оптимизированного построения осесимметричных отверстий и резьбы на единичном примитиве (`cylinder` / `polygon_prism`) хранится ссылка `basePrimitiveNode`. Ветки `case 'cut_hole'` (при центрированном отверстии `Math.hypot(pos[0], pos[2]) < 1e-3`) и `case 'cut_helical_groove'` пересоздают деталь напрямую из `basePrimitiveNode.params` через `createRevolveMesh` / `createPolygonPrismMesh`.

В ветке `case 'transform'` переменная `basePrimitiveNode` не сбрасывалась в `null` после вызова `applyTransformToMesh`. В результате для цепочки `[cylinder | polygon_prism, transform, cut_hole]` (а также при `cut_helical_groove` на трансформированной заготовке `polygon_prism`) последующий центрированный вырез пересоздавал исходный нетрансформированный примитив в начале координат, полностью теряя ранее применённые сдвиг, поворот и масштабирование.

---

## 2. Выполненные изменения

1. **Сброс `basePrimitiveNode` в [`src/cad/primitives.ts`](../../src/cad/primitives.ts)**:
   - В ветке `case 'transform'` функции `evaluateFeatureTree` после `currentMesh = applyTransformToMesh(currentMesh, tr, rot, sc, density);` добавлен сброс `basePrimitiveNode = null;` (согласованно с ветками `boolean_*`, `subdivide_mesh`, `sculpt_stroke` и последовательным объединением аддитивных примитивов из `P5-T100`).
2. **Автотест в [`src/cad/cad_engine.test.ts`](../../src/cad/cad_engine.test.ts)**:
   - Добавлен тест `verifies P5-T101: resetting basePrimitiveNode after transform preserves translated/rotated/scaled geometry for subsequent cut_hole and cut_helical_groove`, проверяющий:
     1. `[cylinder, transform(translation), cut_hole(position: [0, 0, 0])]` сохраняет смещённый bounding box и центр масс в `X = 0.1 м` вместо отката к началу координат;
     2. `[cylinder, transform(rotation_deg: [0, 0, 90], scale: [1, 1.5, 1]), cut_hole(position: [0, 0, 0])]` сохраняет повёрнутые и масштабированные габариты и сверлит сквозное отверстие (`eulerGenus >= 1`);
     3. `[polygon_prism, transform(translation), cut_hole]` сохраняет сдвинутые координаты при отверстии в `[0, 0, 0]` и сверлит отверстие при выровненном `position: [0.05, 0, 0]`;
     4. `[polygon_prism, transform(translation), cut_helical_groove(profile_type: 'v_thread')]` не откатывает призму к нетрансформированному состоянию;
     5. сквозной сценарий MCP `add_feature_primitive(cylinder)` → `transform_part` → `cut_hole` через `executeMcpToolOnEngineState`.

---

## 3. Выявленные сопутствующие проблемы (заведены в `TASKS.md`)

- **`P5-T121 [S]`**: В `evaluateFeatureTree` (`src/cad/primitives.ts`) при установке `position`/`rotation_deg` непосредственно в параметрах корневого примитива (`currentMesh === null`, `cylinder`/`polygon_prism`) всё равно сохраняется `basePrimitiveNode = node`, поэтому последующий `cut_hole` в `[0, 0, 0]` перезаписывает деталь нетрансформированным примитивом из `basePrimitiveNode.params`.
- **`P5-T122 [S]`**: В `case 'cut_helical_groove'` (`src/cad/primitives.ts`) ветка `else if (basePrimitiveNode?.type === 'cylinder' || profileType === 'circular')` при значении по умолчанию `profile_type = 'circular'` безусловно перезаписывает `currentMesh` через `createHelicalDrillMesh(...)` в начале координат даже при `basePrimitiveNode === null` (после `transform`, `boolean_*` или `csgUnionMesh`), теряя накопленную геометрию и трансформацию.

---

## 4. Верификация

- `npx --yes tsx --test --test-name-pattern="verifies P5-T101|verifies P5-T100|verifies P5-T99|verifies P5-T54|verifies P5-T53|verifies P5-T41" src/cad/cad_engine.test.ts`: **6/6 PASS** (`0 failed`).
- `npm test` (15 TS-сьютов из `package.json`): **189/193 PASS** (сохраняются только 4 предсуществующих падения счётчиков инструментов/воркбенчей в `src/cad/cad_engine.test.ts:515,543,1108,3224`, заведённые как `P5-T105`; новых падений `0`).
- `npm run lint` (`tsc --noEmit`): **0** ошибок в изменённом и новом коде (сохраняются только 2 предсуществующие ошибки в `src/cad/__tests__/rust_scene_sync.test.ts:1239,1302`, заведённые как `P5-T106`).
- `npm run build` (`vite build`): **PASS** (`0` ошибок).
