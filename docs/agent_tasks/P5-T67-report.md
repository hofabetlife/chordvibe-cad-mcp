# Отчёт о выполнении задачи P5-T67: Сохранение бинарных `TypedArray`-буферов (`params.mesh`, `params.tool_mesh`) в `cloneDag` (`src/cad/query_optimizer.ts`)

**Статус:** ✅ ВЫПОЛНЕНО  
**Дата:** 03.12.2026  
**Компоненты:** `src/cad/dag_inspector.ts`, `src/cad/query_optimizer.ts`, `src/cad/mcp_dispatcher.ts`, `src/cad/__tests__/dag_inspector.test.ts`, `src/cad/cad_engine.test.ts`

---

## 1. Контекст и постановка проблемы

При аудите `JSON.stringify` по параметрам DAG в `P5-T42` было выявлено, что функция `cloneDag` в `src/cad/query_optimizer.ts:303-308` клонировала `n.params` через `JSON.parse(JSON.stringify(n.params || {}))`. При запуске оптимизатора (`optimizeCadFeatureTree` / MCP `optimize_feature_tree`) на деталях с узлами `stl_import` (`params.mesh`) или `boolean_*` (`params.tool_mesh`) типизированные массивы `Float32Array` / `Uint32Array` внутри `MeshGeometryData` разрушались, превращаясь в обычные JSON-объекты `{"0": ...}`, что ломало последующую пересборку DAG в `evaluateFeatureTree` (сброс `stl_import` к кубу 50 мм или пропуск `boolean_*`) и создавало лишние затраты CPU/памяти на JSON-сериализацию.

---

## 2. Выполненные изменения

1. **Общий безопасный helper `cloneDagNodeParams` в `src/cad/dag_inspector.ts`**:
   - Добавлены `cloneDagParamValue` и экспортируемая функция `cloneDagNodeParams(params)`, которая без вызова `JSON.parse(JSON.stringify(...))` сохраняет экземпляры `ArrayBuffer.isView` (`Float32Array`, `Uint32Array` и др.) и структуры `MeshGeometryData` (`isBinaryMeshGeometry`), при этом рекурсивно глубоко клонирует обычные массивы и объекты (с пропуском `undefined`-свойств).
2. **Обновление `cloneDag` в `src/cad/query_optimizer.ts` и дедупликация в `src/cad/mcp_dispatcher.ts`**:
   - В `src/cad/query_optimizer.ts` импортирована `cloneDagNodeParams` из `./dag_inspector`; в `cloneDag` удалён `JSON.parse(JSON.stringify(n.params || {}))` в пользу `cloneDagNodeParams(n.params)` (и защитного копирования `n.children`).
   - В `src/cad/mcp_dispatcher.ts` локальная реализация `cloneDagNodeParams` заменена на импорт общего helper из `./dag_inspector`.
3. **Модульные тесты (`src/cad/__tests__/dag_inspector.test.ts` и `src/cad/cad_engine.test.ts`)**:
   - В `src/cad/__tests__/dag_inspector.test.ts` добавлен тест `cloneDagNodeParams preserves TypedArray buffers and MeshGeometryData while deep-cloning plain objects/arrays (P5-T67)` (включая проверку отсутствия `JSON.parse(JSON.stringify` в `src/cad/query_optimizer.ts`).
   - В `src/cad/cad_engine.test.ts` добавлен тест `verifies P5-T67: optimizeCadFeatureTree and optimize_feature_tree preserve Float32Array/Uint32Array buffers in params.mesh and params.tool_mesh`, проверяющий:
     - `optimizeCadFeatureTree` на `stl_import` (`params.mesh`) + взаимно обратные `transform` (`R1_TRANSFORM_FUSION`, сохранение `Float32Array`/`Uint32Array`, `equivalenceVerified === true` и точный объём при `evaluateFeatureTree`);
     - `optimizeCadFeatureTree` на `box + boolean_difference` (`params.tool_mesh`) + последовательные `transform` (сохранение `Float32Array`/`Uint32Array`, `volumeDeltaPct === 0`, изоляция мутации массивов параметров);
     - сквозной вызов MCP `optimize_feature_tree` (`apply: true`) с сохранением бинарных буферов в `part.dag`.

---

## 3. Выявленные сопутствующие проблемы (заведены в `TASKS.md`)

- **`P5-T112 [S]`**: В `buildRuleOptimizedPlan` (`src/cad/query_optimizer.ts:659-665`) правило `R3_DEMORGAN_CSG_BATCH` при наличии любого `cut_hole` удаляет все узлы `boolean_difference`, даже если они содержат реальный `params.tool_mesh`, а `getBaseBoundingHalfExtents` (`query_optimizer.ts:310-337`) возвращает зашитый `[0.25, 0.25, 0.25]` для `stl_import`/`cone`/`revolve`/`spur_gear`/`wheel_rim`/`helix` вместо реального `params.mesh.boundingBox`.
- **`P5-T113 [S]`**: В `optimizeCadFeatureTree` (`src/cad/query_optimizer.ts:924-927`) условие `equivalenceVerified` требует `meshAfter.isWatertight === true`, даже когда исходная сетка до оптимизации уже имела `meshBefore.isWatertight === false` (например, после TS BSP CSG в `csg_bsp.ts`).

---

## 4. Верификация

- `npx --yes tsx --test src/cad/__tests__/dag_inspector.test.ts`: **7/7 PASS** (`0 failed`).
- `npx --yes tsx --test --test-name-pattern="verifies P5-T67|verifies P5-T41|verifies P5-T54|verifies P5-T66" src/cad/cad_engine.test.ts`: **4/4 PASS** (`0 failed`).
- `npm test`: **169/173 PASS** (те же 4 предсуществующих падения в `cad_engine.test.ts` из-за `P5-T105`; новых падений `0`).
- `npm run lint` (`tsc --noEmit`): **0** ошибок в изменённых файлах (сохраняются только 2 предсуществующие ошибки в `src/cad/__tests__/rust_scene_sync.test.ts:1239,1302`, заведённые как `P5-T106`).
- `npm run build` (`vite build`): **PASS** (`0` ошибок).
