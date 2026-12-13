# Отчёт по задаче P5-T54: Поддержка повторного вычисления узлов `boolean_union` / `boolean_difference` / `boolean_intersection` по `params.tool_mesh` в `evaluateFeatureTree`

**Статус:** ✅ Выполнено  
**Дата:** 30.11.2026  

---

## 1. Описание проблемы
При аудите `evaluateFeatureTree` в `P5-T41` было выявлено, что в `switch (node.type)` ([`src/cad/primitives.ts`](../../src/cad/primitives.ts)) отсутствовали ветки обработки узлов `boolean_union`, `boolean_difference` и `boolean_intersection` (`default: break;`), несмотря на то что [`src/cad/mcp_dispatcher.ts`](../../src/cad/mcp_dispatcher.ts) сохранял снимок инструмента `params: { tool_part_id, tool_mesh }` в DAG. Из-за циклического импорта между `primitives.ts` и `csg_bsp.ts` (где `csg_bsp.ts` импортировал `computeMeshMetrics` из `primitives.ts`) булевы узлы не выполнялись повторно: смена материала (`onAssignMaterial` / `define_material`), качества тесселяции (`handleChangeQuality` / `tessellate_part`) или `modify_feature` на параметрических деталях (либо `stl_import` с комбинацией `transform` + `boolean_*`) молча отбрасывала CSG-операцию и откатывала геометрию к базовому примитиву.

---

## 2. Реализованное решение
1. **[`src/cad/mesh_metrics.ts`](../../src/cad/mesh_metrics.ts)** *(новый модуль)*:
   - Вынесены чистые функции анализа топологии и расчёта метрик меша (`TopologyAnalysis`, `analyzeMeshTopology`, `clusterPlanarFaces`, `computeMeshMetrics`), зависящие исключительно от типов [`src/types/cad.ts`](../../src/types/cad.ts), что полностью разрывает циклическую зависимость между `primitives.ts` и `csg_bsp.ts`.
2. **[`src/cad/csg_bsp.ts`](../../src/cad/csg_bsp.ts)**:
   - Импорт `computeMeshMetrics` переведён с `./primitives` на `./mesh_metrics` (строго ациклический граф модулей).
   - Быстрые ветки пустых операндов в `csgUnionMesh` и `csgDifferenceMesh` переведены на пересчёт метрик под переданную плотность `density`.
3. **[`src/cad/primitives.ts`](../../src/cad/primitives.ts)**:
   - Реэкспортируются `analyzeMeshTopology`, `computeMeshMetrics` и `TopologyAnalysis` из `./mesh_metrics` (полная обратная совместимость импортов); подключены `csgUnionMesh`, `csgDifferenceMesh`, `csgIntersectionMesh` из `./csg_bsp`.
   - Добавлен хелпер `normalizeCsgToolMesh` для валидации и нормализации `node.params.tool_mesh` (поддержка `MeshGeometryData` без копирования, `TypedArray`-вью и JSON-массивов `number[]` с восстановлением нормалей при их отсутствии).
   - Уточнена ранняя ветка сохранения `existingMesh` для `stl_import + boolean_*`: она срабатывает только при отсутствии бинарных буферов (`params.mesh` или `params.tool_mesh`, например, в Live-Sync снимках без мешей), а при наличии снимков выполняется полный детерминированный прогон DAG.
   - В `evaluateFeatureTree` реализованы ветки `boolean_union`, `boolean_difference`, `boolean_intersection`: перед CSG сбрасываются накопленные `pendingHoles`, выполняется соответствующая BSP-операция под целевую плотность `density`, и сбрасывается `basePrimitiveNode = null`, чтобы последующие узлы не перезаписывали CSG-результат аналитическим примитивом.
4. **[`src/cad/mcp_dispatcher.ts`](../../src/cad/mcp_dispatcher.ts)**:
   - В обработчиках `boolean_difference` / `boolean_union` / `boolean_intersection` добавлен вызов `backfillRootStlBaseMesh(partA.dag, partA.mesh)` перед добавлением булевого узла, чтобы legacy-детали `stl_import` без `params.mesh` сохраняли исходную сетку и поддерживали отключение/пересчёт CSG-узлов.
5. **[`src/cad/cad_engine.test.ts`](../../src/cad/cad_engine.test.ts)**:
   - Добавлен unit-тест `verifies P5-T54`, проверяющий отсутствие циклического импорта `csg_bsp.ts -> primitives.ts`, сохранение объёма и пропорциональный пересчёт `mass`/`inertiaTensor` для `boolean_difference`, `boolean_union` и `boolean_intersection` при `onAssignMaterial`, `define_material(part_id)`, `tessellate_part` (`draft -> high`), `modify_feature`, отключении булева узла, цепочках `stl_import + transform + boolean_*`, backfill для legacy `stl_import`, Live-Sync fallback без буферов, JSON-массивах `tool_mesh` и `cut_hole -> boolean_union`.

---

## 3. Выявленные сопутствующие проблемы (добавлены в `TASKS.md`)
- **`P5-T100 [S]`**: В TS `evaluateFeatureTree` ([`src/cad/primitives.ts`](../../src/cad/primitives.ts)) повторные аддитивные узлы примитивов (`node_idx >= 1`: `box`, `cylinder`, `sphere`, `cone`, `polygon_prism`, `spur_gear`, `revolve`, `wheel_rim`, `helix`) перезаписывают `currentMesh` вместо автоматического `csgUnionMesh(currentMesh, primMesh, density)` (в отличие от семантики Rust `FeatureTree` в `PROJECT_CONTEXT.md §4.2`).
- **`P5-T101 [S]`**: В `case 'transform'` внутри `evaluateFeatureTree` ([`src/cad/primitives.ts`](../../src/cad/primitives.ts)) не сбрасывается `basePrimitiveNode = null`, из-за чего последующий центрированный `cut_hole` или `cut_helical_groove` на трансформированном `cylinder`/`polygon_prism` заново генерирует нетрансформированный аналитический примитив и теряет применённую трансформацию.

---

## 4. Результаты проверок и тестов
- Целевые тесты (`npx --yes tsx --test --test-name-pattern="P5-T54|P5-T53|P5-T41|P5-T33" src/cad/cad_engine.test.ts`): **4/4 PASS** (`0 failed`).
- Полный прогон всех 15 TypeScript-сьютов (`npm test`): **166/166 PASS** (`0 failed`).
- Проверка типов и веб-сборка (`npm run lint` (`tsc --noEmit`) & `npm run build` (`vite build`)): **PASS** (`0` ошибок).
