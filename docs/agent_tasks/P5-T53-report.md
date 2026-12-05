# Отчёт по задаче P5-T53: Сохранение исходного `params.mesh` в `handleImportStlFile` и проброс/дозаполнение `part.mesh` в `evaluateFeatureTree` (`cut_hole`, `cut_helical_groove`, `modify_feature`, `transform_part`)

**Статус:** ✅ Выполнено  
**Дата:** 30.11.2026  

---

## 1. Описание проблемы
При аудите всех источников и потребителей `stl_import` в `P5-T41` были выявлены два дефекта в TypeScript-слое Web Studio:
1. В `handleImportStlFile` ([`src/App.tsx`](../../src/App.tsx)) корневой узел `stl_import` создавался с `params: { filename: file.name, triangles: parsedMesh.triangleCount }` без поля `mesh: parsedMesh` (в отличие от `buildStandaloneNativeStlPart`, `hydrateImportedStlPartInScene` и `mcp_dispatcher.ts:import_stl`). При применении `transform_part` и последующей смене материала (`onAssignMaterial`) функция `evaluateFeatureTree` брала уже трансформированный `existingMesh` как базу и повторно применяла `transform`.
2. В [`src/cad/mcp_dispatcher.ts`](../../src/cad/mcp_dispatcher.ts) обработчики `cut_hole`, `cut_helical_groove` и `modify_feature` вызывали `evaluateFeatureTree(nextDag, state.quality, getDensity(part.materialId))` без 4-го аргумента `part.mesh`, а `transform_part` при непустом `part.dag` с корневым `stl_import` без `params.mesh` не сохранял исходную сетку до трансформации. В результате на STL-детали без `params.mesh` геометрия сбрасывалась на куб `50 мм` либо подвергалась двойной трансформации.

---

## 2. Реализованное решение
1. **[`src/cad/native_bridge.ts`](../../src/cad/native_bridge.ts)**:
   - Добавлен чистый конструктор `buildUploadedStlPart(fileName, parsedMesh, fallbackId?)`, формирующий `CadPart` для локально загруженного `.stl` с сохранением `mesh: parsedMesh` в `node_stl.params` (`filename`, `triangles`, `mesh`).
2. **[`src/App.tsx`](../../src/App.tsx)**:
   - `handleImportStlFile` переведён на `buildUploadedStlPart(file.name, parsedMesh)`.
3. **[`src/cad/mcp_dispatcher.ts`](../../src/cad/mcp_dispatcher.ts)**:
   - Добавлены хелперы `hasValidMeshGeometry` и `backfillRootStlBaseMesh(dag, currentMesh)`: если в `dag` активен единственный корневой узел `stl_import` без заполненного `params.mesh`, перед добавлением мутирующего узла (`transform_part`, `cut_hole`, `cut_helical_groove`) в него сохраняется исходный `part.mesh`.
   - В обработчиках `cut_hole`, `cut_helical_groove` и `modify_feature` во все вызовы `evaluateFeatureTree(...)` добавлен 4-й аргумент `part.mesh`.
4. **[`src/cad/cad_engine.test.ts`](../../src/cad/cad_engine.test.ts)**:
   - Добавлен unit-тест `verifies P5-T53`, проверяющий `buildUploadedStlPart` (и компактную сводку `buildDagInspectorEntries`), отсутствие двойной трансформации при `transform_part` → смене материала (`onAssignMaterial` и `define_material`), дозаполнение `node_stl.params.mesh` на STL без `params.mesh`, сохранение габаритов и объёма при `cut_hole` → `modify_feature`, `cut_helical_groove` (`metric_60`) и прямом `modify_feature` на многоузловом `stl_import` без `params.mesh`.

---

## 3. Выявленные сопутствующие проблемы (добавлены в `TASKS.md`)
- **`P5-T98 [S]`**: В `handleImportStlFile` ([`src/App.tsx`](../../src/App.tsx)) `setParts((prev) => [...prev, newPart])` не проверяет коллизию `newPart.id` с уже существующими деталями в `prev`, из-за чего повторный импорт файла с тем же именем создаёт дублирующие `part.id` (коллизии React-ключей и неоднозначность поиска `parts.find`).
- **`P5-T99 [S]`**: При Live Sync детали из Rust с `mappedDag = [stl_import (без params.mesh), transform]` ([`src/App.tsx`](../../src/App.tsx)) маршрут `/api/live-sync/stl/<id>` возвращает уже трансформированную финальную сетку, из-за чего последующая смена материала (`onAssignMaterial`) или качества (`handleChangeQuality`) в Web Studio повторно применяет узел `transform` поверх финальной сетки.

---

## 4. Результаты проверок и тестов
- Целевые тесты (`npx --yes tsx --test --test-name-pattern="P5-T53|P5-T41|P5-T33|P5-T42" src/cad/cad_engine.test.ts`): **4/4 PASS** (`0 failed`).
- Полный прогон всех 15 TypeScript-сьютов (`npm test`): **165/165 PASS** (`0 failed`).
- Проверка типов и веб-сборка (`npm run lint` (`tsc --noEmit`) & `npm run build` (`vite build`)): **PASS** (`0` ошибок).
