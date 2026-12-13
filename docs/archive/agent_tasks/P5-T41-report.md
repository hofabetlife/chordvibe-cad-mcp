# Отчёт по задаче P5-T41: Пересчёт `mass` и `inertiaTensor` по новой `density` (и прогон последующих узлов DAG) в `evaluateFeatureTree` для деталей с `stl_import`

**Статус:** ✅ Выполнено  
**Дата:** 26.11.2026  

---

## 1. Описание проблемы
При аудите пересчёта материалов для импортированных STL-деталей в `P5-T33` было выявлено, что в `evaluateFeatureTree` ([`src/cad/primitives.ts`](../../src/cad/primitives.ts), строки `3474–3476`) ветка `if (enabledNodes[0].type === 'stl_import' && existingMesh) { return existingMesh; }` немедленно возвращала прежний `existingMesh`:
1. Назначение нового материала STL-детали через `onAssignMaterial` (`src/App.tsx:4057-4075`) или `define_material(part_id)` (`src/cad/mcp_dispatcher.ts:1374-1383`) меняло `part.materialId`, но оставляло прежние `mesh.mass` и `mesh.inertiaTensor` без пересчёта под новую плотность `density`.
2. Ранний `return existingMesh` полностью пропускал последующие активные узлы DAG (`transform`, `cut_hole` и др.), если они были добавлены поверх корневого `stl_import`, а ветка `case 'stl_import'` (`primitives.ts:3800-3809`) не масштабировала `importedMesh` по `density` и не использовала `existingMesh` как фолбэк при отсутствии `params.mesh`.
3. Дополнительно при сквозной проверке MCP-цепочки `import_stl -> transform_part -> define_material(part_id)` выявлено, что `cloneEngineState` (`src/cad/mcp_dispatcher.ts:415`) выполнял `JSON.parse(JSON.stringify(n.params))`, что превращало `Float32Array`/`Uint32Array` в `params.mesh` и `params.tool_mesh` в обычные объекты без `.length`, разрушая сохранённый базовый меш `stl_import` и провоцируя двойную трансформацию при повторной оценке DAG.

> **Примечание о выборе задачи в среде выполнения:** задачи `P5-T21`–`P5-T26` и `P5-T38` затрагивают Rust-крейты (`mcp-cad-fea`, `mcp-cad-server`) и требуют компиляции/проверки через `cargo test`, тогда как в данном веб-контейнере отсутствует Rust-тулчейн (`cargo`/`rustc`). `P5-T41` — первая открытая задача в `TASKS.md` (зависимость `P5-T33` выполнена), которую можно полностью выполнить и верифицировать в текущем окружении.

---

## 2. Реализованное решение и верификация
1. **[`src/cad/primitives.ts`](../../src/cad/primitives.ts)**:
   - Вынесена каноническая неразрушающая функция `rescaleMeshForDensity(mesh, targetDensity)` (пересчёт `mass = mesh.volume * targetDensity` и строго пропорциональное масштабирование `inertiaTensor` без мутации входного `MeshGeometryData`, плюс восстановление инерции по габаритной коробке при вырожденном `mesh.mass === 0` и `mesh.volume > 0`).
   - Устранён ранний `return existingMesh` в `evaluateFeatureTree`: теперь для деталей с корневым `stl_import` выполняется полный прогон цикла DAG (с сохранением кэшированного CSG-результата, пересчитанного по `density`, только когда за `stl_import` идут исключительно узлы `boolean_union`/`boolean_difference`/`boolean_intersection`, ещё не пересчитываемые в цикле).
   - В ветке `case 'stl_import'` инициализация `currentMesh` предпочитает нетронутый базовый меш `node.params.mesh` (исключая двойную трансформацию при пересчёте `[stl_import, transform]` с `existingMesh = alreadyTransformedMesh` и позволяя откатывать отключённые узлы), с фолбэком на `existingMesh` (для узлов без `params.mesh`) и обязательным пересчётом `rescaleMeshForDensity(sourceMesh, density)`.
2. **[`src/cad/native_bridge.ts`](../../src/cad/native_bridge.ts)**:
   - Удалена дублирующая реализация `rescaleMeshForDensity`; выполняется импорт и реэкспорт канонической функции из `./primitives`.
3. **[`src/cad/mcp_dispatcher.ts`](../../src/cad/mcp_dispatcher.ts)**:
   - В `cloneEngineState` добавлен помощник `cloneDagNodeParams`, сохраняющий `TypedArray`-буферы (`vertices`/`normals`/`indices`) в `params.mesh` и `params.tool_mesh` вместо разрушения их через `JSON.parse(JSON.stringify(...))`.
4. **[`src/cad/cad_engine.test.ts`](../../src/cad/cad_engine.test.ts)**:
   - Добавлен unit-тест `verifies P5-T41: evaluateFeatureTree recalculates mass/inertiaTensor by density for stl_import and runs subsequent DAG nodes`, проверяющий:
     - пересчёт `mass` и `inertiaTensor` при смене плотности (`7850 → 2700 → 4430 кг/м³`) для `stl_import` с `params.mesh` и без `params.mesh` (без мутации исходного меша), а также граничный случай `mass === 0`;
     - прогон `stl_import + transform` без двойного смещения при повторной оценке с `existingMesh = transformedSteel` и откат к базовому STL при отключении узла `transform`;
     - прогон `stl_import + cut_hole` (уменьшение объёма, `eulerGenus >= 1` и пропорциональное масштабирование `mass`/`inertiaTensor` при смене материала);
     - сквозные MCP-цепочки `import_stl -> transform_part -> define_material(part_id)` и `import_stl -> boolean_difference -> define_material(part_id)`.

---

## 3. Выявленные сопутствующие проблемы (добавлены в `TASKS.md`)
- **`P5-T53 [S]`**: В `handleImportStlFile` ([`src/App.tsx:2754-2760`](../../src/App.tsx)) корневой узел `stl_import` создаётся без `params.mesh`, а в [`src/cad/mcp_dispatcher.ts`](../../src/cad/mcp_dispatcher.ts) обработчики `cut_hole` (`704`), `cut_helical_groove` (`768`) и `modify_feature` (`806`) вызывают `evaluateFeatureTree` без передачи 4-го аргумента `part.mesh`, из-за чего STL-деталь без `params.mesh` может получить двойную трансформацию при смене материала или сброс на куб 50 мм при вырезании отверстия.
- **`P5-T54 [S]`**: В `evaluateFeatureTree` ([`src/cad/primitives.ts:3831`](../../src/cad/primitives.ts)) отсутствует ветка повторного вычисления узлов `boolean_union`/`boolean_difference`/`boolean_intersection` по `params.tool_mesh` (`default: break;`), из-за чего смена материала, качества тесселяции или `modify_feature` на деталях с CSG-узлами откатывает геометрию к базовому примитиву без булевой операции.

---

## 4. Затронутые и проверенные файлы
- `src/cad/primitives.ts`
- `src/cad/native_bridge.ts`
- `src/cad/mcp_dispatcher.ts`
- `src/cad/cad_engine.test.ts`
- `TASKS.md`
- `PROJECT_CONTEXT.md`
- `docs/PROGRESS.md`
- `CHANGELOG.md`
- `docs/agent_tasks/P5-T41-report.md`

---

## 5. Результаты проверок и тестов
1. **Целевые тесты (`npx --yes tsx --test --test-name-pattern="P5-T41|P5-T33|P2-T33|P2-T34" src/cad/cad_engine.test.ts`)**:
   - **4/4 PASS** (`0 failed`).
2. **Полный прогон всех 11 TypeScript-сьютов (`cad_engine`, `analyze_mechanism`, `destruction_engine`, `ortho_views`, `field_colormaps`, `coupled_sim_stream`, `helix_primitive`, `live_sync_adapter`, `press_simulation`, `rust_scene_sync`, `live_sync_store`)**:
   - **121/122 PASS** (`1` предсуществующее падение в `verifies P5-T35`, заведено в `TASKS.md` как `P5-T47`).
3. **`npm run lint` (`tsc --noEmit`) & `npm run build` (`vite build`)**:
   - **PASS** (`0` ошибок).
4. **Примечание по окружению**: `cargo` и `.git` в текущем контейнере отсутствуют (Rust-код в задаче `P5-T41` не изменялся; git-коммит невозможен без каталога `.git`).
