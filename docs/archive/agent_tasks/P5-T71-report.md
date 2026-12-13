# Отчёт о выполнении задачи P5-T71: Корректный порядок создания и обработка отсутствующих/статических `tool_part_id` для булевых узлов `boolean_*` в `buildRustSceneSyncPlan`

**Статус:** ✅ ВЫПОЛНЕНО  
**Дата:** 06.12.2026  
**Компоненты:** `src/cad/rust_scene_sync.ts`, `src/cad/__tests__/rust_scene_sync.test.ts`

---

## 1. Контекст и постановка проблемы

При аудите `buildRustSceneSyncPlan` и `syncSceneToRustServer` в `P5-T45` было выявлено, что операции DAG каждой детали генерируются последовательно внутри цикла `for (const part of activeParts)` в `src/cad/rust_scene_sync.ts`. Если деталь содержит узел `boolean_union`, `boolean_difference` или `boolean_intersection` со ссылкой `params.tool_part_id`, операция `boolean_*` попадала в `plan.operations`:
1. **до** `create_part` и `transform_part` последующих деталей из `activeParts` (обратный порядок объявления деталей) и до `transform_part` самой целевой детали;
2. даже в случаях, когда `tool_part_id` ссылается на скрытую (`visible: false`), удалённую после CSG или статическую (`isStaticSupportBench`) деталь-инструмент, отсутствующую среди `syncedPartIds` на Rust-сервере, либо на саму целевую деталь.

При последовательном выполнении плана в `syncSceneToRustServer` (`src/cad/native_bridge.ts`) это приводило к сбою синхронизации с ошибкой `PART_NOT_FOUND` (или `INVALID_ARGUMENT` при самоссылке).

---

## 2. Выполненные изменения

1. **Валидация непустого `tool_part_id` в `mapDagNodeToRustOperation` (`src/cad/rust_scene_sync.ts`)**:
   - Для `boolean_union`, `boolean_difference` и `boolean_intersection` выполняется `trim()` значения `params.tool_part_id`, чтобы пробельные строки не трактовались как валидный идентификатор инструмента.
2. **Отложенное и топологически согласованное планирование `boolean_*` в `buildRustSceneSyncPlan` (`src/cad/rust_scene_sync.ts`)**:
   - Введены `BOOLEAN_DAG_TYPES`, `DeferredBooleanOp` и helper `scheduleDeferredBooleanOperations(...)`.
   - В основном цикле `for (const part of activeParts)` эмитируются `create_part`, все не-булевы операции DAG (включая резервный `add_feature_primitive: box` при отсутствии базового примитива) и `transform_part`; активные узлы `boolean_*` откладываются в `deferredBooleanOps` (отключённые узлы `enabled: false` по-прежнему игнорируются без предупреждений).
   - После создания и трансформации всех `activeParts` (`syncedPartIdSet = new Set(syncedPartIds)`) вызывается `scheduleDeferredBooleanOperations`:
     - пропускает с понятными предупреждениями в `plan.warnings` операции с пустым `tool_part_id`, самоссылкой (`tool_part_id === part.id`) или `tool_part_id`, отсутствующим среди `syncedPartIds` (отдельно различая удалённые/отсутствующие, скрытые `visible: false` и статические/несинхронизированные детали);
     - планирует валидные `boolean_*` операции строго **после** всех `create_part` / `transform_part` и **до** `create_joint` / `set_joint_motor`, сохраняя порядок узлов DAG внутри каждой детали и упорядочивая цепочки зависимостей `tool_part_id -> target_part_id` (с детерминированным разрешением возможных взаимных циклов).
3. **Модульные тесты (`src/cad/__tests__/rust_scene_sync.test.ts`)**:
   - Добавлен тест `P5-T71: buildRustSceneSyncPlan defers boolean_* after all create_part/transform_part ops and skips unavailable tools with warnings`, проверяющий:
     - обратный и прямой порядок `tool_part_id`, цепочку `target_a -> tool_b -> tool_c`, сохранение порядка нескольких `boolean_*` на одной детали, резервный примитив для `bool-only` детали и инварианты `create_part < transform_part < boolean_* < create_joint`;
     - пропуск с понятными записями в `plan.warnings` для отсутствующей (`deleted_tool`), скрытой (`hidden_tool`), статической (`static_bench`), самоссылочной (`part_bad_tools`) и пустой (`'   '`) ссылок `tool_part_id`, а также отсутствие лишнего предупреждения для отключённого узла `enabled: false`.

---

## 3. Выявленные сопутствующие проблемы

Новых проблем вне скоупа `P5-T71` не выявлено.

---

## 4. Верификация

- `npx --yes tsx --test src/cad/__tests__/rust_scene_sync.test.ts`: **12/12 PASS** (`0 failed`).
- `npm test`: **173/177 PASS** (те же 4 предсуществующих падения счётчиков инструментов/воркбенчей в `src/cad/cad_engine.test.ts:509, 537, 1102, 3218` — `P5-T105`; новых падений `0`).
- `npm run lint` (`tsc --noEmit`): **0** ошибок в `src/cad/rust_scene_sync.ts` и новом коде (сохраняются только 2 предсуществующие ошибки в `src/cad/__tests__/rust_scene_sync.test.ts:1239,1302`, заведённые как `P5-T106`).
- `npm run build` (`vite build`): **PASS** (`0` ошибок).
