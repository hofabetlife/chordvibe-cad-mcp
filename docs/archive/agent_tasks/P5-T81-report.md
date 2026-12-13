# Отчёт о выполнении задачи P5-T81: Строгая валидация `new_part_id`/`result_id` в TS `boolean_*` и очистка `selectedPartId` при удалении последней детали в `delete_part` (`src/cad/mcp_dispatcher.ts`)

**Статус:** ✅ ВЫПОЛНЕНО  
**Дата:** 06.12.2026  
**Компоненты:** `src/cad/mcp_dispatcher.ts`, `src/cad/cad_engine.test.ts`

---

## 1. Контекст и постановка проблемы

При аудите идентификаторов деталей в `src/cad/mcp_dispatcher.ts` в ходе `P5-T50` были выявлены два расхождения с контрактом:
1. В обработчиках `boolean_difference` / `boolean_union` / `boolean_intersection` выражение `const resultId = String(params.new_part_id || params.result_id || partAId);` использовало логическое `||`, из-за чего явные `new_part_id: ""` / `result_id: ""` молча откатывались к `partAId` (а при опущенном `target_part_id` превращались в `"undefined"`), а пробельные, нестроковые значения (`"   "`, `null`, `123`, `false`, `{}`, `[]`) и зарезервированные идентификаторы `"ground"` / `"world"` не отклонялись.
2. В `case 'delete_part'` условие `if (state.selectedPartId === target.id && state.parts.length > 0)` оставляло `state.selectedPartId` указывающим на удалённый `target.id` при удалении последней детали сцены (`state.parts.length === 0`).

---

## 2. Выполненные изменения

1. **Переиспользование строгой валидации опциональных ID (`src/cad/mcp_dispatcher.ts`)**:
   - Вынесен общий helper `parseOptionalExplicitPartIdArg(params, keys)`, проверяющий каждый явно переданный ключ из `keys` через `parseExplicitNonEmptyStringArg` и `assertNotReservedPartId` (исключая обход через затенённый невалидный алиас).
   - `resolveOptionalPartIdArg` переведён на `parseOptionalExplicitPartIdArg(params, keys)` с дефолтом `keys = ['part_id', 'id']`.
2. **Обновление `boolean_difference` / `boolean_union` / `boolean_intersection` (`src/cad/mcp_dispatcher.ts`)**:
   - Явные `new_part_id` и `result_id` валидируются через `parseOptionalExplicitPartIdArg(params, ['new_part_id', 'result_id'])` до разрешения целевых деталей, отклоняя пустые/пробельные, нестроковые и зарезервированные `"ground"`/`"world"` значения с `INVALID_ARGUMENT`.
   - При отсутствии обоих параметров `resultId` корректно берётся как `explicitResultId ?? partA.id` (в том числе при опущенном `target_part_id` / `'active'`), а проверка самооперации использует `!explicitResultId`.
3. **Обновление `case 'delete_part'` (`src/cad/mcp_dispatcher.ts`)**:
   - Условие обновления `state.selectedPartId` упрощено до `if (state.selectedPartId === target.id) { state.selectedPartId = state.parts.length > 0 ? state.parts[0].id : ''; }`, что сбрасывает `selectedPartId` в `''` при удалении последней детали.
4. **Автотесты (`src/cad/cad_engine.test.ts`)**:
   - Добавлен тест `verifies P5-T81: boolean_* reject empty/whitespace/non-string/reserved new_part_id/result_id and delete_part clears selectedPartId on last part`, проверяющий все 3 булевы операции (`boolean_difference`, `boolean_union`, `boolean_intersection`) на пустых/пробельных, нестроковых, зарезервированных и затенённых значениях `new_part_id`/`result_id`, тримминг валидных ID, фолбэк при опущенных параметрах, а также сохранение/переключение и сброс `selectedPartId` в `''` при удалении последней детали через `delete_part`.

---

## 3. Выявленные сопутствующие проблемы

Новых проблем вне скоупа `P5-T81` не выявлено.

---

## 4. Верификация

- `npx --yes tsx --test --test-name-pattern="verifies P5-T81|verifies P5-T80|verifies P5-T50|verifies P2-T26" src/cad/cad_engine.test.ts`: **4/4 PASS** (`0 failed`).
- `npm test`: **181/185 PASS** (сохраняются только 4 предсуществующих падения счётчиков инструментов/воркбенчей в `src/cad/cad_engine.test.ts:509,537,1102,3218` — `P5-T105`; новых падений `0`).
- `npm run lint` (`tsc --noEmit`): **0** ошибок в изменённом коде (сохраняются только 2 предсуществующие ошибки в `src/cad/__tests__/rust_scene_sync.test.ts:1239,1302`, заведённые как `P5-T106`).
- `npm run build` (`vite build`): **PASS** (`0` ошибок).
