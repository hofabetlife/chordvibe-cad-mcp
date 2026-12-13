# Отчёт о выполнении задачи P5-T80: Проброс `is_fixed`, отклонение дублирующего `part_id` (и бесколлизионный авто-ID) в TS `create_part` / `import_stl` и строгая валидация явного пустого/нестрокового `file_path`/`filepath` в TS `import_stl` (`src/cad/mcp_dispatcher.ts`)

**Статус:** ✅ ВЫПОЛНЕНО  
**Дата:** 06.12.2026  
**Компоненты:** `src/cad/mcp_dispatcher.ts`, `src/cad/cad_engine.test.ts`

---

## 1. Контекст и постановка проблемы

При аудите `case 'create_part'` и `case 'import_stl'` в `src/cad/mcp_dispatcher.ts` в ходе `P5-T50` были выявлены три расхождения с контрактом Rust `crates/mcp-cad-server/src/tools/cad.rs` и `docs/MCP_API_REFERENCE.md`:
1. В `case 'create_part'` параметр `params.is_fixed` полностью игнорировался (`newPart` не получал `isFixed`, а `response` не содержал `is_fixed`), причём небулевы ненулевые значения `is_fixed` не проверялись.
2. В `case 'create_part'` и `case 'import_stl'` передача существующего `part_id`/`id` молча перезаписывала существующую деталь (`state.parts.filter((p) => p.id !== newId)`), а автогенерация `part_${Date.now()}` в `create_part` и статический дефолт `'imported_stl_part'` в `import_stl` могли давать коллизии при вызовах в пределах одной миллисекунды или повторном импорте без `part_id`.
3. В `case 'import_stl'` выражение `String(params.file_path || params.filepath || 'output/spur_gear.stl')` молча подставляло `'output/spur_gear.stl'` при явной передаче `file_path: ""` / `filepath: ""` или нестроковых значений (`null`, `123`, `false`, `{}`, `[]`) вместо возврата `INVALID_ARGUMENT`.

---

## 2. Выполненные изменения

1. **Общие хелперы валидации и бесколлизионной генерации ID в `src/cad/mcp_dispatcher.ts`**:
   - Добавлен `parseOptionalBooleanArg(raw, fieldName, defaultValue)`: возвращает `defaultValue` (`false`) при `undefined` / `null`, проверяет `typeof raw === 'boolean'` и отклоняет прочие типы с `INVALID_ARGUMENT: Invalid '${fieldName}': must be a boolean`.
   - Добавлены `generateUniqueAutoPartId(parts)` (на базе монотонного `autoPartIdSeq` и `Date.now()` с проверкой отсутствия в `state.parts`, формат `part_<digits>`) и `resolveUniqueDefaultImportPartId(parts)` (возвращает `'imported_stl_part'`, а при занятости — `'imported_stl_part_2'`, `'imported_stl_part_3'`, ...).
   - `resolveOptionalPartIdArg` обновлён для приёма ленивого генератора `defaultId: string | (() => string)`.
2. **Обновление `case 'create_part'` (`src/cad/mcp_dispatcher.ts`)**:
   - Добавлена проверка уникальности `newId` в `state.parts` с возвратом `PART_ALREADY_EXISTS: Part with id '${newId}' already exists` вместо молчаливой перезаписи.
   - При опущенном `part_id`/`id` используется бесколлизионный `generateUniqueAutoPartId(state.parts)`.
   - `is_fixed` валидируется через `parseOptionalBooleanArg`, сохраняется в `newPart.isFixed` и возвращается в `response.is_fixed`.
3. **Обновление `case 'import_stl'` (`src/cad/mcp_dispatcher.ts`)**:
   - Разделены опущенные и явно переданные `file_path`/`filepath`: оба явно переданных ключа валидируются через `parseExplicitNonEmptyStringArg` (исключая обход через затенённый невалидный алиас и отвергая `""`, `"   "`, `null`, числа, булевы значения, объекты и массивы с `INVALID_ARGUMENT`), и только при отсутствии обоих параметров используется `'output/spur_gear.stl'`.
   - Добавлена проверка уникальности `partId` с возвратом `PART_ALREADY_EXISTS` (при опущенном `part_id`/`id` используется `resolveUniqueDefaultImportPartId(state.parts)`).
   - `is_fixed` валидируется через `parseOptionalBooleanArg(params.is_fixed, 'is_fixed', false)`.
4. **Автотесты (`src/cad/cad_engine.test.ts`)**:
   - Добавлен тест `verifies P5-T80: create_part persists/validates is_fixed, rejects duplicate part_id with collision-free auto-ID, and import_stl rejects empty/non-string file_path/filepath`, покрывающий:
     - сохранение и возврат `is_fixed` (`undefined`, `null`, `false`, `true`) и отказ на небулевых значениях в `create_part` и `import_stl`;
     - отклонение дублирующего `part_id`/`id` с `PART_ALREADY_EXISTS` без перезаписи исходной детали;
     - серию из 12 вызовов `create_part({})` в пределах одной миллисекунды и 3 последовательных `import_stl` без `part_id` с уникальными авто-ID;
     - отказ на пустых/пробельных/нестроковых/затенённых `file_path`/`filepath` и не-`.stl` путях при сохранении фолбэка для опущенных аргументов.

---

## 3. Выявленные сопутствующие проблемы

Новых проблем вне скоупа `P5-T80` не выявлено (валидация остальных строковых/enum аргументов в TS `mcp_dispatcher.ts` уже отслеживается в `P5-T115` и `P5-T108`).

---

## 4. Верификация

- `npx --yes tsx --test --test-name-pattern="verifies P5-T80|verifies P5-T50|verifies P2-T30|verifies BUG-022" src/cad/cad_engine.test.ts`: **4/4 PASS** (`0 failed`).
- `npm test`: **180/184 PASS** (сохраняются только 4 предсуществующих падения счётчиков инструментов/воркбенчей в `src/cad/cad_engine.test.ts:509,537,1102,3218` — `P5-T105`; новых падений `0`).
- `npm run lint` (`tsc --noEmit`): **0** ошибок в изменённом коде (сохраняются только 2 предсуществующие ошибки в `src/cad/__tests__/rust_scene_sync.test.ts:1239,1302`, заведённые как `P5-T106`).
- `npm run build` (`vite build`): **PASS** (`0` ошибок).
