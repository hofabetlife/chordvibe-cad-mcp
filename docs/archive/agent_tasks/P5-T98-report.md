# Отчёт о выполнении задачи P5-T98: Бесколлизионная генерация `part.id` при повторной загрузке локального STL в `handleImportStlFile`

**Статус:** ✅ ВЫПОЛНЕНО  
**Дата:** 06.12.2026  
**Компоненты:** `src/cad/native_bridge.ts`, `src/hooks/useScenePresets.ts`, `src/App.tsx`, `src/cad/cad_engine.test.ts`

---

## 1. Контекст и постановка проблемы

При аудите `handleImportStlFile` в `P5-T53` (до декомпозиции `P5-T97`, перенесшей обработчик в [`src/hooks/useScenePresets.ts`](../../src/hooks/useScenePresets.ts)) было выявлено, что [`buildUploadedStlPart`](../../src/cad/native_bridge.ts) формирует идентификатор `partId = fileName.replace(/\.stl$/i, '')`, а `handleImportStlFile` добавляет новую деталь через `setParts((prev) => [...prev, newPart])` без проверки уникальности `id` среди существующих деталей сцены. При повторной загрузке файла с тем же именем (например, `custom_bracket.stl`) в `parts` появлялись две детали с одинаковым `part.id`, что приводило к коллизии React-ключей и неоднозначности поиска `parts.find((p) => p.id === ...)`.

---

## 2. Выполненные изменения

1. **Бесколлизионная генерация и защитное добавление `part.id` в [`src/cad/native_bridge.ts`](../../src/cad/native_bridge.ts)**:
   - Добавлен helper `resolveUniquePartId(baseId, existingIds?)`, который нормализует `baseId` и при наличии совпадения в `existingIds` последовательно подбирает суффикс `_2`, `_3`, ... до первого свободного идентификатора.
   - В `buildUploadedStlPart(fileName, parsedMesh, fallbackId?, existingIds?)` добавлен опциональный четвёртый аргумент `existingIds?: Iterable<string>`; `partId` вычисляется через `resolveUniquePartId`, сохраняя исходное имя файла в `part.name` и `dag[0].params.filename`, а также `parsedMesh` в `dag[0].params.mesh`.
   - Добавлен чистый helper `appendUploadedStlPart(prevParts, newPart)`, повторно проверяющий уникальность `newPart.id` относительно `prevParts` внутри функционального обновления состояния React, чтобы даже при быстрых/конкурентных загрузках никогда не возникало дублирующих `part.id` или перезаписи существующих деталей.
2. **Обновление `handleImportStlFile` в [`src/hooks/useScenePresets.ts`](../../src/hooks/useScenePresets.ts) и проброс `partsRef` в [`src/App.tsx`](../../src/App.tsx)**:
   - `UseScenePresetsOptions` расширен опциональным полем `partsRef?: React.MutableRefObject<CadPart[]>`, которое передаётся из [`src/App.tsx`](../../src/App.tsx).
   - В `useScenePresets` добавлен `pendingImportIdsRef` (очищаемый в `useEffect` при изменении `parts`) для отслеживания ID, выданных до завершения коммита React, а `handleImportStlFile` передаёт `knownIds` (объединение `(partsRef?.current ?? parts)` и `pendingImportIdsRef.current`) в `buildUploadedStlPart` и добавляет деталь через `setParts((prev) => appendUploadedStlPart(prev, newPart))`.
3. **Автотесты в [`src/cad/cad_engine.test.ts`](../../src/cad/cad_engine.test.ts)**:
   - Адаптирована статическая контрактная проверка в `verifies P5-T53` под передачу дополнительных аргументов в `buildUploadedStlPart(file.name, parsedMesh, ...)`.
   - Добавлен тест `verifies P5-T98: buildUploadedStlPart and handleImportStlFile generate collision-free part IDs on repeated STL uploads`, проверяющий `resolveUniquePartId` (коллизии и свободные промежуточные суффиксы), повторные вызовы `buildUploadedStlPart` (включая `fallbackId` при пустом имени до `.stl`), защитную вставку `appendUploadedStlPart` и статическую связку `useScenePresets.ts` + `App.tsx`.

---

## 3. Выявленные сопутствующие проблемы (заведены в `TASKS.md`)

- **`P5-T119 [S]`**: В смежном обработчике [`handleAddPrimitive`](../../src/hooks/useScenePresets.ts#L277-L280) генерация `id = `${type}_${parts.length + 1}`` не проверяет существующие идентификаторы `parts`, из-за чего после удаления более ранней детали (например, `box_1` при наличии `box_2`) повторное создание примитива того же типа порождает коллизию `box_2`.

---

## 4. Верификация

- `npx --yes tsx --test --test-name-pattern="verifies P5-T98|verifies P5-T53|verifies P5-T33|verifies P5-T52|verifies P5-T82" src/cad/cad_engine.test.ts`: **5/5 PASS** (`0 failed`).
- `npx --yes tsx --test src/cad/__tests__/ui_formatters.test.ts src/server/__tests__/server_security.test.ts`: **19/19 PASS** (`0 failed`).
- `npm test` (15 TS-сьютов из `package.json`): **185/189 PASS** (сохраняются только 4 предсуществующих падения счётчиков инструментов/воркбенчей в `cad_engine.test.ts:509,537,1102,3218`, заведённые как `P5-T105`; новых падений `0`).
- `npm run lint` (`tsc --noEmit`): **0** ошибок в изменённом и новом коде (сохраняются 2 предсуществующие ошибки в `src/cad/__tests__/rust_scene_sync.test.ts:1239,1302`, заведённые как `P5-T106`).
- `npm run build` (`vite build`): **PASS** (`0` ошибок).
