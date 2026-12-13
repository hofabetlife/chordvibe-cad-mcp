# Отчёт о выполнении задачи P5-T119: Бесколлизионная генерация `part.id` в `handleAddPrimitive` (`src/hooks/useScenePresets.ts`)

**Статус:** ✅ ВЫПОЛНЕНО  
**Дата:** 07.12.2026  
**Компоненты:** `src/cad/native_bridge.ts`, `src/hooks/useScenePresets.ts`, `src/cad/cad_engine.test.ts`

---

## 1. Контекст и постановка проблемы

В [`src/hooks/useScenePresets.ts`](../../src/hooks/useScenePresets.ts) обработчик `handleAddPrimitive` формировал идентификатор новой детали как ``${type}_${parts.length + 1}`` без проверки существующих идентификаторов в `parts` и отслеживания несохранённых ID в текущей пачке обновлений. При наличии в сцене `box_1` и `box_2` и последующем удалении `box_1` добавление нового бокса (`parts.length + 1 === 2`) создавало дублирующий `id = 'box_2'`. Кроме того, список зависимостей `useCallback` содержал только `parts.length`, а не `parts` / `partsRef`.

---

## 2. Выполненные изменения

1. **Общие бесколлизионные хелперы в [`src/cad/native_bridge.ts`](../../src/cad/native_bridge.ts)**:
   - Добавлен `resolveIndexedPartId(prefix, existingIds?, startIndex = 1)`, подбирающий свободный индексный ID `<prefix>_<n>` без коллизий с `existingIds` и делегирующий финальную проверку в `resolveUniquePartId`.
   - Добавлен `appendPartWithUniqueId(prevParts, newPart)` для повторной защиты от дублирования `part.id` внутри функционального обновления состояния React; `appendUploadedStlPart` переведён на делегирование в `appendPartWithUniqueId`.
2. **Обновление `handleAddPrimitive` в [`src/hooks/useScenePresets.ts`](../../src/hooks/useScenePresets.ts)**:
   - Вынесена чистая экспортируемая функция `buildPrimitivePart(type, quality, existingParts, extraExistingIds?)`, разрешающая `id` через `resolveIndexedPartId(type, takenIds, existingParts.length + 1)` и согласующая отображаемое имя `${type.toUpperCase()} #<n>` с выбранным индексом.
   - `handleAddPrimitive` переведён на `partsRef?.current ?? parts`, общий учёт `pendingImportIdsRef.current` и вставку через `setParts((prev) => appendPartWithUniqueId(prev, newPart))` с добавлением `parts` и `partsRef` в зависимости `useCallback`.
3. **Автотесты и документация**:
   - В [`src/cad/cad_engine.test.ts`](../../src/cad/cad_engine.test.ts) добавлен тест `verifies P5-T119: handleAddPrimitive and buildPrimitivePart generate collision-free part IDs after arbitrary deletions`, проверяющий `resolveIndexedPartId`, сценарий `box_1` + `box_2` → удаление `box_1` → добавление бокса (`box_3`), быстрое последовательное добавление через `extraExistingIds`, защитную вставку `appendPartWithUniqueId` и статический контракт `useScenePresets.ts`.
   - Обновлены `TASKS.md`, `CHANGELOG.md`, `README.md` (`TS 219/219`) и `PROJECT_CONTEXT.md` (§7.3).

---

## 3. Новые проблемы

Новых проблем вне скоупа текущей задачи при выполнении `P5-T119` не обнаружено.

---

## 4. Верификация

- `npx --yes tsx --test --test-name-pattern="verifies P5-T119|verifies P5-T98" src/cad/cad_engine.test.ts`: **2/2 PASS** (`0 failed`).
- `npm run lint` (`tsc --noEmit`): **0** ошибок во всём проекте.
- `npm test` (все **17** TS-сьютов из `package.json`): **219/219 PASS** (`0 failed`, 100% PASS).
- `npm run build` (`vite build`): **PASS** (`0` ошибок).
