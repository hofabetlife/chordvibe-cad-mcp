# Отчёт о выполнении задачи P5-T77: Запрет самосоединения (`partA === partB`) и бесколлизионная генерация `joint.id` в UI-форме создания шарнира (`src/components/CadLeftSidebar.tsx`)

**Статус:** ✅ ВЫПОЛНЕНО  
**Дата:** 06.12.2026  
**Компоненты:** `src/components/CadLeftSidebar.tsx`, `src/cad/__tests__/ui_formatters.test.ts`

---

## 1. Контекст и постановка проблемы

При аудите потребителей `create_joint` в ходе `P5-T48` было выявлено, что встроенная форма «Новый шарнир» в `src/components/CadLeftSidebar.tsx`:
1. Допускала выбор одной и той же детали для `Звено A` (`newJointPartA`) и `Звено B` (`newJointPartB`), позволяя `handleCreateJointSubmit` создавать невалидный шарнир с `partA === partB` в обход диспетчера (и создавала фиктивное звено `'part_1'` при пустой сцене).
2. Генерировала идентификатор `joint_${Date.now().toString().slice(-4)}`, подверженный коллизиям при быстром создании нескольких шарниров.

---

## 2. Выполненные изменения

1. **Валидация звеньев и бесколлизионная генерация `joint.id` в `src/components/CadLeftSidebar.tsx`**:
   - Вынесены чистые экспортируемые функции:
     - `areSameJointEndpoints(partA, partB)` — проверяет совпадение звеньев (включая регистронезависимость и эквивалентность `'world'`/`'ground'`);
     - `generateUniqueJointId(existingJoints)` — последовательно генерирует `joint_1`, `joint_2`, ... с проверкой `Set` существующих `joints` (в конвенции `mcp_dispatcher.ts`);
     - `validateNewJointEndpoints(partA, partB, parts)` — отклоняет пустую сцену, пустые/отсутствующие звенья и самосоединение `partA === partB`;
     - `buildValidatedJointSpec(draft)` — валидирует черновик, нормализует `'ground'` → `'world'` и формирует `KinematicJoint` с уникальным `id`.
   - Вынесен компонент `CreateJointForm`, в котором:
     - в селекторе `Звено B` опция, совпадающая с выбранным `Звено A`, помечается `disabled`;
     - при смене `Звено A` на уже выбранное `Звено B` автоматически подбирается другая доступная деталь (если в сцене `>= 2` деталей);
     - при невозможной комбинации (например, при 1 детали и выборе её в обоих полях или при пустой сцене) отображается блок ошибки (`role="alert"`, `data-testid="create-joint-error"`) и блокируется кнопка отправки (`disabled`), а `handleCreateJointSubmit` дополнительно отсекает невалидный вызов через `buildValidatedJointSpec`.
2. **Автотесты (`src/cad/__tests__/ui_formatters.test.ts`)**:
   - Добавлен тест `P5-T77: CadLeftSidebar joint creation form blocks self-connection (partA === partB) and generates collision-free joint IDs`, проверяющий:
     - `areSameJointEndpoints` и `validateNewJointEndpoints` (точное/регистронезависимое совпадение, `world`/`ground`, пустая сцена, отсутствующие детали);
     - `generateUniqueJointId` и `buildValidatedJointSpec` на 50 быстрых последовательных созданиях с предварительно занятыми ID (0 коллизий);
     - SSR-рендер `CreateJointForm` через `renderToStaticMarkup`: наличие `data-testid="create-joint-error"`, блокировку `<button type="submit" ... disabled>` и `disabled` на совпадающей опции в `Звено B`;
     - отсутствие старого шаблона `joint_${Date.now()` в `src/components/CadLeftSidebar.tsx`.

---

## 3. Выявленные сопутствующие проблемы (заведены в `TASKS.md`)

- **`P5-T116 [S]`**: В форме создания пользовательского материала `handleDefineMaterialSubmit` (`src/components/CadLeftSidebar.tsx:439-443`) используется шаблон `custom_${newMatName.toLowerCase().replace(/[^a-z0-9]+/g, '_')}_${Date.now().toString().slice(-3)}`, который имеет риск коллизии ID при быстром создании материалов (особенно при кириллических названиях, схлопывающихся в `_`) и не проверяет существующий список `materials`.

---

## 4. Верификация

- `npx --yes tsx --test src/cad/__tests__/ui_formatters.test.ts`: **11/11 PASS** (`0 failed`).
- `npm test`: **177/181 PASS** (сохраняются только 4 предсуществующих падения счётчиков инструментов/воркбенчей в `src/cad/cad_engine.test.ts:509,537,1102,3218` — `P5-T105`; новых падений `0`).
- `npm run lint` (`tsc --noEmit`): **0** ошибок в изменённых файлах (сохраняются только 2 предсуществующие ошибки в `src/cad/__tests__/rust_scene_sync.test.ts:1239,1302`, заведённые как `P5-T106`).
- `npm run build` (`vite build`): **PASS** (`0` ошибок).
