# Отчёт о выполнении задачи P5-T118: Фильтрация `null`-значений параметров DAG в `buildDagInspectorEntries` (`src/cad/dag_inspector.ts:157`)

**Статус:** ✅ ВЫПОЛНЕНО  
**Дата:** 06.12.2026  
**Компоненты:** `src/cad/dag_inspector.ts`, `src/cad/__tests__/dag_inspector.test.ts`

---

## 1. Контекст и постановка проблемы

При живой браузерной проверке режима Студии в ходе `P5-T97` было выявлено, что функция `buildDagInspectorEntries` (`src/cad/dag_inspector.ts:157`) пропускает только `val === undefined` (и `val === null` исключительно для ключей бинарных буферов `mesh`/`tool_mesh`). Необязательные поля `Option<[f64; 3]>` из Live MCP Sync (например, `position: null`, `rotation_deg: null`) проваливались в ветку `kind: 'readonly'` и отображались в инспекторе `CadLeftSidebar` как строки `Позиция · null` / `Поворот · null`.

---

## 2. Выполненные изменения

1. **Фильтрация `null`-параметров DAG (`src/cad/dag_inspector.ts`)**:
   - В `buildDagInspectorEntries` условие пропуска заменено на `if (val === undefined || val === null) { continue; }`.
   - Удалена ставшая избыточной внутренняя проверка `if (val === null)` в ветке `INTERNAL_BINARY_MESH_KEYS` / `isBinaryMeshGeometry`.
   - Нулевые числа (`0`), `false` и пустые строки `""` сохраняются без изменений.
2. **Unit-тесты (`src/cad/__tests__/dag_inspector.test.ts`)**:
   - Добавлен тест `skips all null optional DAG parameters such as position and rotation_deg (P5-T118)`, проверяющий пропуск `position: null`, `rotation_deg: null`, `axis: null`, `tool_mesh: null`, `unused: undefined` при сохранении `height: 0` и `through: false`.
3. **Синхронизация документации**:
   - Обновлены `TASKS.md`, `CHANGELOG.md`, `README.md` (`TS 218/218`), `PROJECT_CONTEXT.md` (§7.3).

---

## 3. Новые проблемы

Новых проблем вне скоупа текущей задачи при выполнении `P5-T118` не обнаружено.

---

## 4. Верификация

- `npx --yes tsx --test src/cad/__tests__/dag_inspector.test.ts`: **8/8 PASS** (`0 failed`).
- `npm test` (все **17** TS-сьютов из `package.json`): **218/218 PASS** (`0 failed`, 100% PASS).
- `npm run lint` (`tsc --noEmit`): **0** ошибок во всём проекте.
- `npm run build` (`vite build`): **PASS** (`0` ошибок).
