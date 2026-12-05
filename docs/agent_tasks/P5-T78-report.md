# Отчёт о выполнении задачи P5-T78: Поворот локальных осей шарниров (`joint.axis`, `joint.axisB`) в запечённую мировую СК деталей с ненулевым `part.rotation` в `buildRustSceneSyncPlan` (`src/cad/rust_scene_sync.ts`)

**Статус:** ✅ ВЫПОЛНЕНО  
**Дата:** 06.12.2026  
**Компоненты:** `src/cad/rust_scene_sync.ts`, `src/cad/__tests__/rust_scene_sync.test.ts`

---

## 1. Контекст и постановка проблемы

При реализации `P5-T49` было выявлено, что в `buildRustSceneSyncPlan` (`src/cad/rust_scene_sync.ts`):
1. Поворот детали `part.rotation` передаётся в Rust `transform_part` (`rotation_deg`) и запекается в вершины сетки, тогда как `RigidBody::from_part` оставляет `rb.orientation = identity`.
2. При формировании вызовов `create_joint` (включая явно заданные `revolute`/`prismatic`/`gear` шарниры и автосинтезируемые `auto_rev_*`/`auto_gear_*` для пары шестерён) поля `axis`, `axis_a` и `axis_b` передавались «как есть» из `joint.axis` / `joint.axisB` (и зашитого `[0, 0, 1]`) без поворота через `rotateVec3RpyRad(part.rotation)` в мировую СК, из-за чего на повёрнутых деталях оси шарниров и зубчатого зацепления на стороне Rust оказывались смещены.

---

## 2. Выполненные изменения

1. **Преобразование локальных осей шарниров в мировую СК (`src/cad/rust_scene_sync.ts`)**:
   - Добавлен helper `transformPartLocalAxisToWorld(part, localAxis)`, который возвращает защитную копию `localAxis` (с очисткой `-0` через `cleanZero`) без изменений для мировых grounded-концов (`part === undefined`) и поворачивает локальную ось в запечённую мировую СК через `rotateVec3RpyRad(localAxis, part.rotation)` для деталей с заданной `CadPart` (не применяя `part.scale`, так как оси — направления).
   - Согласована конвенция осей в паритете с `src/cad/kinematics.ts` (`analyzeMechanism`, `solveKinematics`) и `P5-T49`:
     - Для `axis` / `axis_a` источником СК выступает `partAObj ?? rawPartAObj` (активная деталь `partA`, статический стенд `rawPartAObj`, либо мировая СК при `'ground'`/`'world'`). Тем самым локальные оси не-grounded шарниров, статических стендов и обратных grounded-шарниров (`partA` активна, `partB = 'ground'`) корректно поворачиваются в мир, а мировые grounded-оси (`partA = 'ground'`, `partB` повёрнута) сохраняются без искажения.
     - Для `gear` поле `axis_b` (`joint.axisB ?? joint.axis`) поворачивается в СК `partBObj ?? rawPartBObj`, а `createArgs.axis` и `createArgs.axis_a` получают независимые массивы `axisAWorld`.
   - В автосинтезируемых шарнирах шестерён (`auto_rev_*` и `auto_gear_*`) вектор `[0, 0, 1]` также прогоняется через `transformPartLocalAxisToWorld(gearPart, [0, 0, 1])`, что сохраняет `[0, 0, 1]` при чисто Z-поворотах и корректно ориентирует наклонные шестерни.
2. **Автотесты (`src/cad/__tests__/rust_scene_sync.test.ts`)**:
   - Добавлен тест `P5-T78: buildRustSceneSyncPlan rotates local joint.axis and joint.axisB into baked world frame while preserving world grounded axes`, покрывающий:
     - не-grounded `prismatic` и `revolute` на повёрнутых деталях (в т.ч. с неизотропным `scale` и составными RPY-углами + проверку отсутствия алиасинга массива `axis`);
     - `gear` с явными `axis`/`axisB` и без `axisB` (фолбэк `axisB -> axis` в СК `partB`, независимость `axis`/`axis_a`/`axis_b`);
     - grounded-шарниры (`partA = 'ground'` с мировой осью на повёрнутой `partB`, наклонный статический стенд `rawPartAObj`, обратный grounded `partA -> 'WORLD'`);
     - автосинтезируемые `auto_rev_*` и `auto_gear_*` на наклонённой и Z-повёрнутой шестернях.

---

## 3. Выявленные сопутствующие проблемы

Новых проблем вне скоупа `P5-T78` не выявлено.

---

## 4. Верификация

- `npx --yes tsx --test src/cad/__tests__/rust_scene_sync.test.ts`: **13/13 PASS** (`0 failed`).
- `npm test`: **178/182 PASS** (сохраняются только 4 предсуществующих падения счётчиков инструментов/воркбенчей в `src/cad/cad_engine.test.ts:509,537,1102,3218` — `P5-T105`; новых падений `0`).
- `npm run lint` (`tsc --noEmit`): **0** ошибок в изменённых файлах (сохраняются только 2 предсуществующие ошибки в `src/cad/__tests__/rust_scene_sync.test.ts:1239,1302`, заведённые как `P5-T106`).
- `npm run build` (`vite build`): **PASS** (`0` ошибок).
