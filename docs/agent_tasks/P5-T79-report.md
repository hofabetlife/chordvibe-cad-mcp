# Отчёт о выполнении задачи P5-T79: Исключение принудительной перезаписи моторов (`set_joint_motor`) для пассивных межзвенных и вторичных шарниров в `buildRustSceneSyncPlan` (`src/cad/rust_scene_sync.ts`)

**Статус:** ✅ ВЫПОЛНЕНО  
**Дата:** 06.12.2026  
**Компоненты:** `src/cad/rust_scene_sync.ts`, `src/cad/__tests__/rust_scene_sync.test.ts`

---

## 1. Контекст и постановка проблемы

При реализации `P5-T49` было выявлено, что в `buildRustSceneSyncPlan` (`src/cad/rust_scene_sync.ts`) при `config.scenarioMode !== 'impact_crush'` любой `revolute` или `prismatic` шарнир, у которого `targetPartId` совпадает с `activePartIds[0]` или `activePartIds[1]` — включая пассивные (`motorEnabled: false`) межзвенные шарниры между двумя подвижными деталями (`partA !== 'ground' && partB !== 'ground'`) и вторичные grounded-шарниры на том же звене — получал принудительное `shouldDrive = true` и перезапись `target_velocity`/`max_force` из `config.motorRpmLeft` / `config.motorRpmRight` или тормозного момента `torque_overload`. Кроме того, явно включённые (`motorEnabled: true`) межзвенные и вторичные приводы также перезаписывались параметрами `DestructionSimConfig`.

---

## 2. Выполненные изменения

1. **Выбор первичных grounded-приводов в `src/cad/rust_scene_sync.ts`**:
   - Добавлена чистая функция `selectPrimaryGroundedJointIndices(joints, resolveJointPart, activePartIds, gearDriverPartIdSet, scenarioMode)`, которая при `scenarioMode !== 'impact_crush'` выбирает не более одного первичного **grounded** (`partA === 'ground' || partB === 'ground'`) шарнира (`revolute`/`prismatic`) на каждое из двух ведущих/ведомых звеньев (`activePartIds[0]`, `activePartIds[1]`), отдавая приоритет явно включённым (`motorEnabled: true`) и вращательным (`revolute`) шарнирам и допуская пассивный (`motorEnabled: false`) первичный grounded-шарнир только для шестерён парного зубчатого сценария (`gearDriverPartIdSet`, чтобы не ломать тормозной момент в `torque_overload` при пассивном ведомом вале, но и не включать приводы на пассивных grounded-шарнирах обычных механизмов).
   - В основном цикле синхронизации шарниров `buildRustSceneSyncPlan` переопределение `targetVel`, `maxTorqueNm` и `shouldDrive = true` из `DestructionSimConfig` применяется только к шарниру с `primaryGroundedJointByDestrIdx.get(destrIdx) === jointIdx`.
   - Пассивные (`motorEnabled: false`) межзвенные шарниры (`partA !== 'ground' && partB !== 'ground'`) и вторичные grounded-шарниры сохраняют `shouldDrive = false` и не получают лишний `set_joint_motor`, а явно включённые (`motorEnabled: true`) межзвенные и вторичные приводы сохраняют собственные `targetVel` и `maxTorqueNm`.
2. **Автотесты (`src/cad/__tests__/rust_scene_sync.test.ts`)**:
   - Добавлен тест `P5-T79: buildRustSceneSyncPlan does not force set_joint_motor on passive inter-link or secondary joints while preserving counter_clash and torque_overload gear drives`, проверяющий:
     - `counter_clash` с вторичными пассивными grounded-шарнирами (до и после первичного вала в массиве `joints`), пассивными межзвенными `revolute`/`prismatic` шарнирами и активным межзвенным приводом `motorEnabled: true` (сохраняющим собственные скорость и усилие);
     - `torque_overload` с пассивным (`motorEnabled: false`) ведомым валом шестерни (корректный тормозной момент `0` / `0.85 * impactTorqueNm`) при отсутствии `set_joint_motor` на вторичных и межзвенных шарнирах;
     - не-зубчатый 2-звенный механизм в режиме `counter_clash` по умолчанию (сохранение пассивного межзвенного и пассивного grounded-шарниров без привода).

---

## 3. Выявленные сопутствующие проблемы

Новых проблем вне скоупа `P5-T79` не выявлено.

---

## 4. Верификация

- `npx --yes tsx --test src/cad/__tests__/rust_scene_sync.test.ts`: **14/14 PASS** (`0 failed`).
- `npm test`: **179/183 PASS** (сохраняются только 4 предсуществующих падения счётчиков инструментов/воркбенчей в `src/cad/cad_engine.test.ts:509,537,1102,3218` — `P5-T105`; новых падений `0`).
- `npm run lint` (`tsc --noEmit`): **0** ошибок в изменённом коде (сохраняются только 2 предсуществующие ошибки в `src/cad/__tests__/rust_scene_sync.test.ts:1239,1302`, заведённые как `P5-T106`).
- `npm run build` (`vite build`): **PASS** (`0` ошибок).
