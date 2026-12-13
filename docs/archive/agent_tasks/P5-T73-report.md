# Отчёт о выполнении задачи P5-T73: Обнуление `linearVelocities` на упорах `joint.limits` и валидация конечности `joint.limits` / нулевого хода `[c, c]` для призматических шарниров в `stepKinematicsAssembly` (`src/cad/kinematics.ts`)

**Статус:** ✅ ВЫПОЛНЕНО  
**Дата:** 06.12.2026  
**Компоненты:** `src/cad/kinematics.ts`, `src/cad/cad_engine.test.ts`

---

## 1. Контекст и постановка проблемы

При реализации `P5-T46` для вращательных шарниров (`joint.type === 'revolute'`) в `stepKinematicsAssembly` (`src/cad/kinematics.ts`) было выявлено, что ветка `joint.type === 'prismatic'` (`src/cad/kinematics.ts:119-144`) имеет три дефекта при работе с `joint.limits`:
1. При достижении нижнего (`minL`) или верхнего (`maxL`) упора перемещение `dPos` зажималось, но `linearVelocities[targetPart.id]` выставлялась в полную скорость привода `[ux * vel, uy * vel, uz * vel]` вместо `[0, 0, 0]`.
2. Проверка `if (joint.limits)` не валидировала длину кортежа и `Number.isFinite`, из-за чего нечисловые или неполные пределы (например, `[NaN, 0.5]` или `[0.5]`) пробрасывали `NaN` в `joint.currentAngleRad` и `targetPart.position`.
3. Не обрабатывался случай нулевого диапазона хода `[c, c]` (включая `[0, 0]` и `[0.25, 0.25]`) и не нормализовался знак `-0` в векторе `linearVelocities`.

---

## 2. Выполненные изменения

1. **Общий helper валидации и зажима шага по `limits` в `src/cad/kinematics.ts`**:
   - Добавлены функции `hasFiniteJointLimits` (проверка 2-элементного конечного числового кортежа `limits`) и `clampJointStepWithLimits(currentValue, velocity, dtSeconds, limits)` (поддержка `[min, max]` и перевёрнутых `[max, min]`, точная фиксация на `minL`/`maxL`, нулевой диапазон `maxL - minL <= 1e-12` с `effectiveVelocity = 0`, обнуление скорости в направлении упора и сохранение ненулевой скорости при реверсе от упора, нормализация `-0` → `0`).
   - Общая логика `clampJointStepWithLimits` переиспользована в обеих ветках `joint.type === 'revolute'` и `joint.type === 'prismatic'` в `stepKinematicsAssembly`.
2. **Обновление ветки `joint.type === 'prismatic'` (`src/cad/kinematics.ts`)**:
   - Использование `finiteLimits = hasFiniteJointLimits(joint.limits) ? joint.limits : undefined` при расчёте `defaultDir` и при зажиме шага `clampJointStepWithLimits`.
   - Запись `linearVelocities[targetPart.id]` через `effectiveVel` с нормализацией `-0` → `0` по каждой координатной компоненте (`vx`, `vy`, `vz`).
3. **Модульные тесты (`src/cad/cad_engine.test.ts`)**:
   - Добавлен тест `verifies P5-T73: prismatic joint.limits clamp displacement, zero linearVelocities at stops and [c, c], preserve reverse velocity, and handle non-finite limits`, проверяющий:
     - сквозной сценарий MCP `create_joint` (`limits: [-100, 200]` мм → `[-0.1, 0.2]` м) + `set_joint_motor` (`1.0 м/с`) + `run_physics_simulation` (фиксация `currentAngleRad` и `position[0]` на `+0.2` м, `linearVelocity: [0, 0, 0]` без `-0`, `analyze_mechanism` с `boundary: 'max'` и `motor_blocked: true`);
     - реверс от верхнего упора (сохранение `[-1.0, 0, 0]` при `dt = 0` и на промежуточном шаге `dt = 0.1`, затем фиксация на `-0.1` м и `[0, 0, 0]` без `-0`);
     - обратный порядок пределов `[0.3, -0.15]` с отрицательной немасштабированной осью `[0, -2, 0]`;
     - нулевой диапазон хода `[0, 0]` и `[0.25, 0.25]` при `dt = 0` и `dt > 0` в обоих направлениях;
     - устойчивость к нечисловым (`[NaN, 0.5]`) и неполным (`[0.5]`) пределам без появления `NaN`.

---

## 3. Выявленные сопутствующие проблемы (заведены в `TASKS.md`)

- **`P5-T114 [S]`**: В `evaluateJointLimitStatusTS` (`src/cad/kinematics.ts:543-625`, используется в `analyze_mechanism`) флаг блокировки привода `motorSign` читает только `j.motorSpeedRpm` (`kinematics.ts:583`), игнорируя `j.motorLinearSpeedMs` у призматических шарниров (в том числе из `mapRustJointsToWebStudio` в `src/cad/live_sync_adapter.ts:444-448`, где `motorSpeedRpm === 0` при ненулевом `motorLinearSpeedMs`), а также не проверяет `hasFiniteJointLimits` и порядок `[max, min]` в `j.limits`.

---

## 4. Верификация

- `npx --yes tsx --test --test-name-pattern="verifies P5-T73|verifies P5-T46|verifies P5-T35|verifies P5-T70" src/cad/cad_engine.test.ts`: **4/4 PASS** (`0 failed`).
- `npm test`: **174/178 PASS** (те же 4 предсуществующих падения счётчиков инструментов/воркбенчей в `src/cad/cad_engine.test.ts:509, 537, 1102, 3218` — `P5-T105`; новых падений `0`).
- `npm run lint` (`tsc --noEmit`): **0** ошибок в `src/cad/kinematics.ts` и `src/cad/cad_engine.test.ts` (сохраняются только 2 предсуществующие ошибки в `src/cad/__tests__/rust_scene_sync.test.ts:1239,1302`, заведённые как `P5-T106`).
- `npm run build` (`vite build`): **PASS** (`0` ошибок).
