# Отчёт о выполнении задачи P5-T114: Учёт `motorLinearSpeedMs` для призматических шарниров и валидация конечности/порядка `limits` в `evaluateJointLimitStatusTS` (`src/cad/kinematics.ts`)

**Статус:** ✅ ВЫПОЛНЕНО  
**Дата:** 06.12.2026  
**Компоненты:** `src/cad/kinematics.ts`, `src/cad/cad_engine.test.ts`

---

## 1. Контекст и постановка проблемы

При аудите [`src/cad/kinematics.ts`](../../src/cad/kinematics.ts) и [`src/cad/live_sync_adapter.ts`](../../src/cad/live_sync_adapter.ts) в ходе [`P5-T73`](P5-T73-report.md) были выявлены три дефекта в оценке упоров и нулевого диапазона хода для `analyzeMechanism`:
1. В `evaluateJointLimitStatusTS` знак скорости привода `motorSign` вычислялся только через `Math.sign(j.motorSpeedRpm)`, полностью игнорируя `j.motorLinearSpeedMs` у призматических шарниров. Для Live-Sync шарниров (`mapRustJointsToWebStudio` выставляет `motorSpeedRpm = 0` и `motorLinearSpeedMs = rawTargetVel`) и прямых призматических приводов `motor_blocked` на упоре ошибочно возвращался как `false`.
2. `evaluateJointLimitStatusTS` и `isZeroRangeLimits` не проверяли конечность 2-элементного кортежа `j.limits` (`Number.isFinite`), из-за чего невалидные массивы (например, `[null, null]` или `[0.5]`) могли давать ложный `isZeroRangeLimits === true` (блокировку DOF) или падать на форматировании.
3. `evaluateJointLimitStatusTS` не нормализовала перевёрнутый порядок `limits = [max, min]`, вследствие чего шарнир в допустимом интервале ошибочно помечался как вышедший за границы `below_min`/`above_max`.

---

## 2. Выполненные изменения

1. **Нормализация `limits` и учёт `motorLinearSpeedMs` ([`src/cad/kinematics.ts`](../../src/cad/kinematics.ts))**:
   - Добавлен helper `normalizeFiniteJointLimits(limits)`, опирающийся на `hasFiniteJointLimits` (проверка 2-элементного массива с `Number.isFinite` для обоих элементов) и возвращающий `[minV, maxV]` в каноническом порядке с нормализацией `-0` → `0`.
   - Добавлен helper `getJointMotorSign(j)`: при `j.motorEnabled === true` для `j.type === 'prismatic'` приоритетно используется знак конечного `j.motorLinearSpeedMs` (при `|motorLinearSpeedMs| > 1e-6`), с фолбэком на `j.motorSpeedRpm` (при `|motorSpeedRpm| > 1e-6`), как в `stepKinematicsAssembly`.
   - `isZeroRangeLimits` переведена на `normalizeFiniteJointLimits(limits)`, исключая ложное срабатывание на нечисловых/неполных кортежах.
   - `evaluateJointLimitStatusTS` переведена на `normalizeFiniteJointLimits(j.limits)` (включая передачу `normalizedLimits` в `unwrapAngleNearLimits` и возврат отсортированного `status.limits: [minV, maxV]`) и `getJointMotorSign(j)`.

2. **Автотесты ([`src/cad/cad_engine.test.ts`](../../src/cad/cad_engine.test.ts))**:
   - Импортированы `analyzeMechanism` и `mapRustJointsToWebStudio`.
   - Добавлен целевой тест `verifies P5-T114: evaluateJointLimitStatusTS / analyzeMechanism handles prismatic motorLinearSpeedMs, reversed [max, min] limits, and non-finite/malformed limits`, проверяющий:
     - призматический шарнир из `mapRustJointsToWebStudio` (`motorSpeedRpm === 0`, `motorLinearSpeedMs !== 0`) на верхнем и нижнем упорах и при реверсе от упора;
     - приоритет `motorLinearSpeedMs` над устаревшим `motorSpeedRpm`, фолбэк на `motorSpeedRpm` при `motorLinearSpeedMs === 0` и `motor_blocked === false` при нулевой целевой скорости с `motorEnabled: true`;
     - нормализацию обратного порядка `[max, min]` для призматических и вращательных шарниров (отсутствие ложного срабатывания внутри интервала и корректный `boundary`/`limits`/`motor_blocked` на упорах);
     - устойчивость `analyzeMechanism` (без исключений, `joints_at_limits: []`, `dof_numeric === 1`) к нечисловым и неполным `limits` (`[NaN, 0.2]`, `[0.2, Infinity]`, `[0.5]`, `[null, null]`).

---

## 3. Верификация

Все проверки выполнены после финальных правок:
- `npx --yes tsx --test --test-name-pattern="verifies P5-T114|verifies P5-T73" src/cad/cad_engine.test.ts`: **2/2 PASS** (`0 failed`).
- `npm test` (все 15 TS-сьютов в `package.json`): **198/198 PASS** (`0 failed`, 100% PASS).
- `npm run lint` (`tsc --noEmit`): **PASS** (`0` ошибок во всём проекте, exit code `0`).
- `npm run build` (`vite build`): **PASS** (`0` ошибок).
