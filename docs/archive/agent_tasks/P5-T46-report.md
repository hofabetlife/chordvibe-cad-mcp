# Отчёт о выполнении задачи P5-T46

- **Задача**: `P5-T46 [S]` — Зажим угла вращательного шарнира (`joint.type === 'revolute'`) по `joint.limits` в `stepKinematicsAssembly` (`src/cad/kinematics.ts:41-68`)
- **Дата**: 28.11.2026
- **Статус**: ✅ DONE

> **Примечание о выборе задачи в среде выполнения:** задача `P5-T43` (первая строка активного бэклога) затрагивает Rust-крейт `mcp-cad-server` (`crates/mcp-cad-server/src/tools/{mod.rs, physics.rs}`, `mcp_contract_tests.rs`) и требует компиляции/проверки через `cargo test`, тогда как в данном веб-контейнере отсутствует Rust-тулчейн (`cargo`/`rustc`). `P5-T46` — первая открытая задача в `TASKS.md` (зависимость `P5-T35` выполнена), которую можно полностью реализовать и верифицировать тестами в текущем окружении.

---

## 1. Описание проблемы

Выявлено при аудите `stepKinematicsAssembly` в `P5-T35`:
- Ветка `joint.type === 'prismatic'` (`src/cad/kinematics.ts`) зажимала перемещение `dPos` и координату `joint.currentAngleRad` в пределах `[minL, maxL]` из `joint.limits`, однако ветка `joint.type === 'revolute'` (`src/cad/kinematics.ts:41-68`) вообще не проверяла `joint.limits` и прибавляла `dTheta = omegaRadSec * dtSeconds` без ограничений.
- В результате вращательные шарниры с заданными угловыми упорами в локальной кинематике (`stepKinematicsAssembly`) и `run_physics_simulation` продолжали бесконечно проворачиваться сквозь `[minRad, maxRad]` с ненулевой угловой скоростью.

---

## 2. Выполненные изменения

### `src/cad/kinematics.ts`
- В ветке `joint.type === 'revolute'` функции `stepKinematicsAssembly` (строки `41-100`) добавлена проверка валидного конечного 2-элементного кортежа `joint.limits` (`Array.isArray(joint.limits) && joint.limits.length === 2 && Number.isFinite(joint.limits[0]) && Number.isFinite(joint.limits[1])`):
  - Вычисляются границы `minL = Math.min(joint.limits[0], joint.limits[1])` и `maxL = Math.max(joint.limits[0], joint.limits[1])` (поддержка и обратного порядка `[max, min]`).
  - Для заблокированных шарниров с нулевым диапазоном хода (`maxL - minL <= 1e-12`) угол фиксируется в `minL`, а `effectiveOmega` безусловно обнуляется (в том числе при `dtSeconds === 0` и любом знаке скорости привода).
  - При достижении или перелёте нижней (`nextAngle <= minL`) или верхней (`nextAngle >= maxL`) границы `dTheta` и `nextAngle` зажимаются строго на упоре (`minL`/`maxL`, без накопления погрешности округления), а `effectiveOmega` обнуляется, если привод направлен в упор (`omegaRadSec <= 0` на `minL` или `omegaRadSec >= 0` на `maxL`), сохраняя ненулевую скорость при реверсе от упора (включая кадр `dt = 0`).
  - При записи `angularVelocities[targetPart.id]` используется `signedOmega = effectiveOmega === 0 ? 0 : effectiveOmega * sign`, исключающий появление `-0` при отрицательных осях вращения.

### Тесты
- [`src/cad/cad_engine.test.ts`](../../src/cad/cad_engine.test.ts): добавлен тест `verifies P5-T46: revolute joint.limits clamp angle and zero angular velocity at stops in stepKinematicsAssembly and run_physics_simulation`, проверяющий:
  1. сквозной сценарий MCP `create_joint` (`limits: [-45, 90]` в `'deg'` → `[-π/4, π/2]` рад) + `set_joint_motor` + `run_physics_simulation` (зажим угла и `rotation[2]` строго на `+π/2`, обнуление `angularVelocity` до `[0, 0, 0]` в финальном кадре и диагностика `joints_at_limits: [{ boundary: 'max', motor_blocked: true }]` в `analyze_mechanism`);
  2. реверс привода от верхнего упора (сохранение `-4.0 rad/s` при `dt = 0` и на промежуточном шаге, затем зажим на нижнем упоре `-π/4` с обнулением угловой скорости);
  3. перевёрнутый кортеж `[max, min]` и отрицательную ось `[0, -1, 0]` (отсутствие `-0` в `angularVelocities`);
  4. заблокированный шарнир с нулевым ходом `[0, 0]` при `dt = 0` и `dt > 0` в обоих направлениях;
  5. неограниченный шарнир (`limits: undefined`) и защиту от нечисловых пределов (`[NaN, Math.PI]`) без порчи `currentAngleRad`.

---

## 3. Верификация

1. **Целевой тест `P5-T46`**:
   - `npx --yes tsx --test --test-name-pattern="P5-T46" src/cad/cad_engine.test.ts`: **1/1 PASS** (`0 failed`).
2. **Полный прогон всех 12 TypeScript-сьютов**:
   - `npx --yes tsx --test src/cad/cad_engine.test.ts src/cad/__tests__/*.test.ts src/server/__tests__/*.test.ts`: **135/136 PASS** (`1` предсуществующее падение `verifies P5-T35` в `src/cad/cad_engine.test.ts`, уже заведённое как `P5-T47`).
3. **`npm run lint` (`tsc --noEmit`) & `npm run build` (`vite build`)**:
   - **PASS** (`0` ошибок).
4. **Примечание по окружению**: `cargo`/`rustc` в данном веб-контейнере отсутствуют (Rust-код в `P5-T46` не изменялся; чисто логическое изменение без UI-поверхности).

---

## 4. Обнаруженные сопутствующие задачи (добавлены в `TASKS.md`)

1. **`P5-T73 [S]`**: В ветке `joint.type === 'prismatic'` функции `stepKinematicsAssembly` (`src/cad/kinematics.ts:119-144`) при достижении упоров `minL`/`maxL` или нулевого диапазона `[c, c]` линейная скорость `linearVelocities[targetPart.id]` на строке `143` продолжает выставляться в полную скорость привода `[ux * vel, uy * vel, uz * vel]` вместо `[0, 0, 0]`, а также отсутствует проверка `Number.isFinite` и длины кортежа `joint.limits` (нечисловые пределы пробрасывают `NaN` в `currentAngleRad` и `targetPart.position`).
