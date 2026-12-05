# Отчёт о выполнении задачи P5-T44

- **Задача**: `P5-T44 [S]` — Строгая валидация `limits_unit` (`'deg' | 'rad'`), вычисление `gearRatio = teeth_a / teeth_b` (с проверкой `> 0`) и учёт `axis_a`/`axis_b` в TS `create_joint` (`src/cad/mcp_dispatcher.ts`)
- **Дата**: 28.11.2026
- **Статус**: ✅ DONE

> **Примечание о выборе задачи в среде выполнения:** задача `P5-T43` (первая строка активного бэклога) затрагивает Rust-крейт `mcp-cad-server` (`crates/mcp-cad-server/src/tools/{mod.rs, physics.rs}`, `mcp_contract_tests.rs`) и требует компиляции/проверки через `cargo test`, тогда как в данном веб-контейнере отсутствует Rust-тулчейн (`cargo`/`rustc`). `P5-T44` — первая открытая задача в `TASKS.md` (зависимость `P5-T34` выполнена), которую можно полностью реализовать и верифицировать тестами в текущем окружении.

---

## 1. Описание проблемы

Выявлено при аудите `case 'create_joint'` в `P5-T34`:
1. В `src/cad/mcp_dispatcher.ts` параметр `limits_unit` не валидировался — любая неизвестная строка кроме `'rad'` (а также нестроковые значения) молча трактовалась как `'deg'`, а при отсутствии `limits` вообще игнорировалась.
2. При создании `joint_type: "gear"` TS-диспетчер читал только `params.gear_ratio` / `params.ratio` без валидации ненулевой конечности, игнорировал `teeth_a`/`teeth_b` (в отличие от Rust `crates/mcp-cad-server/src/tools/physics.rs:275-324`, вычисляющего `ratio = teeth_a / teeth_b` с проверкой `> 0` и значением по умолчанию `1.0`), а также не читал и не валидировал `axis_a`/`axis_b` (`physics.rs:326-348`).

---

## 2. Выполненные изменения

### `src/types/cad.ts`
- В интерфейс `KinematicJoint` добавлено опциональное поле `axisB?: [number, number, number]` для второй оси вращения зубчатого шарнира (`partB`) в паритете с `anchorB`.

### `src/cad/mcp_dispatcher.ts`
- В `cloneEngineState` добавлено глубокое клонирование `axisB` для изоляции транзакционных снимков состояния.
- В `case 'create_joint'`:
  - Добавлена строгая регистронезависимая валидация `limits_unit` (`'deg' | 'rad'`, по умолчанию `'deg'` при `undefined`/`null`) — нестроковые и неизвестные значения (`'degrees'`, `'foo'`, `''`, `' deg '`, числа, булевы, объекты) отклоняются с ошибкой независимо от наличия `limits`.
  - Парсинг `axis` переведён на `parseOptVec3('axis', params.axis, defaultAxisVec)` (`[1, 0, 0]` для `prismatic`, `[0, 0, 1]` для остальных типов).
  - Для `jointType === 'gear'` реализован полный паритет с Rust `physics.rs:275-348`:
    - При наличии `ratio` (приоритет) или легаси-алиаса `gear_ratio`: проверка конечности числа и `Math.abs(r) >= 1e-9` (отрицательные ненулевые значения допускаются для сонаправленного/внутреннего зацепления).
    - Иначе при наличии `teeth_a` или `teeth_b`: строгая проверка обоих аргументов (`typeof === 'number' && Number.isFinite(v) && v > 0`), вычисление `r = teeth_a / teeth_b` с проверкой конечности и `Math.abs(r) >= 1e-9`.
    - При отсутствии всех параметров передаточного отношения — значение по умолчанию `gearRatio = 1.0`.
    - Парсинг `axis_a` и `axis_b` через `parseOptVec3` с фолбэком на `axis` (и далее `[0, 0, 1]`), проверкой ненулевой конечной нормы (`>= 1e-7`) и сохранением в `joint.axis` и `joint.axisB`.

### `src/cad/kinematics.ts` и `src/cad/rust_scene_sync.ts`
- В `src/cad/kinematics.ts` (`analyzeMechanism`, `ClosedLoopSolver::evaluateSystem` и `ClosedLoopSolver::commitGears`) для зубчатых шарниров ось второго звена переведена с `j.axis` на `j.axisB || j.axis || [0, 0, 1]`, что обеспечивает корректный кинематический анализ конических/ортогональных передач.
- В `src/cad/rust_scene_sync.ts` (`buildRustSceneSyncBatch`) передача `createArgs.axis_b` переведена на `joint.axisB ?? joint.axis`.

### Тесты
- [`src/cad/cad_engine.test.ts`](../../src/cad/cad_engine.test.ts): добавлен комплексный тест `verifies P5-T44: create_joint strictly validates limits_unit, computes gearRatio = teeth_a / teeth_b, and supports axis_a / axis_b in parity with Rust physics.rs` (валидные/невалидные `limits_unit` с `limits` и без, расчёт `teeth_a / teeth_b`, приоритет `ratio`, легаси `gear_ratio`, дефолт `1.0`, отклонение нулевых/отрицательных/неполных/нечисловых значений, `axis_a`/`axis_b` и их фолбэк, отклонение нулевых/некорректных осей, изоляция `axisB` при клонировании состояния, сквозной расчёт конической передачи `Z -> X` в `analyze_mechanism` с `dof_numeric === 1` и `redundant_constraints === 0`).
- [`src/cad/__tests__/rust_scene_sync.test.ts`](../../src/cad/__tests__/rust_scene_sync.test.ts): добавлен тест `P5-T44: buildRustSceneSyncPlan forwards distinct gear joint axis and axisB to create_joint axis_a/axis_b`.

---

## 3. Верификация

1. **Целевые тесты `P5-T44` и смежные joint-сьюты**:
   - `npx --yes tsx --test --test-name-pattern="P5-T44|P5-T34|P5-T36|P5-T30|BUG-022" src/cad/cad_engine.test.ts`: **5/5 PASS** (`0 failed`).
   - `npx --yes tsx --test src/cad/__tests__/rust_scene_sync.test.ts`: **8/8 PASS** (`0 failed`).
2. **Полный прогон всех 12 TypeScript-сьютов**:
   - **133/134 PASS** (`1` предсуществующее падение `verifies P5-T35` в `cad_engine.test.ts`, уже заведённое как `P5-T47`).
3. **`npm run lint` (`tsc --noEmit`) & `npm run build` (`vite build`)**:
   - **PASS** (`0` ошибок).
4. **Примечание по окружению**: `cargo` и `.git` в текущем контейнере отсутствуют (Rust-код в задаче `P5-T44` не изменялся).

---

## 4. Обнаруженные сопутствующие задачи (добавлены в `TASKS.md`)

1. **`P5-T69 [S]`**: В `crates/mcp-cad-server/src/live_sync.rs:118-137, 722-727` (`LiveSceneJoint` / `serialize_live_joint`) поле `axis_b` у `CadJointType::Gear` явно отбрасывается (`axis_b: _`), а `src/cad/live_sync_adapter.ts:77-89, 306` не принимает и не записывает `axisB` в `KinematicJoint`. Добавить опциональное поле `axis_b` в `LiveSceneJoint` (Rust и TS) с обратной совместимостью и пробросом в `KinematicJoint.axisB`.
2. **`P5-T70 [S]`**: В `src/cad/kinematics.ts:116-134` (`stepKinematicsAssembly`) ветка `joint.type === 'gear'` жёстко привязывает вращение ведомой шестерни к оси `Z` (`gearB.rotation[2] = -gearA.rotation[2] * ratio + meshPhaseOffset`, `angularVelocities[gearB.id] = [0, 0, -wA * ratio]`), игнорируя фактические оси `joint.axis` и `joint.axisB` (X/Y или конические передачи).
