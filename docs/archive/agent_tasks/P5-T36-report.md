# Отчёт по задаче P5-T36: Масштабирование `anchor_a`/`anchor_b` по `length_unit` (`kToM`) и сохранение отдельного поля `anchorB` в TS `create_joint`

**Статус:** ✅ Выполнено  
**Дата:** 26.11.2026  

---

## 1. Описание проблемы
При сверке TS-диспетчера `create_joint` (`src/cad/mcp_dispatcher.ts:1468-1481`) с Rust-реализацией (`crates/mcp-cad-server/src/tools/physics.rs:180-274`) в `P5-T30` было выявлено три расхождения:
1. Координаты `anchor_a`, `anchor_b` (и легаси-алиаса `anchor`) не масштабировались через `kToM` (`0.001` для `length_unit = 'mm'` по умолчанию, `1.0` для `'m'`), хотя `analyzeMechanism` и `sweepJoint` в `src/cad/kinematics.ts` интерпретируют `joint.anchor` и `joint.anchorB` строго в метрах СИ.
2. Отдельное поле `anchorB` вообще не записывалось в `KinematicJoint`; вместо этого выполнялся фолбэк `params.anchor ?? params.anchor_a ?? params.anchor_b`, из-за чего передача только `anchor_b` ошибочно записывалась в `anchor` (точку крепления детали A), а реальная точка крепления детали B терялась.
3. Отсутствовала строгая валидация 3-элементного конечного числового массива для `anchor_a`/`anchor_b`/`anchor`, а в `cloneEngineState` (`src/cad/mcp_dispatcher.ts:422-426`) поля `anchorB` и `limits` не клонировались глубоко.

> **Примечание о выборе задачи в среде выполнения:** задачи `P5-T21`–`P5-T26` относятся к Rust-крейтам (`mcp-cad-fea`, `mcp-cad-server`) и требуют компиляции/проверки через `cargo test`, тогда как в данном веб-контейнере отсутствует Rust-тулчейн (`cargo`/`rustc`). `P5-T36` — первая открытая задача в `TASKS.md` (зависимость `P5-T30` выполнена), которую можно полностью выполнить и верифицировать в текущем окружении.

---

## 2. Реализованное решение и верификация
1. **[`src/cad/mcp_dispatcher.ts`](../../src/cad/mcp_dispatcher.ts)**:
   - В `cloneEngineState` (строки `422–430`) добавлено глубокое клонирование `anchorB` и `limits` для изоляции транзакционных снимков состояния.
   - В `case 'create_joint'` (строки `1467–1529`) добавлены вспомогательные функции `parseOptVec3` (проверка массива длины 3 из конечных чисел в паритете с `physics.rs:180-200`) и `scaleAnchor` (умножение на `kToM` в паритете с `physics.rs:202-204`).
   - `anchor` заполняется из `anchor_a` (с фолбэком на легаси-алиас `anchor`, иначе `[0, 0, 0]`) с масштабированием по `kToM`; `anchor_b` больше не протекает в `anchor`.
   - `anchorB` заполняется из `anchor_b` (иначе `[0, 0, 0]` для не-зубчатых шарниров, и `undefined` по умолчанию для `joint_type: 'gear'` в паритете с `live_sync_adapter.ts`) с масштабированием по `kToM`.
2. **[`src/types/cad.ts`](../../src/types/cad.ts)** (`KinematicJoint`, строки `201–204`):
   - Добавлены JSDoc-комментарии, фиксирующие инвариант метров СИ для `anchor` и `anchorB`.
3. **[`src/cad/cad_engine.test.ts`](../../src/cad/cad_engine.test.ts)**:
   - В тесте `BUG-022` (строки `1253–1295`) вызовы `create_joint` с СИ-значениями дополнены явными `length_unit: 'm'` и `limits_unit: 'rad'`, а также проверками `jSph.joints[2].anchor === [0, 0, 0.1]`, `anchorB === [0, 0, 0]` и `jGear.joints[4].anchorB === undefined`.
   - Добавлен unit-тест `verifies P5-T36: create_joint scales anchor_a/anchor_b/anchor by length_unit (kToM) and stores separate anchorB in parity with Rust physics.rs` (строки `4006–4211`), проверяющий:
     - масштабирование `anchor_a`/`anchor_b` при `length_unit: 'mm'` (по умолчанию) и сохранение при `length_unit: 'm'`;
     - отсутствие утечки `anchor_b` в `anchor` при передаче только `anchor_b`;
     - масштабирование легаси-алиаса `anchor` и приоритет `anchor_a` над `anchor`;
     - `anchorB === undefined` по умолчанию для `joint_type: 'gear'`;
     - отклонение некорректных значений `anchor_a`/`anchor_b`/`anchor` (не-массив, неверная длина, не-число, `NaN`, `Infinity`);
     - изоляцию `anchorB` при клонировании состояния;
     - сквозную работу `analyze_mechanism` и `sweep_joint` на шарнирном рычаге, созданном с `anchor_a: [100, 0, 0]` и `anchor_b: [-50, 0, 0]` в `mm` (столкновение с препятствием на `[0.1, 0.08, 0]` на шаге `16` / `80°`).

---

## 3. Выявленные сопутствующие проблемы (добавлены в `TASKS.md`)
- **`P5-T47 [S]`**: Предсуществующее расхождение `detectPressAssembly` (`src/cad/press_simulation.ts:494-495`: ограничение `clearanceToBase = baseFaceS - pressMaxS - solidHeightM`) и теста `verifies P5-T35` (`src/cad/cad_engine.test.ts:3865-3903`), который ожидает `maxStrokeM == 1.25 м`, тогда как фактический зазор до `solidHeightM` составляет `1.10 м`.
- **`P5-T48 [S]`**: Неполный паритет валидации в TS `create_joint` (`src/cad/mcp_dispatcher.ts:1426-1439, 1504-1507`): `joint_type` не нормализуется и не валидируется, `ground`/`world` проверяется регистрозависимо и только для `part_a`, не запрещается самосоединение `part_a == part_b`, а дублирующий `joint_id` молча перезаписывает шарнир вместо возврата ошибки `JOINT_ALREADY_EXISTS`.
- **`P5-T49 [S]`**: В `buildRustSceneSyncBatch` (`src/cad/rust_scene_sync.ts:650-668`) для обоих параметров `anchor_a` и `anchor_b` передаётся одинаковый `anchorWorld = isGrounded ? targetPos : joint.anchor`, что теряет `joint.anchorB` и запечённые мировые смещения `syncedPositions` для не-grounded и смещённых шарниров.

---

## 4. Затронутые и проверенные файлы
- `src/cad/mcp_dispatcher.ts`
- `src/types/cad.ts`
- `src/cad/cad_engine.test.ts`
- `TASKS.md`
- `PROJECT_CONTEXT.md`
- `docs/PROGRESS.md`
- `CHANGELOG.md`
- `docs/agent_tasks/P5-T36-report.md`

---

## 5. Результаты проверок и тестов
1. **Целевые тесты (`npx --yes tsx --test --test-name-pattern="P5-T36|BUG-022|P5-T30|P5-T34" src/cad/cad_engine.test.ts`)**:
   - **4/4 PASS** (`0 failed`).
2. **Полный прогон всех 11 TypeScript-сьютов (`cad_engine`, `analyze_mechanism`, `destruction_engine`, `ortho_views`, `field_colormaps`, `coupled_sim_stream`, `helix_primitive`, `live_sync_adapter`, `press_simulation`, `rust_scene_sync`, `live_sync_store`)**:
   - **117/118 PASS** (`1` предсуществующее падение в `verifies P5-T35`, воспроизводится до правок `P5-T36`, заведено в `TASKS.md` как `P5-T47`).
3. **`npm run lint` (`tsc --noEmit`) & `npm run build` (`vite build`)**:
   - **PASS** (`0` ошибок).
4. **Примечание по окружению**: `cargo` и `.git` в текущем контейнере отсутствуют (Rust-код в задаче `P5-T36` не изменялся; git-коммит невозможен без каталога `.git`).
