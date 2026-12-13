# Отчёт о выполнении задачи P5-T49

- **Задача**: `P5-T49 [S]` — Учёт `joint.anchorB` и запечённых мировых позиций `syncedPositions` при формировании `anchor_a`/`anchor_b` для не-grounded и смещённых шарниров в `buildRustSceneSyncPlan` (`src/cad/rust_scene_sync.ts`)
- **Дата**: 29.11.2026
- **Статус**: ✅ DONE

---

## 1. Описание проблемы

Выявлено при аудите потребителей `KinematicJoint.anchorB` в `P5-T36`:
1. В `buildRustSceneSyncPlan` (`src/cad/rust_scene_sync.ts`, в `TASKS.md` ранее упоминалась под устаревшим именем `buildRustSceneSyncBatch`) при формировании вызова `create_joint` для Rust-сервера в оба поля `anchor_a` и `anchor_b` записывалось одно и то же значение `anchorWorld = isGrounded ? targetPos : joint.anchor`.
2. На стороне Rust `FeatureOp::Transform` (`crates/mcp-cad-core/src/dag.rs:1128-1130`) запекает `scale -> rotate_rpy_deg -> translation` непосредственно в вершины сетки, тогда как `RigidBody::from_part` оставляет `rb.position = [0, 0, 0]` и единичную ориентацию — поэтому Rust `create_joint` ожидает `anchor_a` и `anchor_b` в **запечённых мировых координатах**.
3. Из-за прежней формулы:
   - для не-grounded шарниров (`partA !== 'ground' && partB !== 'ground'`) полностью терялось поле `joint.anchorB` и игнорировались запечённые трансформации `scale` / `rotation` / `syncedPositions` обоих звеньев;
   - для grounded-шарниров со смещённой от центра детали осью (`joint.anchor != [0, 0, 0]`, например `press_slider` или кривошип) мировое положение детали `targetPos` затирало реальную координату шарнира;
   - для grounded-шарниров с явно заданными `anchor` и `anchorB` (включая привязку к статическому стенду) терялась трансформация локального якоря активной детали и сдвиг зазора `syncedPositions`.

---

## 2. Выполненные изменения

### `src/cad/rust_scene_sync.ts`
- Добавлены чистые вспомогательные функции преобразования координат в паритете с Rust `FeatureOp::Transform` (`dag.rs:1128-1130`, `topology.rs:822`) и TS `eulerToMat3` (`kinematics.ts:404-414`):
  - `cleanZero` — устранение отрицательного нуля `-0`;
  - `isFiniteVec3` — проверка конечности 3-вектора;
  - `isGroundToken` — регистронезависимая проверка `"ground"` / `"world"` (использована и в `resolveJointPart`);
  - `rotateVec3RpyRad` — поворот по углам Эйлера `R = R_z(rz) * R_y(ry) * R_x(rx)`;
  - `transformPartLocalPointToWorld(part, syncedPos, localPoint)` — последовательное применение `scale -> rotate_rpy -> translation(syncedPos)` (с быстрым путём для нулевого локального якоря);
  - `shiftWorldAnchorWithPart(anchorWorld, origPartPos, syncedPartPos)` — перенос мирового якоря на величину воздушного сдвига `syncedPartPos - origPartPos` без накопления 1-ULP погрешности при совпадении `anchorWorld` с `origPartPos` или при отсутствии сдвига.
- В цикле синхронизации шарниров (`src/cad/rust_scene_sync.ts:729-839`) реализован корректный расчёт `anchorAWorld` и `anchorBWorld` для всех режимов:
  1. **Две активные детали (`partAObj && partBObj`)**: `anchorAWorld = transformPartLocalPointToWorld(partAObj, posA, localAnchorA)`, `anchorBWorld = transformPartLocalPointToWorld(partBObj, posB, localAnchorB)` (при опущенном `joint.anchorB` используется локальный `[0, 0, 0]` детали `partB`).
  2. **Grounded `partA -> 'ground'`, активная `partB`**:
     - при обоих нулевых якорях (`anchor == [0,0,0]` и `!anchorB || anchorB == [0,0,0]`) сохранено центрированное поведение вала (`anchor_a = anchor_b = posB`);
     - при явном `joint.anchorB` локальный `localAnchorB` трансформируется в мировую СК `partB`, а `localAnchorA` трансформируется через статическую деталь `rawPartAObj` (если указан стенд) или берётся в мировой СК и сдвигается на дельту зазора `posB - partBObj.position`;
     - при опущенном `joint.anchorB` и ненулевом `joint.anchor` мировой шарнир `localAnchorA` сдвигается только на дельту зазора `shiftWorldAnchorWithPart(localAnchorA, partBObj.position, posB)`, сохраняя смещённые grounded-оси и точное совпадение `tLeft`/`tRight` в `makeDualGearClashScene`.
  3. **Симметричный обратный grounded (`partA` активна, `partB -> 'ground'`)**: аналогичная обработка центрированного вала, явного `anchorB` (включая статический стенд) и локального смещённого якоря `partA`.
- В авто-синтезируемых вращательных шарнирах шестерён (`auto_rev_*`, строки `928-929`) добавлено защитное клонирование `[cleanZero(...)]` для `anchor_a` и `anchor_b`.

### `src/cad/__tests__/rust_scene_sync.test.ts`
- Добавлен комплексный unit-тест `P5-T49: buildRustSceneSyncPlan computes world anchor_a and anchor_b from joint.anchor, joint.anchorB, and syncedPositions`, проверяющий 8 сценариев:
  1. Не-grounded шарнир между двумя активными деталями с различающимися `anchor` и `anchorB`, а также `scale` + `rotation` + `position`;
  2. Не-grounded шарнир с опущенным `anchorB` (локальный `[0, 0, 0]` → мировая позиция `partB`);
  3. Grounded-шарнир со смещённым мировым якорем (`anchor != [0, 0, 0]`, без затирания значением `targetPos`);
  4. Grounded-шарнир с явно заданными `anchor` и `anchorB` (призматический сдвиг и шарнир с `anchor = [0, 0, 0]` + ненулевым `anchorB`);
  5. Grounded-шарнир на статическом стенде с явными `anchor` и `anchorB`;
  6. Обратный grounded-шарнир (`partB: 'GROUND'` и `'ground'`) с явным `anchorB` и смещённым `anchor`;
  7. Центрированные grounded-валы с `anchor = [0, 0, 0]` (`partA: 'ground'` и `partB: 'WORLD'`);
  8. Сцена `counter_clash` с устранением воздушного зазора шестерён (`syncedPositions`): корректный сдвиг `anchor_a`/`anchor_b` для межшестерённого не-grounded шарнира и центрированного grounded-вала.

---

## 3. Верификация

1. **Целевой сьют `rust_scene_sync`**:
   - `npx --yes tsx --test src/cad/__tests__/rust_scene_sync.test.ts`: **10/10 PASS** (`0 failed`).
2. **Полный прогон всех 12 TypeScript-сьютов**:
   - `npx --yes tsx --test src/cad/cad_engine.test.ts src/cad/__tests__/*.test.ts src/server/__tests__/*.test.ts`: **139/139 PASS** (`0 failed`).
3. **Проверка типов и сборка веб-приложения**:
   - `npm run lint` (`tsc --noEmit`) & `npm run build` (`vite build`): **PASS** (`0` ошибок).

---

## 4. Обнаруженные сопутствующие задачи (добавлены в `TASKS.md`)

1. **`P5-T78 [S]`**: Неповёрнутые локальные оси шарниров (`joint.axis`, `joint.axisB`) в `buildRustSceneSyncPlan` (`src/cad/rust_scene_sync.ts:839-849`): при ненулевом `part.rotation` операция `transform_part` запекает поворот в вершины меша Rust (оставляя `RigidBody.orientation = identity`), однако `create_joint` передаёт сырые локальные векторы `axis` / `axis_a` / `axis_b` без поворота матрицей `rotateVec3RpyRad(part.rotation)` в мировую СК.
2. **`P5-T79 [S]`**: Безусловная принудительная перезапись моторов на пассивных и межзвенных шарнирах в `buildRustSceneSyncPlan` (`src/cad/rust_scene_sync.ts:866-909`): при `scenarioMode !== 'impact_crush'` любой `revolute`/`prismatic`-шарнир, у которого `targetPartId` совпадает с `activePartIds[0]` или `activePartIds[1]` — включая пассивные (`motorEnabled: false`) межзвенные шарниры между двумя подвижными телами или вторичные шарниры той же детали — принудительно получает `shouldDrive = true` и перезаписывает скорость/момент параметрами `motorRpmLeft` / `motorRpmRight` / тормозным моментом `torque_overload`.
