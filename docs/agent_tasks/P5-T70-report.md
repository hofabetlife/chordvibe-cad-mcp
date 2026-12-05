# Отчёт о выполнении задачи P5-T70: Учёт фактических осей `joint.axis` и `joint.axisB` зубчатых шарниров (`joint.type === 'gear'`) в `stepKinematicsAssembly` (`src/cad/kinematics.ts`)

**Статус:** ✅ ВЫПОЛНЕНО  
**Дата:** 06.12.2026  
**Компоненты:** `src/cad/kinematics.ts`, `src/cad/cad_engine.test.ts`

---

## 1. Контекст и постановка проблемы

При аудите `joint.type === 'gear'` в `P5-T44` было выявлено, что в `stepKinematicsAssembly` (`src/cad/kinematics.ts:149-166`) ветка зубчатой передачи жёстко читала и записывала только Z-компоненту вращения:
- `gearB.rotation[2] = -gearA.rotation[2] * ratio + meshPhaseOffset`
- `const wA = angularVelocities[gearA.id]?.[2] ?? 0;`
- `angularVelocities[gearB.id] = [0, 0, -wA * ratio];`

Из-за этого:
1. Зубчатые пары с осями вдоль `X`, `Y` или отрицательных направлений (`[0, -1, 0]`, `[0, 0, -1]`) не передавали вращение и угловую скорость корректно.
2. Ортогональные конические передачи (`axis = [0, 0, 1]`, `axisB = [1, 0, 0]`) вращали ведомую шестерню вокруг `Z` вместо `X` и ошибочно добавляли фазовое смещение цилиндрической `spur_gear`-передачи `Math.PI / z2`.

---

## 2. Выполненные изменения

1. **Универсальная обработка осей `joint.axis` и `joint.axisB` в `src/cad/kinematics.ts`**:
   - В `normalizeOrDefault3` добавлена проверка конечности всех трёх компонент (`Number.isFinite`), защищающая от `NaN` при `Infinity`-координатах.
   - Добавлен helper `getPrincipalAxisInfo(u)`, определяющий доминирующую координатную ось (`index: 0 | 1 | 2`, `sign: 1 | -1`) для единичных и масштабированных координатных векторов.
   - В `stepKinematicsAssembly` (секция `2. Enforce exact gear mesh ratios: w_b · u_b = -ratio * (w_a · u_a)`):
     - Ведущая и ведомая оси определяются как `uA = normalizeOrDefault3(joint.axis ?? [0, 0, 1], [0, 0, 1])` и `uB = normalizeOrDefault3(joint.axisB ?? joint.axis ?? [0, 0, 1], uA)`.
     - Угол `thetaA` и проекция угловой скорости `wA` считываются вдоль `uA` с учётом знака (с сохранением непрерывного многооборотного угла для координатных осей и фолбэком на `mat3ToScaledAxisTS(eulerToMat3(...))` для произвольных не-координатных осей).
     - Фазовое смещение `meshPhaseOffset = Math.PI / z2` сохраняется для параллельных цилиндрических передач с активным узлом `spur_gear` (`Math.abs(dot3(uA, uB)) > 0.99 && Boolean(z1Node || z2Node)`), пропуская отключённые узлы (`d.enabled !== false`), и обнуляется для ортогональных/конических и не-эвольвентных передач.
     - Передаточное отношение `ratio` использует конечное значение `joint.gearRatio` (при наличии) или `z1 / z2`.
     - Вращение `gearB.rotation` и вектор `angularVelocities[gearB.id]` обновляются согласованно вокруг `uB` (`thetaB = -thetaA * ratio + meshPhaseOffset`, `wB = -wA * ratio`, без `-0`): для координатных осей обновляется только соответствующая компонента (сохраняя статический наклон ортогональных осей), а для произвольных 3D-осей вычисляются Эйлеровы углы `mat3ToEulerXYZ(axisAngleToMat3(uB, thetaB))` и вектор `uB * wB`.
2. **Модульный и сквозной тест в `src/cad/cad_engine.test.ts`**:
   - Добавлен тест `verifies P5-T70: stepKinematicsAssembly respects joint.axis and joint.axisB for gear joints across X/Y/Z and orthogonal bevel pairs`, проверяющий:
     - стандартные Z-осевые цилиндрические `spur_gear` (сохранение `Math.PI / 40` и `-ratio`, без регрессии);
     - параллельные Y-осевые `spur_gear` с авторасчётом `z1 / z2` и фазой `Math.PI / 32`;
     - ортогональную коническую передачу (`axis = [0, 0, 1]`, `axisB = [1, 0, 0]`) с сохранением статического поворота `rotation[1]` и без ложного сдвига `Math.PI / z2`;
     - противоположные знаки осей (`[0, -1, 0]` → `[0, -1, 0]` и `[0, -1, 0]` → `[0, 1, 0]`);
     - произвольную не-координатную ось `axisB = [0.6, 0.8, 0]` и отсутствие `-0` при остановке (`dt = 0`);
     - сквозной сценарий MCP `create_joint` (`axis_a = [0, 0, 1]`, `axis_b = [1, 0, 0]`, `teeth_a = 20`, `teeth_b = 40`) + `set_joint_motor` + `run_physics_simulation`.

---

## 3. Выявленные сопутствующие проблемы

Новых проблем вне скоупа задачи не выявлено.

---

## 4. Верификация

- `npx --yes tsx --test --test-name-pattern="verifies P5-T70|verifies P5-T44|verifies P5-T46|enforces exact Gear Mesh|constructs watertight Involute Spur Gear" src/cad/cad_engine.test.ts`: **5/5 PASS** (`0 failed`).
- `npm test`: **172/176 PASS** (сохраняются только 4 предсуществующих падения счётчиков в `src/cad/cad_engine.test.ts` из-за `P5-T105`; новых падений `0`).
- `npm run lint` (`tsc --noEmit`): **0** ошибок в изменённых файлах (сохраняются только 2 предсуществующие ошибки в `src/cad/__tests__/rust_scene_sync.test.ts:1239,1302`, заведённые как `P5-T106`).
- `npm run build` (`vite build`): **PASS** (`0` ошибок).
