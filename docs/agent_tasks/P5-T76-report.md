# Отчёт о выполнении задачи P5-T76: Строгая валидация типов элементов `limits`, строкового `length_unit` и ненулевой оси `axis` для `revolute`/`prismatic` в TS `create_joint` (`src/cad/mcp_dispatcher.ts`)

**Статус:** ✅ ВЫПОЛНЕНО  
**Дата:** 06.12.2026  
**Компоненты:** `src/cad/mcp_dispatcher.ts`, `src/cad/cad_engine.test.ts`

---

## 1. Контекст и постановка проблемы

При аудите обработчика `case 'create_joint'` в `src/cad/mcp_dispatcher.ts` в ходе `P5-T48` были выявлены три расхождения с контрактом Rust (`crates/mcp-cad-server/src/tools/physics.rs` и `crates/mcp-cad-physics/src/joint.rs`):
1. При разборе `limits` использовалось приведение `Number(params.limits[0])` / `Number(params.limits[1])`, из-за чего нечисловые значения (`null`, `""`, `"90"`, `false`, `true`, `[]`) молча преобразовывались в числа вместо отклонения по `typeof === 'number'`.
2. Разбор `length_unit` выполнял `String(params.length_unit ?? 'mm').toLowerCase()`, что пропускало нестроковые значения вроде `['mm']` или `['m']` без проверки `typeof === 'string'`.
3. Для `revolute` и `prismatic` не проверялась ненулевая норма вектора оси `axis` (`Math.hypot(...) >= 1e-7`), позволяя создать шарнир с `axis: [0, 0, 0]`, тогда как `gear` и Rust `CadJointType::build_generic_joint` отклоняют нулевую ось.

---

## 2. Выполненные изменения

1. **Строгая валидация в `case 'create_joint'` (`src/cad/mcp_dispatcher.ts`)**:
   - Для ненулевого (`!== undefined && !== null`) параметра `params.length_unit` добавлена проверка `typeof params.length_unit === 'string'` перед нормализацией в `'mm' | 'm'`; нестроковые значения (`['mm']`, `123`, `boolean`, `{}`) и неподдерживаемые строки отклоняются ошибкой с указанием `length_unit`, а `undefined` / `null` по-прежнему используют `'mm'`.
   - В разборе `params.limits` приведение `Number(...)` заменено на строгую проверку `typeof l0 === 'number' && Number.isFinite(l0)` и `typeof l1 === 'number' && Number.isFinite(l1)` с отдельными сообщениями для `limits[0]` и `limits[1]` в паритете с Rust `physics.rs`, сохраняя проверку `l0 <= l1`.
   - Для `revolute` и `prismatic` добавлена проверка `Math.hypot(baseAxis[0], baseAxis[1], baseAxis[2])`: при `!Number.isFinite(axisNorm) || axisNorm < 1e-7` выбрасывается ошибка `create_joint ${jointType} 'axis' cannot be a zero vector` (сохраняя фолбэк `axis` при `gear` с явными валидными `axis_a`/`axis_b`).
2. **Автотесты (`src/cad/cad_engine.test.ts`)**:
   - Добавлен тест `verifies P5-T76: create_joint strictly validates limits element types, string length_unit, and non-zero axis for revolute/prismatic in parity with Rust physics.rs`, проверяющий:
     - отклонение нечисловых (`null`, строки, `boolean`, массивы, объекты), `NaN`/`Infinity`, перевёрнутых (`[90, -90]`) и неверных по длине `limits` для `revolute` и `prismatic`, а также приём `null` и `[c, c]`;
     - отклонение нестроковых (`['mm']`, `['m']`, `123`, `true`, `false`, `{}`) и некорректных строковых `length_unit`, а также приём `null` и `'M'`;
     - отклонение `[0, 0, 0]`, `[-0, 0, 0]`, `[1e-8, 0, 0]`, `[1e-8, -1e-8, 1e-8]` для `revolute` и `prismatic`, приём `[1e-6, 0, 0]` и сохранение поведения `gear` с явными `axis_a`/`axis_b`.

---

## 3. Выявленные сопутствующие проблемы (заведены в `TASKS.md`)

- **`P5-T115 [S]`**: В Rust `EngineState::resolve_length_unit` (`crates/mcp-cad-server/src/state.rs:292-298`) используется `.and_then(|v| v.as_str())`, из-за чего ненулевые нестроковые значения `length_unit` (`["mm"]`, `123`, `true`, `{}`) молча игнорируются и приводят к откату на `self.length_unit` вместо `INVALID_ARGUMENT`. В `src/cad/mcp_dispatcher.ts` аналогичный паттерн `String(params.length_unit)` остаётся в прочих обработчиках вне `create_joint` (`list_parts`, `get_feature_tree`, `boolean_*`, `validate_mesh`, `analyze_mechanism`, `check_interference`, `sweep_joint`, `optimize_feature_tree`, `get_simulation_metrics_json`).

---

## 4. Верификация

- `npx --yes tsx --test --test-name-pattern="verifies P5-T30|verifies P5-T44|verifies P5-T48|verifies P5-T76" src/cad/cad_engine.test.ts`: **4/4 PASS** (`0 failed`).
- `npm test`: **176/180 PASS** (сохраняются только 4 предсуществующих падения счётчиков инструментов/воркбенчей в `src/cad/cad_engine.test.ts:509,537,1102,3218` — `P5-T105`; новых падений `0`).
- `npm run lint` (`tsc --noEmit`): **0** ошибок в изменённых файлах (сохраняются только 2 предсуществующие ошибки в `src/cad/__tests__/rust_scene_sync.test.ts:1239,1302`, заведённые как `P5-T106`).
- `npm run build` (`vite build`): **PASS** (`0` ошибок).
