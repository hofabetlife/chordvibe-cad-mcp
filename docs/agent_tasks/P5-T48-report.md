# Отчёт о выполнении задачи P5-T48

- **Задача**: `P5-T48 [S]` — Паритет валидации `joint_type`, регистронезависимых `ground`/`world`, запрета самосоединения `part_a == part_b` и дублирующего `joint_id` (`JOINT_ALREADY_EXISTS`) в TS `create_joint` (`src/cad/mcp_dispatcher.ts`)
- **Дата**: 28.11.2026
- **Статус**: ✅ DONE

---

## 1. Описание проблемы

Выявлено при аудите `case 'create_joint'` в `P5-T36` (`src/cad/mcp_dispatcher.ts`):
1. Параметр `joint_type` не нормализовался к нижнему регистру и не валидировался против 5 поддерживаемых типов (`revolute`, `prismatic`, `spherical`, `fixed`, `gear`), молча принимая неизвестные/пустые/нестроковые значения вместо отклонения в паритете с Rust `crates/mcp-cad-server/src/tools/physics.rs`.
2. Идентификатор `ground` проверялся регистрозависимо (`rawPartA === 'ground'`) и только для `part_a`, `part_b` не допускал `"ground"`/`"world"`, а самосоединение `part_a == part_b` (включая пары `"ground"`/`"world"` в любом регистре) не отклонялось.
3. Повторное создание шарнира с уже существующим `joint_id` молча перезаписывало старый шарнир (`state.joints.filter((j) => j.id !== jointId)`) вместо возврата ошибки дубликата `JOINT_ALREADY_EXISTS` (см. `crates/mcp-cad-physics/src/simulator.rs:625-627` и `docs/MCP_API_REFERENCE.md:703`), а автогенерация `joint_${state.joints.length + 1}` могла конфликтовать с ранее заданным пользовательским ID вида `joint_2`.

---

## 2. Выполненные изменения

### `src/cad/mcp_dispatcher.ts` (`case 'create_joint'`)
- Добавлена строгая валидация и нормализация `joint_type`:
  - отсутствие / `null` → `"Missing required argument 'joint_type'"`;
  - нестроковый тип → `"Argument 'joint_type' must be a string (supported: revolute, prismatic, spherical, fixed, gear)"`;
  - приведение `.toLowerCase()` и проверка по множеству `{'revolute', 'prismatic', 'spherical', 'fixed', 'gear'}` с ошибкой `"Unknown joint_type '...'. Supported: revolute, prismatic, spherical, fixed, gear"` при несовпадении (без молчаливого `.trim()` в паритете с Rust `physics.rs:252`).
- Добавлена валидация `part_a` и `part_b` с регистронезависимой поддержкой `"ground"`/`"world"` для **обеих** сторон:
  - отклоняются отсутствующие, `null`, пустые/пробельные и нестроковые `part_a` и `part_b` (с сохранением шортката Web Studio `part_b: 'active'` → `state.selectedPartId`);
  - `ground`/`world` в любом регистре нормализуются к `'world'` для `partA` и `partB`, проверка существования детали в `state.parts` пропускается для обоих при привязке к `'world'`;
  - самосоединение (`partA.toLowerCase() === partB.toLowerCase()` или обе стороны `ground`/`world`) отклоняется с `"Cannot create a joint connecting a part or ground to itself"`;
  - отображаемое имя шарнира по умолчанию использует не-ground деталь (`partB === 'world' ? partA : partB`).
- Добавлена проверка дублирования `joint_id` (и алиаса `id`, после `.trim()`):
  - при совпадении с уже существующим шарниром в `state.joints` выбрасывается ошибка `"JOINT_ALREADY_EXISTS: Joint '<id>' already exists"` без перезаписи существующего шарнира;
  - удалена молчаливая перезапись `state.joints.filter((j) => j.id !== jointId)` (используется добавление `[...state.joints, newJoint]`);
  - при автогенерации `joint_id` подбирается первый свободный индекс `joint_${nextIdx}`, исключая коллизии с пользовательскими ID.

### `src/cad/cad_engine.test.ts`
- Добавлен unit-тест `verifies P5-T48: create_joint normalizes/validates joint_type, handles case-insensitive ground/world on part_a and part_b, rejects self-joints and duplicate joint_id (JOINT_ALREADY_EXISTS)`, проверяющий:
  1. регистронезависимую нормализацию всех 5 типов (`REVOLUTE`, `Prismatic`, `SPHERICAL`, `Fixed`, `GeAr`);
  2. отклонение 12 некорректных вариантов `joint_type` (`undefined`, `null`, числа, булевы, массивы, пустые/пробельные строки, неизвестные типы);
  3. регистронезависимые `ground`/`world` на `part_a` и на `part_b` + сквозной вызов `analyze_mechanism` при `part_b: 'GROUND'` / `'World'`;
  4. отклонение всех комбинаций самосоединений (`arm_t48`/`arm_t48`, `arm_t48`/`ARM_T48`, `ground`/`ground`, `world`/`world`, `ground`/`world`, `GROUND`/`World` и др.), а также отсутствующих/пустых/нестроковых/несуществующих `part_a` и `part_b`;
  5. отклонение дублирующих `joint_id` (включая пробельное обрамление и алиас `id`) с `JOINT_ALREADY_EXISTS` и сохранностью исходного шарнира;
  6. бесколлизионную автогенерацию `joint_id` при наличии пользовательского `joint_2` (`joint_3`).

---

## 3. Верификация

1. **Целевые TypeScript-тесты (`create_joint`)**:
   - `npx --yes tsx --test --test-name-pattern="P5-T48|P5-T44|P5-T36|P5-T34|P5-T30|BUG-022" src/cad/cad_engine.test.ts`: **6/6 PASS** (`0 failed`).
2. **Полный прогон всех 12 TypeScript-сьютов**:
   - `npx --yes tsx --test src/cad/cad_engine.test.ts src/cad/__tests__/*.test.ts src/server/__tests__/*.test.ts`: **138/138 PASS** (`0 failed`).
3. **Проверка типов и сборка веб-приложения**:
   - `npm run lint` (`tsc --noEmit`) & `npm run build` (`vite build`): **PASS** (`0` ошибок).

---

## 4. Обнаруженные сопутствующие задачи (добавлены в `TASKS.md`)

1. **`P5-T76 [S]`**: В TS `create_joint` (`src/cad/mcp_dispatcher.ts:1545-1660`):
   - парсинг `limits` использует `Number(params.limits[0])` / `Number(params.limits[1])`, что молча приводит `null`/`""`/`false`/`true`/строки к числам вместо строгой проверки `typeof === 'number'` в паритете с Rust `physics.rs:218-223`;
   - `length_unit` приводится через `String(params.length_unit ?? 'mm')`, что пропускает нестроковые значения вроде `['mm']`;
   - для `revolute` и `prismatic` не проверяется ненулевая длина направляющего вектора оси `axis` (`Math.hypot(...) >= 1e-7`, в отличие от ветки `gear` и Rust `CadJointType::build_generic_joint`).
2. **`P5-T77 [S]`**: В UI-форме создания шарнира `handleCreateJointSubmit` (`src/components/CadLeftSidebar.tsx:117-142, 740-769`):
   - форма позволяет выбрать одну и ту же деталь в качестве `Звено A` (`newJointPartA`) и `Звено B` (`newJointPartB`), создавая невалидное самосоединение `partA === partB`;
   - генератор ID `joint_${Date.now().toString().slice(-4)}` подвержен коллизиям при быстром добавлении нескольких шарниров.
