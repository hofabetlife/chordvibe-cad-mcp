# Отчёт о выполнении задачи P5-T45

- **Задача**: `P5-T45 [S]` — Передача `limits_unit: 'rad'` для вращательных шарниров (`joint.type === 'revolute'`) при синхронизации `joint.limits` в `buildRustSceneSyncPlan` (`src/cad/rust_scene_sync.ts:678-680`)
- **Дата**: 28.11.2026
- **Статус**: ✅ DONE

> **Примечание о выборе задачи в среде выполнения:** задача `P5-T43` (первая строка активного бэклога) затрагивает Rust-крейт `mcp-cad-server` (`crates/mcp-cad-server/src/tools/{mod.rs, physics.rs}`, `mcp_contract_tests.rs`) и требует компиляции/проверки через `cargo test`, тогда как в данном веб-контейнере отсутствует Rust-тулчейн (`cargo`/`rustc`). `P5-T45` — первая открытая задача в `TASKS.md` (зависимость `P5-T35` выполнена), которую можно полностью реализовать и верифицировать тестами в текущем окружении.

---

## 1. Описание проблемы

Выявлено при аудите всех обращений к `joint.limits` в `P5-T35`:
- В `buildRustSceneSyncPlan` (`src/cad/rust_scene_sync.ts:678-680`, в тексте задачи упомянута как `buildRustSceneSyncBatch`) при формировании пакетного вызова `create_joint` для синхронизации сцены Web Studio с нативным Rust-бэкендом передавалось `createArgs.limits = joint.limits` вместе с `length_unit: 'm'`, но для вращательных шарниров (`joint.type === 'revolute'`) не передавалось поле `limits_unit: 'rad'`.
- Поскольку внутреннее поле `KinematicJoint.limits` для вращательных шарниров хранится в радианах СИ, а Rust-обработчик `crates/mcp-cad-server/src/tools/physics.rs:232, 240-244` по умолчанию трактует `limits` в градусах (`limits_unit = "deg"`) и вызывает `.to_radians()`, угловые пределы вращательного шарнира при синхронизации повторно переводились из градусов в радианы и сжимались в $180/\pi \approx 57.3$ раза.

---

## 2. Выполненные изменения

### `src/cad/rust_scene_sync.ts`
- В `buildRustSceneSyncPlan` (строки `678-688`) при наличии валидного конечного 2-элементного кортежа `joint.limits` (`Number.isFinite(joint.limits[0]) && Number.isFinite(joint.limits[1])`):
  - `createArgs.limits` записывается как защитная копия `[...joint.limits]` (исключая разделяемую ссылку и сериализацию `NaN`/`Infinity` в `null` при JSON-RPC).
  - Для вращательных шарниров (`joint.type === 'revolute'`) дополнительно устанавливается `createArgs.limits_unit = 'rad'`.
  - Для призматических шарниров (`joint.type === 'prismatic'`) `limits_unit` не выставляется — линейные пределы в метрах масштабируются по `length_unit: 'm'`.

### Тесты
- [`src/cad/__tests__/rust_scene_sync.test.ts`](../../src/cad/__tests__/rust_scene_sync.test.ts): добавлен тест `P5-T45: buildRustSceneSyncPlan forwards limits_unit="rad" for revolute joints with limits and omits it for prismatic/unlimited joints`, проверяющий:
  1. передачу `limits_unit: 'rad'`, точное сохранение пределов `[-Math.PI / 2, Math.PI / 3]` в радианах и защитное копирование массива `limits` для вращательного шарнира с `limits`;
  2. отсутствие полей `limits` и `limits_unit` для вращательного шарнира без `limits`;
  3. передачу линейных пределов `[-0.05, 0.12]` в метрах (`length_unit: 'm'`) без `limits_unit` для призматического шарнира;
  4. отбрасывание невалидных нечисловых (`NaN`) пределов без генерации `limits` / `limits_unit`.

---

## 3. Верификация

1. **Целевой сьют `src/cad/__tests__/rust_scene_sync.test.ts`**:
   - `npx --yes tsx --test src/cad/__tests__/rust_scene_sync.test.ts`: **9/9 PASS** (`0 failed`).
2. **Полный прогон всех 12 TypeScript-сьютов**:
   - **134/135 PASS** (`1` предсуществующее падение `verifies P5-T35` в `src/cad/cad_engine.test.ts`, уже заведённое как `P5-T47`).
3. **`npm run lint` (`tsc --noEmit`) & `npm run build` (`vite build`)**:
   - **PASS** (`0` ошибок).
4. **Примечание по окружению**: `cargo`/`rustc` в данном веб-контейнере отсутствуют (Rust-код в `P5-T45` не изменялся; чисто логическое изменение без UI-поверхности).

---

## 4. Обнаруженные сопутствующие задачи (добавлены в `TASKS.md`)

1. **`P5-T71 [S]`**: В `buildRustSceneSyncPlan` (`src/cad/rust_scene_sync.ts:457-470, 560-588`) операции булевых узлов (`boolean_union`, `boolean_difference`, `boolean_intersection`) генерируются внутри последовательного цикла по `activeParts` до создания и `transform_part` последующих деталей, а также могут ссылаться на скрытые/удалённые/статические `tool_part_id`, отсутствующие в `syncedPartIds`, что приводит к отказу `PART_NOT_FOUND` в `syncSceneToRustServer` (`src/cad/native_bridge.ts:672-676`).
2. **`P5-T72 [S]`**: В `package.json:12` скрипт `"test"` (используемый в `.github/workflows/ci.yml:122`) включает только 10 из 12 TypeScript-сьютов — пропущены `src/cad/__tests__/coupled_sim_stream.test.ts` и `src/cad/__tests__/press_simulation.test.ts`.
