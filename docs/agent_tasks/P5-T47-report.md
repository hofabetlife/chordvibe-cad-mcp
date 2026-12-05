# Отчёт о выполнении задачи P5-T47

- **Задача**: `P5-T47 [S]` — Устранение расхождения `detectPressAssembly` (`src/cad/press_simulation.ts:494-495`: зажим `clearanceToBase`) и теста `verifies P5-T35` (`src/cad/cad_engine.test.ts:3978-4044`)
- **Дата**: 28.11.2026
- **Статус**: ✅ DONE

> **Примечание о выборе задачи в среде выполнения:** задача `P5-T43` (первая строка активного бэклога) затрагивает Rust-крейт `mcp-cad-server` (`crates/mcp-cad-server/src/tools/{mod.rs, physics.rs}`, `mcp_contract_tests.rs`) и требует компиляции/проверки через `cargo test`, тогда как в данном веб-контейнере отсутствует Rust-тулчейн (`cargo`/`rustc`). `P5-T47` — первая открытая задача в `TASKS.md` (зависимость `P5-T35` выполнена), которую можно полностью реализовать и верифицировать тестами в текущем окружении.

---

## 1. Описание проблемы

1. В `detectPressAssembly` (`src/cad/press_simulation.ts:486-497`) к ограничению хода призматического шарнира `limitM = jointSpan` было добавлено физическое ограничение непроникновения ниже предельной высоты сжатия образца (`solidHeightM`): `clearanceToBase = Math.max(0.002, baseFaceS - pressMaxS - solidHeightM)` и `maxStrokeM = Math.min(limitM, clearanceToBase)`.
2. В тесте `verifies P5-T35` (`src/cad/cad_engine.test.ts:3978-4044`) образец `tallColumn` имел высоту `2.0 м` (`solidHeightM = 0.45 * 2.0 = 0.90 м`), поэтому физически допустимое сжатие до упора составляло `2.00 - 0.90 = 1.10 м < 1.25 м`, и проверка `maxStrokeM == 1.25 м` падала с `got 1.099999998509884`.
3. При физическом аудите `detectPressAssembly` (`src/cad/press_simulation.ts:486-497`) дополнительно выявлен скрытый дефект расчёта при наличии начального воздушного зазора `initialGapM > 0`: поле `maxStrokeM` используется в `bakePressDestructionCache` как **чистое сжатие образца** (а `initialGapM` прибавляется отдельно в `totalStrokeTarget = press.initialGapM + Math.min(maxAchievableCompressionM, maxNonPenetratingCompM)`), поэтому отсутствие вычитания `initialGapM` из `jointSpan` и `baseFaceS - pressMaxS - solidHeightM` приводило к двойному учёту воздушного зазора и проникновению пресса ниже `solidHeightM` на величину `initialGapM`. Также отсутствовала проверка `Number.isFinite` и длины кортежа `prismaticJoint.limits`.

---

## 2. Выполненные изменения

### `src/cad/press_simulation.ts`
- В `detectPressAssembly` (строки `485–505`):
  - Введена верхняя граница чистого сжатия образца `specimenCompLimitM = Math.max(0.002, freeLengthM - solidHeightM)`.
  - Добавлена валидация 2-элементного конечного кортежа `prismaticJoint.limits` (`prismaticJoint.limits.length === 2 && Number.isFinite(l0) && Number.isFinite(l1)`), защищающая `maxStrokeM` от `NaN`/`Infinity`.
  - При `jointSpan > 1e-4` вычитается начальный воздушный зазор `initialGapM` как из доступного хода шарнира (`availableJointCompM = Math.max(0, jointSpan - initialGapM)`), так и из зазора до опоры (`clearanceToBase = Math.max(0.002, Math.min(specimenCompLimitM, baseFaceS - pressMaxS - initialGapM - solidHeightM))`), после чего `maxStrokeM = Math.min(availableJointCompM, clearanceToBase)`.
  - При `initialGapM === 0` (например, в `buildClampedSpringPressAssembly`) формула сохраняет полную преемственность с существующей калибровкой пружинных сборок, а при `initialGapM > 0` гарантирует `pressFaceS + initialGapM + maxStrokeM <= baseFaceS - solidHeightM` и `initialGapM + maxStrokeM <= jointSpan`.

### `src/cad/cad_engine.test.ts`
- В тесте `verifies P5-T35` (строки `3978–4046`) согласована геометрия крупногабаритного пресса: высота образца `tallColumn` задана `3.0 м` (`solidHeightM = 1.35 м`, физический зазор `1.65 м >= 1.25 м`), опоры и ползун расположены на `z = ±1.55 м`, благодаря чему ход `limits: [0, -1.25]` (`1.25 м > 1.0 м`) проверяет отсутствие деления на `1000` без конфликта с ограничением `solidHeightM`.
- Добавлен выделенный unit-тест `verifies P5-T47: detectPressAssembly clamps maxStrokeM to physical solidHeightM clearance and accounts for initialGapM without double-counting`, проверяющий:
  1. физический зажим `maxStrokeM` до `1.10 м` на колонне высотой `2.0 м` (`solidHeightM = 0.90 м`) при ходе шарнира `1.25 м`;
  2. корректный учёт ненулевого воздушного зазора `initialGapM = 0.50 м` при свободном ходе шарнира `2.0 м` (`maxStrokeM = 1.10 м`, отсутствие проникновения за `baseFaceS - solidHeightM`);
  3. ограничение чистого сжатия до `0.70 м` при `initialGapM = 0.50 м` и ходе шарнира `1.20 м` (`0.50 + 0.70 = 1.20 м`);
  4. безопасный откат на `freeLengthM - solidHeightM` при нечисловых `limits: [0, NaN]`.

---

## 3. Верификация

1. **Целевые тесты `P5-T35` и `P5-T47` + сьют `press_simulation.test.ts`**:
   - `npx --yes tsx --test --test-name-pattern="P5-T35|P5-T47" src/cad/cad_engine.test.ts`: **2/2 PASS** (`0 failed`).
   - `npx --yes tsx --test src/cad/__tests__/press_simulation.test.ts`: **7/7 PASS** (`0 failed`).
2. **Полный прогон всех 12 TypeScript-сьютов**:
   - `npx --yes tsx --test src/cad/cad_engine.test.ts src/cad/__tests__/*.test.ts src/server/__tests__/*.test.ts`: **137/137 PASS** (`0 failed`, 100% зелёный статус).
3. **`npm run lint` (`tsc --noEmit`) & `npm run build` (`vite build`)**:
   - **PASS** (`0` ошибок).
4. **Примечание по окружению**: `cargo`/`rustc` в данном веб-контейнере отсутствуют (Rust-код в `P5-T47` не изменялся; чисто логическое изменение без UI-поверхности).

---

## 4. Обнаруженные сопутствующие задачи (добавлены в `TASKS.md`)

1. **`P5-T74 [S]`**: В `extractHelixParams` (`src/cad/press_simulation.ts:280`) и `buildHelixKinematicsData` (`src/cad/press_simulation.ts:865`) сохраняется остаточная эвристика масштабирования `const toMeters = (v: number) => (v > 0.5 ? v * 1e-3 : v);` (аналогичная устранённой в `P5-T35`), из-за которой крупная пружина с `height > 0.5 м` ошибочно делится на `1000`, а также в `bakePressDestructionCache` (`src/cad/press_simulation.ts:1901-1905`) `totalStrokeTarget` не ограничивается величиной `jointSpan` в редком случае `jointSpan < initialGapM` (ползун пролетает весь воздушный зазор поверх предела хода шарнира).
