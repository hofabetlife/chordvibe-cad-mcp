# Отчёт о выполнении задачи P5-T113: Оценка `equivalenceVerified` по сохранению `isWatertight` относительно `meshBefore` в `optimizeCadFeatureTree` (`src/cad/query_optimizer.ts`)

**Статус:** ✅ ВЫПОЛНЕНО  
**Дата:** 06.12.2026  
**Компоненты:** `src/cad/query_optimizer.ts`, `src/cad/cad_engine.test.ts`

---

## 1. Контекст и постановка проблемы

При работе над [`P5-T67`](P5-T67-report.md) было выявлено, что в `optimizeCadFeatureTree` ([`src/cad/query_optimizer.ts`](../../src/cad/query_optimizer.ts)) флаг `equivalenceVerified` требовал безусловного выполнения `meshAfter.isWatertight === true`, даже когда исходный меш до оптимизации уже имел `meshBefore.isWatertight === false` (например, после TS BSP CSG `boolean_difference` / `boolean_union` из-за T-junctions в `csg_bsp.ts`). В результате геометрически тождественная оптимизация (с нулевой погрешностью объёма и сохранением рода Эйлера, например `R1_TRANSFORM_FUSION` поверх `boolean_difference`) ошибочно помечалась как `equivalenceVerified: false`.

---

## 2. Выполненные изменения

1. **Оценка сохранения герметичности относительно `meshBefore` ([`src/cad/query_optimizer.ts`](../../src/cad/query_optimizer.ts))**:
   - Выделен и экспортирован helper `isEquivalenceVerified(meshBefore, meshAfter, volumeDeltaPct)`, который проверяет:
     - `(!meshBefore.isWatertight || meshAfter.isWatertight)` — отсутствие деградации герметичности относительно `meshBefore` (при `meshBefore.isWatertight === true` по-прежнему требуется `meshAfter.isWatertight === true`, а для исходно негерметичных BSP-мешей эквивалентный план допускается при сохранении/улучшении герметичности);
     - `meshAfter.eulerGenus === meshBefore.eulerGenus`;
     - `volumeDeltaPct < 2.0`.
   - `optimizeCadFeatureTree` переведена на вызов `isEquivalenceVerified(meshBefore, meshAfter, volumeDeltaPct)`.

2. **Автотесты ([`src/cad/cad_engine.test.ts`](../../src/cad/cad_engine.test.ts))**:
   - В тесте `verifies P5-T67` добавлена проверка `assert.equal(boolReport.invariantCheck.equivalenceVerified, true)` для `boolean_difference` + `transform`.
   - Добавлен целевой тест `verifies P5-T113: optimizeCadFeatureTree evaluates equivalenceVerified by preserving watertightness relative to meshBefore`, проверяющий:
     - все ветки матрицы `isEquivalenceVerified` (`true -> true`, регрессию `true -> false` → `false`, сохранение `false -> false` → `true`, улучшение `false -> true` → `true`, расхождение рода Эйлера и `volumeDeltaPct >= 2.0`);
     - сквозной прогон `optimizeCadFeatureTree` на `box` + `boolean_difference` + обратных `transform` (`R1_TRANSFORM_FUSION`): `watertightBefore === false`, `watertightAfter === false`, `volumeDeltaPct === 0`, `genusAfter === genusBefore`, `equivalenceVerified === true`.

---

## 3. Верификация

Все проверки выполнены после финальных правок:
- `npx --yes tsx --test --test-name-pattern="verifies P5-T113|verifies P5-T67|verifies P5-T112|verifies P5-T52|verifies P5-T83" src/cad/cad_engine.test.ts`: **5/5 PASS** (`0 failed`).
- `npm test` (все 15 TS-сьютов в `package.json`): **197/197 PASS** (`0 failed`, 100% PASS).
- `npm run lint` (`tsc --noEmit`): **PASS** (`0` ошибок во всём проекте, exit code `0`).
- `npm run build` (`vite build`): **PASS** (`0` ошибок).
