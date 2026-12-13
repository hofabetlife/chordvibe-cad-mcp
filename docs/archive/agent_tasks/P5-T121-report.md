# Отчёт о выполнении задачи P5-T121: Сброс `basePrimitiveNode = null` при ненулевых `position`/`rotation_deg` у корневого примитива в `evaluateFeatureTree`

**Статус:** ✅ ВЫПОЛНЕНО  
**Дата:** 07.12.2026  
**Компоненты:** `src/cad/primitives.ts`, `src/cad/cad_engine.test.ts`

---

## 1. Контекст и постановка проблемы

В `evaluateFeatureTree` ([`src/cad/primitives.ts`](../../src/cad/primitives.ts)) первый активный примитив (`currentMesh === null`) с ненулевыми `params.position` / `params.rotation_deg` запекался в мировую СК через `applyTransformToMesh(primMesh, pos, rot, [1, 1, 1], density)`, но затем всё равно сохранялся как `basePrimitiveNode = node`. Быстрые пути центрированного `cut_hole` (`createRevolveMesh` для `cylinder`, `createPolygonPrismMesh` для `polygon_prism`) и `cut_helical_groove` пересоздают деталь из `basePrimitiveNode.params` в `(0, 0, 0)`, поэтому смещение и поворот корневого примитива терялись. Например, `[cylinder(position=[0.1, 0, 0]), cut_hole(position=[0, 0, 0])]` давал цилиндр с габаритом по X `[-0.025, 0.025]` вместо `[0.075, 0.125]`.

---

## 2. Выполненные изменения

1. **[`src/cad/primitives.ts`](../../src/cad/primitives.ts)** — в блоке `if (primMesh)` функции `evaluateFeatureTree` введён флаг `hasLocalTransform`, который выставляется при фактическом применении ненулевой локальной трансформации `position`/`rotation_deg`. При инициализации `currentMesh = primMesh` теперь присваивается `basePrimitiveNode = hasLocalTransform ? null : node` (аналогично ветке `case 'transform'` из `P5-T101`). Нетрансформированные корни по-прежнему используют точные параметрические быстрые пути.
2. **[`src/cad/cad_engine.test.ts`](../../src/cad/cad_engine.test.ts)** — добавлен регрессионный тест `verifies P5-T121: root primitive with non-zero position/rotation_deg keeps its placement after a subsequent cut_hole`:
   - `[cylinder(position=[0.1,0,0]), cut_hole(origin)]` остаётся у `X = 0.1 м` (до исправления тест падал с габаритом `[-0.025, 0.025]`);
   - соосный `cut_hole(position=[0.1,0,0])` сверлит отверстие (`eulerGenus >= 1`) с сохранением габарита и центра масс;
   - `[polygon_prism(rotation_deg=[90,0,0]), cut_hole(origin)]` сохраняет повёрнутый габарит;
   - нетрансформированный `polygon_prism` по-прежнему растачивается через быстрый путь.
3. Обновлены `TASKS.md`, `CHANGELOG.md`, `README.md` (`TS 222/222`) и `PROJECT_CONTEXT.md` (§7.3).

---

## 3. Новые проблемы

- **`P5-T129`**: `applyHolesToMesh` не вычитает отверстие из исходной сетки, а перестраивает деталь в прямоугольную пластину по `boundingBox`. Для не-коробчатых баз, попадающих в общий путь `pendingHoles` (после `transform` по `P5-T101`, при смещённом корне по `P5-T121`, при нецентрированных отверстиях), цилиндр превращается в AABB-брусок (`[cylinder(r=25 мм, h=80 мм, position=[0.1,0,0]), cut_hole(position=[0.1,0,0], r=5 мм)]`: объём `≈1.94e-4 м³` вместо `≈1.51e-4 м³`). Кроме того, фильтр выхода отверстия за габарит по X (`maxX * 1.02` / `minX * 1.02`) некорректен для отрицательных координат. Исправление вне скоупа `P5-T121` (габарит и размещение детали теперь сохраняются, критерий приёмки выполнен).

---

## 4. Верификация

- `npx tsx --test --test-name-pattern="P5-T121|P5-T101" src/cad/cad_engine.test.ts`: **2/2 PASS** (без исправления `P5-T121` — **FAIL**).
- `npm test` (все **17** TS-сьютов из `package.json`): **222/222 PASS** (`0 failed`).
- `npm run lint` (`tsc --noEmit`): **0** ошибок.
- `npm run build` (`vite build`): **PASS**.
- Rust-код не менялся; Rust-тесты и `clippy` не перезапускались (статус по `P5-T120`).
