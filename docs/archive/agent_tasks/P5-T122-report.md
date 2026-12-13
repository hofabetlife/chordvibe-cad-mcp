# Отчёт о выполнении задачи P5-T122: Защита от безусловной перезаписи `currentMesh` в `case 'cut_helical_groove'` (`profile_type === 'circular'`) при `basePrimitiveNode === null`

**Статус:** ✅ ВЫПОЛНЕНО  
**Дата:** 07.12.2026  
**Компоненты:** `src/cad/primitives.ts`, `src/cad/cad_engine.test.ts`

---

## 1. Контекст и постановка проблемы

В `evaluateFeatureTree` ([`src/cad/primitives.ts`](../../src/cad/primitives.ts)) ветка `case 'cut_helical_groove'` использовала условие `basePrimitiveNode?.type === 'cylinder' || profileType === 'circular'`. Поскольку `profile_type` по умолчанию равен `'circular'`, быстрый путь `createHelicalDrillMesh(...)` срабатывал и при `basePrimitiveNode === null` (после `transform`, `boolean_*`, `csgUnionMesh`, сдвинутого корня по `P5-T121`), и при любом другом корне (`box`, `sphere`, `stl_import`). `currentMesh` целиком заменялся новым сверлом в `(0, 0, 0)`: например, `[cylinder, transform(+X 100 мм), cut_helical_groove]` давал деталь с центром масс в `X ≈ 0` вместо `X = 0.1 м`.

---

## 2. Выполненные изменения

1. **[`src/cad/primitives.ts`](../../src/cad/primitives.ts)** — быстрый путь круговой канавки ограничен условием `basePrimitiveNode?.type === 'cylinder' || (profileType === 'circular' && currentMesh === null && pendingHoles.length === 0)`: сверло пересоздаётся только поверх нетрансформированного корня `cylinder` (пресет `twist_drill`) или на пустой детали (самостоятельная канавка). Трансформированная, составная (CSG) и не-цилиндрическая геометрия сохраняется без изменений (как и прежде для некруговых профилей).
2. **[`src/cad/cad_engine.test.ts`](../../src/cad/cad_engine.test.ts)** — добавлен регрессионный тест `verifies P5-T122: circular cut_helical_groove does not overwrite transformed, CSG or non-cylinder geometry with a drill at the origin`:
   - `[cylinder, transform(+X 100 мм), cut_helical_groove]` сохраняет центр масс у `X = 0.1 м` и габарит (до исправления тест падал с `CoM X ≈ 5e-20`);
   - составная деталь `[box, cylinder(position=[0.05,0,0])]` (`csgUnionMesh`) сохраняет габарит и объём;
   - нетрансформированный корень `box` не заменяется сверлом;
   - нетрансформированный корень `cylinder` и пустая деталь по-прежнему дают сверло с канавками в начале координат.
3. Обновлены `TASKS.md`, `CHANGELOG.md`, `README.md` (`TS 223/223`) и `PROJECT_CONTEXT.md` (§7.3).

---

## 3. Новые проблемы

- **`P5-T130`**: быстрые пути `cut_helical_groove` и `cut_hole` для корневого `polygon_prism` пересоздают призму только по `outer_radius`/`chamfer_radius` (в `cut_helical_groove`) и без `width_across_flats` (в `cut_hole`), игнорируя алиасы, которыми создаётся сам узел `polygon_prism` (`radius`, `r`, `outerRadius`, `width_across_flats`, `chamfer`, `chamferRadius`), а быстрый путь `cut_helical_groove` для `polygon_prism` не проверяет `pendingHoles` и теряет ранее накопленные нецентрированные отверстия. Исправление вне скоупа `P5-T122`.

---

## 4. Верификация

- `npx tsx --test --test-name-pattern="P5-T122" src/cad/cad_engine.test.ts`: **1/1 PASS** (без исправления — **FAIL**).
- `npm test` (все **17** TS-сьютов из `package.json`): **223/223 PASS** (`0 failed`).
- `npm run lint` (`tsc --noEmit`): **0** ошибок.
- `npm run build` (`vite build`): **PASS**.
- Rust-код не менялся; Rust-тесты и `clippy` не перезапускались (статус по `P5-T120`).
