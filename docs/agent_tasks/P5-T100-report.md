# Отчёт о выполнении задачи P5-T100: Автоматическое булево объединение (`csgUnionMesh`) последовательных аддитивных примитивов (`node_idx >= 1`) в TS `evaluateFeatureTree`

**Статус:** ✅ ВЫПОЛНЕНО  
**Дата:** 06.12.2026  
**Компоненты:** `src/cad/primitives.ts`, `src/cad/cad_engine.test.ts`

---

## 1. Контекст и постановка проблемы

Согласно контракту `FeatureTree` в [`PROJECT_CONTEXT.md`](../../PROJECT_CONTEXT.md) (§4.2) и эталонной реализации на Rust (`crates/mcp-cad-core/src/dag.rs`), первый активный аддитивный узел (`node_idx == 0`) инициализирует сетку детали `currentMesh`, а каждый последующий аддитивный узел (`node_idx >= 1`: `box`, `cylinder`, `sphere`, `cone`, `polygon_prism`, `spur_gear`, `revolve`, `wheel_rim`, `helix`/`coil_spring`, `stl_import`, `sculpt_clay_sphere`, `sculpt_bust_blank`) в одном `FeatureTree` должен автоматически объединяться с текущей геометрией через `csg_union`.

В TypeScript-движке [`evaluateFeatureTree`](../../src/cad/primitives.ts) (`src/cad/primitives.ts`) каждая ветка аддитивного примитива напрямую перезаписывала `currentMesh = create*Mesh(...)` и `basePrimitiveNode = node`, полностью отбрасывая предыдущую геометрию детали при последовательных вызовах `add_feature_primitive` на одном `part_id`.

---

## 2. Выполненные изменения

1. **Единое накопление и автоматический `csgUnionMesh` в [`src/cad/primitives.ts`](../../src/cad/primitives.ts)**:
   - В цикле `evaluateFeatureTree` ветки аддитивных примитивов (`box`, `cylinder`, `sphere`, `cone`, `polygon_prism`, `spur_gear`, `revolve`, `wheel_rim`, `helix`/`coil_spring`, `stl_import`, `sculpt_clay_sphere`, `sculpt_bust_blank`) формируют локальную сетку `primMesh` вместо перезаписи `currentMesh`.
   - Для `stl_import` резервное обращение к `existingMesh` ограничено корневым случаем (`!currentMesh`), чтобы повторный узел `stl_import` без `params.mesh` не объединял предыдущий меш детали с самим собой.
   - Локальная трансформация узла (`params.position`, `params.rotation_deg`) применяется строго к новому `primMesh` до объединения с `currentMesh` (чтобы смещение/поворот второго примитива не сдвигали уже накопленную геометрию).
   - Если `currentMesh !== null`, перед объединением сбрасываются отложенные вырезы `pendingHoles` (с сохранением существующего исключения `basePrimitiveNode?.type !== 'revolve'`), выполняется `currentMesh = csgUnionMesh(currentMesh, primMesh, density)`, и `basePrimitiveNode` сбрасывается в `null` (чтобы последующий центрированный `cut_hole` не откатывал составную деталь к быстрому аналитическому `createRevolveMesh` / `createPolygonPrismMesh` одного из примитивов).
   - Для первого активного примитива (`currentMesh === null`) сохранено прежнее присвоение `currentMesh = primMesh` и `basePrimitiveNode = node`.
2. **Автотест в [`src/cad/cad_engine.test.ts`](../../src/cad/cad_engine.test.ts)**:
   - Добавлен тест `verifies P5-T100: evaluateFeatureTree and sequential add_feature_primitive calls automatically union additive primitives via csgUnionMesh`, проверяющий:
     1. последовательные вызовы `add_feature_primitive` (`box` + смещённый `cylinder`) на одном `part_id` (рост объёма, совпадение с аналитическим объёмом объединения и сохранение общих габаритов);
     2. локальные `position`/`rotation_deg` на `node_idx >= 1` (`box` + `sphere` + `cone`) без сдвига предыдущего тела;
     3. сброс отложенных `cut_hole` перед следующим аддитивным примитивом (`box + cut_hole + box`);
     4. сохранение составной геометрии при центрированном `cut_hole` после `box + cylinder` (без отката к однопримитивному кольцевому `revolve`);
     5. игнорирование отключённого (`enabled: false`) второго примитива.

---

## 3. Выявленные сопутствующие проблемы

Новых проблем вне скоупа `P5-T100` в ходе работы не выявлено.

---

## 4. Верификация

- `npx --yes tsx --test --test-name-pattern="verifies P5-T100|verifies P5-T99|verifies P5-T54|verifies P5-T53|verifies P5-T41" src/cad/cad_engine.test.ts`: **5/5 PASS** (`0 failed`).
- `npm test` (15 TS-сьютов из `package.json`): **188/192 PASS** (сохраняются только 4 предсуществующих падения счётчиков инструментов/воркбенчей в `src/cad/cad_engine.test.ts:515,543,1108,3224`, заведённые как `P5-T105`; новых падений `0`).
- `npm run lint` (`tsc --noEmit`): **0** ошибок в изменённом и новом коде (сохраняются только 2 предсуществующие ошибки в `src/cad/__tests__/rust_scene_sync.test.ts:1239,1302`, заведённые как `P5-T106`).
- `npm run build` (`vite build`): **PASS** (`0` ошибок).
