# Отчёт о выполнении задачи P5-T120: Защита от потери `boolean_*` и `sculpt_stroke` на запечённых Live-Sync деталях с параметрическим корнем

**Статус:** ✅ ВЫПОЛНЕНО  
**Дата:** 07.12.2026  
**Компоненты:** `src/cad/primitives.ts`, `src/cad/live_sync_adapter.ts`, `src/cad/cad_engine.test.ts`, `src/cad/__tests__/live_sync_adapter.test.ts`, `crates/mcp-cad-server/src/live_sync.rs`

---

## 1. Контекст и постановка проблемы

Компактная сериализация `LiveDagNode` в [`crates/mcp-cad-server/src/live_sync.rs`](../../crates/mcp-cad-server/src/live_sync.rs) намеренно опускает тяжёлые бинарные буферы и массивы точек: для `boolean_difference` / `boolean_union` / `boolean_intersection` передаётся только `tool_triangles` (без `tool_mesh`), а для `sculpt_stroke` — только `points_count` (без `points`).  
При этом в Web Studio:
1. В [`src/cad/primitives.ts`](../../src/cad/primitives.ts) ранняя защита `evaluateFeatureTree` для `isBakedLiveSyncMesh` проверяла только корневой `stl_import`. Если Live-Sync деталь имела параметрический корень (`box`, `cylinder`, `sculpt_clay_sphere`, `sculpt_bust_blank`) с последующим `boolean_*` или `sculpt_stroke`, то при смене материала или качества `evaluateFeatureTree` перестраивала только базовый примитив и молча пропускала узлы без `tool_mesh`/`points`, теряя вырезанную/объединённую геометрию или скульптурные мазки.
2. В [`src/cad/live_sync_adapter.ts`](../../src/cad/live_sync_adapter.ts) множество `VALID_DAG_NODE_TYPES` не включало типы `sculpt_clay_sphere`, `sculpt_bust_blank`, `subdivide_mesh` и `sculpt_stroke`, из-за чего `mapRustDagNodesToWebStudio` ошибочно подменяла их на `stl_import`.

---

## 2. Выполненные изменения

1. **Сохранение скульптурных типов DAG в [`src/cad/live_sync_adapter.ts`](../../src/cad/live_sync_adapter.ts)**:
   - В `VALID_DAG_NODE_TYPES` добавлены `'sculpt_clay_sphere'`, `'sculpt_bust_blank'`, `'subdivide_mesh'` и `'sculpt_stroke'` в соответствии с `DagNodeType` (`src/types/cad.ts`) и `serialize_live_dag_node` (`crates/mcp-cad-server/src/live_sync.rs`).
2. **Защита запечённых Live-Sync деталей в [`src/cad/primitives.ts`](../../src/cad/primitives.ts)**:
   - В `evaluateFeatureTree` добавлен helper `hasValidSculptPoints` и общая проверка для `existingMesh?.isBakedLiveSyncMesh === true`: если среди активных (`enabled`) узлов DAG присутствует `stl_import` без `params.mesh`, `boolean_*` без `params.tool_mesh` или `sculpt_stroke` без непустого `params.points` (с корректными 3D-координатами `position`), функция возвращает `rescaleMeshForDensity(existingMesh, density)` вместо пересборки неполного DAG.
   - Отключение неполного узла (`enabled: false`) или отсутствие флага `isBakedLiveSyncMesh` по-прежнему позволяет пересобрать параметрический DAG стандартным образом.
3. **Автотесты и документация**:
   - В [`src/cad/__tests__/live_sync_adapter.test.ts`](../../src/cad/__tests__/live_sync_adapter.test.ts) добавлен тест `verifies P5-T120: mapRustDagNodesToWebStudio preserves sculpt_clay_sphere, sculpt_bust_blank, subdivide_mesh, and sculpt_stroke`.
   - В [`src/cad/cad_engine.test.ts`](../../src/cad/cad_engine.test.ts) добавлен регрессионный тест `verifies P5-T120: evaluateFeatureTree preserves baked Live-Sync geometry for parametric roots with boolean_* (no tool_mesh) or sculpt_stroke (no points)` (покрывает `box` + `boolean_difference`, `cylinder` + `boolean_union`/`boolean_intersection`, `sculpt_clay_sphere`/`sculpt_bust_blank` + `sculpt_stroke` с отсутствующим и пустым `points`, смену материала и качества, отключение узла и не-Live-Sync меш).
   - В [`crates/mcp-cad-server/src/live_sync.rs`](../../crates/mcp-cad-server/src/live_sync.rs) добавлен unit-тест `test_p5_t120_live_sync_compact_boolean_and_sculpt_dag`, проверяющий компактную сериализацию `boolean_difference` (`tool_triangles` без `tool_mesh`) и `sculpt_clay_sphere` + `subdivide_mesh` + `sculpt_stroke` (`points_count` без `points`).
   - Обновлены `TASKS.md`, `CHANGELOG.md`, `README.md` (`TS 221/221`) и `PROJECT_CONTEXT.md` (§7.3).

---

## 3. Новые проблемы

Новых проблем вне скоупа текущей задачи при выполнении `P5-T120` не обнаружено.

---

## 4. Верификация

- `cargo test -p mcp-cad-server --lib --no-fail-fast`: **105/105 PASS** (`0 failed`, включая `live_sync::tests::test_p5_t120_live_sync_compact_boolean_and_sculpt_dag`).
- `cargo test -p mcp-cad-server --test mcp_contract_tests --no-fail-fast`: **76/76 PASS** (`0 failed`).
- `cargo clippy --workspace --all-targets -- -D warnings`: **0** предупреждений и **0** ошибок во всём workspace.
- `npm run lint` (`tsc --noEmit`): **0** ошибок во всём проекте.
- `npm test` (все **17** TS-сьютов из `package.json`): **221/221 PASS** (`0 failed`, 100% PASS).
- `npm run build` (`vite build`): **PASS** (`0` ошибок).
