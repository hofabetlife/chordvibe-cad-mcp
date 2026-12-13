# Отчёт о выполнении задачи P5-T99: Защита от двойной трансформации Live-Sync деталей с `dag = [stl_import, transform]` без `params.mesh`

**Статус:** ✅ ВЫПОЛНЕНО  
**Дата:** 06.12.2026  
**Компоненты:** `src/types/cad.ts`, `src/cad/live_sync_adapter.ts`, `src/hooks/useLiveSync.ts`, `src/cad/primitives.ts`, `src/cad/__tests__/live_sync_adapter.test.ts`, `src/cad/cad_engine.test.ts`

---

## 1. Контекст и постановка проблемы

При аудите Live Sync гидратации `stl_import` в `P5-T53` (до декомпозиции `P5-T97`, перенесшей обработчики `applyLiveSnapshot`, `handleAssignMaterial` и `handleChangeQuality` из `src/App.tsx` в хуки `src/hooks/useLiveSync.ts`, `src/hooks/useCadWorkspaceActions.ts` и `src/hooks/useScenePresets.ts`) было выявлено, что:
1. Rust Live Sync (`crates/mcp-cad-server/src/live_sync.rs`) для узлов `FeatureOp::ImportedMesh` сериализует компактный `LiveDagNode` с `op_type: "stl_import"` без бинарного буфера `params.mesh`, а маршрут `/api/live-sync/stl/<id>` отдаёт уже вычисленную финальную (трансформированную/обработанную) STL-сетку детали.
2. При последующем вызове смены материала (`handleAssignMaterial` в `src/hooks/useCadWorkspaceActions.ts`) или качества тесселяции (`handleChangeQuality` / `cycleQualityPreset` в `src/hooks/useScenePresets.ts`), а также в `define_material`/`tessellate_part` (`src/cad/mcp_dispatcher.ts`), функция `evaluateFeatureTree(p.dag, quality, mat.density, p.mesh)` не могла отличить уже запечённую Live-Sync сетку от необработанной базовой сетки `stl_import` и повторно применяла последующие узлы `transform` / `cut_hole` поверх уже трансформированной `p.mesh`.

---

## 2. Выполненные изменения

1. **Признак запечённой Live-Sync сетки `isBakedLiveSyncMesh` в [`src/types/cad.ts`](../../src/types/cad.ts) и [`src/cad/live_sync_adapter.ts`](../../src/cad/live_sync_adapter.ts)**:
   - В `MeshGeometryData` добавлено опциональное поле `isBakedLiveSyncMesh?: boolean`.
   - В `src/cad/live_sync_adapter.ts` добавлен чистый helper `markBakedLiveSyncMesh(mesh)`, не мутирующий исходный объект и идемпотентный при повторном вызове.
2. **Маркировка гидратированных Live-Sync STL мешей в [`src/hooks/useLiveSync.ts`](../../src/hooks/useLiveSync.ts)**:
   - В `applyLiveSnapshot` как при свежем разборе ответа `/api/live-sync/stl/<safeId>` (`parseStlBuffer`), так и при чтении из `liveStlCacheRef` сетка помечается через `markBakedLiveSyncMesh(...)`.
3. **Защита от повторного применения пост-STL узлов в `evaluateFeatureTree` ([`src/cad/primitives.ts`](../../src/cad/primitives.ts))**:
   - Для цепочек, начинающихся с `stl_import` без встроенного `params.mesh` (`normalizeCsgToolMesh(enabledNodes[0].params?.mesh) === null`), при наличии непустого `existingMesh` с `existingMesh.isBakedLiveSyncMesh === true` функция `evaluateFeatureTree` сразу возвращает `rescaleMeshForDensity(existingMesh, density)` (масштабируя `mass` и `inertiaTensor` и сохраняя `isBakedLiveSyncMesh: true`), не применяя повторно `transform`, `cut_hole`, `cut_helical_groove`, `boolean_*`, `subdivide_mesh` или `sculpt_stroke`.
   - Сохранено прежнее поведение для незапечённых `stl_import` без `params.mesh` (`P5-T41` шаг 4c) и для Live-Sync цепочек `stl_import + boolean_*` без буферов (`P5-T54`).
4. **Автотесты ([`src/cad/__tests__/live_sync_adapter.test.ts`](../../src/cad/__tests__/live_sync_adapter.test.ts) и [`src/cad/cad_engine.test.ts`](../../src/cad/cad_engine.test.ts))**:
   - В `live_sync_adapter.test.ts` добавлен тест `verifies P5-T99: markBakedLiveSyncMesh marks mesh non-mutatingly and is idempotent`.
   - В `cad_engine.test.ts` добавлен тест `verifies P5-T99: Live-Sync stl_import + transform/cut_hole without params.mesh rescales density without double transformation`, проверяющий смену материалов (`steel -> alu -> ti`), смену качества (`standard -> fine -> draft`), цепочку `[stl_import, transform, cut_hole]`, сохранение поведения для незапечённого `stl_import` (`P5-T41` 4c) и статические контракты в `useLiveSync.ts`, `useCadWorkspaceActions.ts` и `useScenePresets.ts`.

---

## 3. Выявленные сопутствующие проблемы (заведены в `TASKS.md`)

- **`P5-T120 [S]`**: В `crates/mcp-cad-server/src/live_sync.rs` узлы `boolean_*` (`tool_triangles` без `tool_mesh`) и `sculpt_stroke` (`points_count` без `points`) на не-`stl_import` корнях (`box`, `cylinder`, `sculpt_clay_sphere`, `sculpt_bust_blank`) также теряют свои операции при пересчёте через `evaluateFeatureTree` (смена материала/качества в Web Studio молча пропускает `boolean_*` без `tool_mesh` и `sculpt_stroke` без `points` и пересобирает исходный примитив).

---

## 4. Верификация

- `npx --yes tsx --test src/cad/__tests__/live_sync_adapter.test.ts`: **10/10 PASS** (`0 failed`).
- `npx --yes tsx --test --test-name-pattern="verifies P5-T99|verifies P5-T41|verifies P5-T53|verifies P5-T54|verifies P5-T98" src/cad/cad_engine.test.ts`: **5/5 PASS** (`0 failed`).
- `npm test` (15 TS-сьютов из `package.json`): **187/191 PASS** (сохраняются только 4 предсуществующих падения счётчиков инструментов/воркбенчей в `cad_engine.test.ts:515,543,1108,3224`, заведённые как `P5-T105`; новых падений `0`).
- `npm run lint` (`tsc --noEmit`): **0** ошибок в изменённом и новом коде (сохраняются только 2 предсуществующие ошибки в `src/cad/__tests__/rust_scene_sync.test.ts:1239,1302`, заведённые как `P5-T106`).
- `npm run build` (`vite build`): **PASS** (`0` ошибок).
