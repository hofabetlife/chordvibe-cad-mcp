# Отчёт о выполнении задачи P5-T97: Декомпозиция монолитного `src/App.tsx` на модульные хуки и компоненты представлений

**Статус:** ✅ ВЫПОЛНЕНО  
**Дата:** 06.12.2026  
**Компоненты:** `src/App.tsx`, `src/cad/scene_presets.ts`, `src/hooks/useScenePresets.ts`, `src/hooks/useLiveSync.ts`, `src/hooks/useDestructionSim.ts`, `src/hooks/useSculpting.ts`, `src/hooks/useCadWorkspaceActions.ts`, `src/hooks/useStudioHotkeys.ts`, `src/components/PreviewWindowView.tsx`, `src/components/StudioIdeView.tsx`, `src/cad/cad_engine.test.ts`, `src/server/__tests__/server_security.test.ts`, `src/cad/__tests__/ui_formatters.test.ts`

---

## 1. Контекст и постановка проблемы

Монолитный файл `src/App.tsx` вырос до **4 492 строк** и совмещал в одном компоненте:
- построение всех параметрических, сборочных, QA, CBO и скульптурных пресетов сцены (`loadScenePreset`, ~1 100 строк);
- кросс-процессный Live MCP Sync (bootstrap-загрузка, SSE `/api/live-sync/events`, гидратация STL и потоковых кадров);
- оркестрацию симуляции разрушения / Rust Coupled `HHT-α` (запекание, отмена, RAF-цикл воспроизведения);
- Z-Sculpt состояние кистей, DynaTopo и стеки undo/redo;
- МКЭ-расчёт, 60 Гц цикл кинематики, выполнение MCP-инструментов и референсные виды;
- глобальные горячие клавиши и оба режима интерфейса (`windows_preview` и `studio_ide`).

---

## 2. Выполненные изменения

1. **Вынесен чистый построитель пресетов `src/cad/scene_presets.ts`**:
   - Изолированы `NATIVE_STL_MATERIAL_BY_URL`, `ScenePresetBuildResult` и чистая функция `buildScenePresetData(presetId, quality, materials)` для всех параметрических, сборочных, QA, разрушения, скульптинга и `AI_UNOPTIMIZED_SCENARIOS` пресетов.
2. **Выделены модульные React-хуки в `src/hooks/`**:
   - [`src/hooks/useScenePresets.ts`](../../src/hooks/useScenePresets.ts): `loadScenePreset`, `handleLoadNativeStlUrl` (с `resolveNativeStlMaterialSpec` без зашитой плотности `7850`), `handleImportStlFile` (через `buildUploadedStlPart`), `handleAddPrimitive`, `handleChangeQuality`, `cycleQualityPreset`, `handleToggleRustStlSource`.
   - [`src/hooks/useLiveSync.ts`](../../src/hooks/useLiveSync.ts): начальная проба `probeWindowsMcpServer`, bootstrap `fetchInitialLiveSyncBootstrap`, SSE-подписка `/api/live-sync/events` (`ready`, `scene_updated`, `coupled_sim_progress`, `coupled_sim_frames`, `scene_cleared`), `applyLiveSnapshot`, `handleUserSelectPreset`, `handleToggleLiveSync`, `handleConnectRustServer`, `rustBridgeBundle`.
   - [`src/hooks/useDestructionSim.ts`](../../src/hooks/useDestructionSim.ts): конфигурация, запекание (`bakeNativeCoupledSimulation` + `bakeDestructionCacheAsync`), отмена (`AbortController` + `cancelNativeCoupledSimulation`), RAF-цикл воспроизведения, `resetForPresetLoad` и формирование UI-бандлов `destructionBundle` / `viewportDestructionProps`.
   - [`src/hooks/useSculpting.ts`](../../src/hooks/useSculpting.ts): конфигурация кистей/симметрии/DynaTopo, стеки undo/redo (`clearSculptStacks`) и `sculptingBundle` (с зеркалированием на Rust-демон).
   - [`src/hooks/useCadWorkspaceActions.ts`](../../src/hooks/useCadWorkspaceActions.ts): 60 Гц цикл кинематики, `handleRunFea`, `handleExecuteMcpTool` (включая `hydratePartId: String(response.part_id)`), редактирование узлов DAG, модальные сабмиты (`cut_hole`, `cut_helical_groove`, 2-hole CSG), переключение воркбенчей, референсные виды (`referenceViewsBundle`) и display-состояние вьюпорта.
   - [`src/hooks/useStudioHotkeys.ts`](../../src/hooks/useStudioHotkeys.ts): глобальные горячие клавиши (`Q`, `P`, `ArrowLeft`/`ArrowRight`, `O`, `F`/`R`, `Tab`, `Space`, `1`–`7`, `F1`).
3. **Выделены компоненты режимов интерфейса**:
   - [`src/components/PreviewWindowView.tsx`](../../src/components/PreviewWindowView.tsx): режим 1 («Просмотр») с локальным состоянием поповера настроек вида, селектором сцен без `raw_stl_*` и док-таймлайном разрушения.
   - [`src/components/StudioIdeView.tsx`](../../src/components/StudioIdeView.tsx): режим 2 («Студия») с верхней панелью, лентой инструментов, левой/правой панелями, 3D-вьюпортом, строкой состояния и модалками.
4. **Тонкий контейнер `src/App.tsx`**:
   - Сокращён с **4 492** до **434 строк** (`< 500` строк), координирует общее состояние сцены, связывает хуки и рендерит `PreviewWindowView` или `StudioIdeView`.
5. **Обновлены статические контрактные и добавлены SSR/unit-тесты**:
   - [`src/cad/cad_engine.test.ts`](../../src/cad/cad_engine.test.ts): проверки `hydratePartId`, отсутствия зашитой плотности `7850` в `handleLoadNativeStlUrl` и использования `buildUploadedStlPart` в `handleImportStlFile` обновлены для инспекции извлечённых модулей (`useScenePresets.ts`, `useCadWorkspaceActions.ts`) наряду с `App.tsx`.
   - [`src/server/__tests__/server_security.test.ts`](../../src/server/__tests__/server_security.test.ts): проверка `!includes('raw_stl_spur_gear')` расширена на `src/App.tsx`, `PreviewWindowView.tsx`, `StudioIdeView.tsx`, `useScenePresets.ts` и `scene_presets.ts`.
   - [`src/cad/__tests__/ui_formatters.test.ts`](../../src/cad/__tests__/ui_formatters.test.ts): добавлен тест `P5-T97`, проверяющий размер `src/App.tsx` (`< 500` строк), `buildScenePresetData` для 6 семейств пресетов и `renderToStaticMarkup` для `PreviewWindowView`, `StudioIdeView` и `App`.

---

## 3. Выявленные сопутствующие проблемы (заведены в `TASKS.md`)

- **`P5-T118 [S]`**: В `buildDagInspectorEntries` (`src/cad/dag_inspector.ts:157`) фильтруется только `val === undefined`, тогда как `null`-значения параметров (например, `position: null`, `rotation_deg: null` в DAG-узлах из Live MCP Sync) попадают как `readonly`-записи и отображаются в `CadLeftSidebar` как `Позиция · null` / `Поворот · null`.

---

## 4. Верификация

- `npx --yes tsx --test src/server/__tests__/server_security.test.ts src/cad/__tests__/ui_formatters.test.ts src/cad/__tests__/live_sync_adapter.test.ts`: **28/28 PASS** (`0 failed`).
- `npm test` (15 TS-сьютов из `package.json`): **184/188 PASS** (0 новых падений; сохраняются только 4 предсуществующих падения счётчиков `45 Rust / 33 TS / 5 workbenches` после добавления скульптинга в `cad_engine.test.ts:509,537,1102,3218` — заведено как `P5-T105`).
- `npm run lint` (`tsc --noEmit`): **0** ошибок во всех изменённых и новых файлах (сохраняются только 2 предсуществующие ошибки в `src/cad/__tests__/rust_scene_sync.test.ts:1239,1302` — заведено как `P5-T106`).
- `npm run build` (`vite build`): **PASS** (`0` ошибок, 1621 модуль).
- Живая браузерная smoke-проверка (`http://127.0.0.1:3000/` и `http://127.0.0.1:3000/?view=studio`): оба режима отрендерились без runtime/console ошибок, переключение пресета (`spur_gear`), поповера `Вид` и вкладок воркбенчей (`Прочность`, `Скульптинг`) прошло штатно.
