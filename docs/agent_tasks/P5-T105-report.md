# Отчёт о выполнении задачи P5-T105: Синхронизация контрактных тестов и документации с добавленным разделом `'sculpting'` и инструментами `sculpt_stroke` / `subdivide_mesh` (`45 Rust / 33 TS`)

**Статус:** ✅ ВЫПОЛНЕНО  
**Дата:** 06.12.2026  
**Компоненты:** `src/cad/cad_engine.test.ts`, `docs/MCP_API_REFERENCE.md`, `README.md`, `PROJECT_CONTEXT.md`, `docs/CLAUDE_DESKTOP_SETUP.md`, `docs/ANTIGRAVITY_SETUP.md`, `docs/ARCHITECTURE.md`, `SKILL.md`

---

## 1. Контекст и постановка проблемы

После добавления 5-го воркбенча `'sculpting'` в [`src/cad/workbenches.ts`](../../src/cad/workbenches.ts) и двух инструментов цифрового скульптинга (`sculpt_stroke`, `subdivide_mesh`) в [`crates/mcp-cad-server/src/tools/mod.rs`](../../crates/mcp-cad-server/src/tools/mod.rs) (итого `45` Rust MCP инструментов) и [`src/cad/mcp_dispatcher.ts`](../../src/cad/mcp_dispatcher.ts) (итого `33` TS MCP инструмента, где `RUST_MCP_TOOLS_COUNT = 45` и `TS_MCP_TOOLS_COUNT = 33` в [`src/cad/native_bridge.ts`](../../src/cad/native_bridge.ts), а [`src/cad/workbenches.ts`](../../src/cad/workbenches.ts) уже интерполирует обе константы с `P5-T66`), в [`src/cad/cad_engine.test.ts`](../../src/cad/cad_engine.test.ts) сохранялись 4 падающих контрактных теста (`5 !== 4`, `33 !== 31`, `33 !== 31`, `45 !== 43`), а документация (`docs/MCP_API_REFERENCE.md`, `README.md`, `PROJECT_CONTEXT.md`, `docs/CLAUDE_DESKTOP_SETUP.md`, `docs/ANTIGRAVITY_SETUP.md`, `docs/ARCHITECTURE.md`, `SKILL.md`) всё ещё описывала 43 инструмента без `sculpt_stroke` и `subdivide_mesh`.

---

## 2. Выполненные изменения

1. **Документирование `sculpt_stroke` и `subdivide_mesh` в [`docs/MCP_API_REFERENCE.md`](../MCP_API_REFERENCE.md)**:
   - В оглавление (`## Оглавление`) добавлены `10. Группа 9: Цифровой скульптинг (Z-Sculpt)` и якорные ссылки `44. sculpt_stroke` и `45. subdivide_mesh` (итого `57` якорных ссылок в оглавлении).
   - В тело справочника добавлен раздел `## Группа 9: Цифровой скульптинг (Z-Sculpt)` с полными таблицами входных параметров (21 параметр для `sculpt_stroke`, 4 параметра для `subdivide_mesh`), описанием выходных полей и валидными примерами JSON-RPC 2.0 запросов в точном соответствии со схемами в `crates/mcp-cad-server/src/tools/mod.rs`.
2. **Синхронизация счётчиков и списка инструментов (`45` Rust / `33` TS) в проектной документации**:
   - [`README.md`](../../README.md): обновлён заголовок и навигационный якорь сводной таблицы (`45 Tools`), добавлены строки №44 `sculpt_stroke` и №45 `subdivide_mesh`, обновлены упоминания `45 инструментов` и бейдж/статус `npm test` (`194/194 PASS`, `0 failed`).
   - [`PROJECT_CONTEXT.md`](../../PROJECT_CONTEXT.md): обновлены счётчики инструментов (`45`), заголовок раздела §8 и добавлены строки №44 `sculpt_stroke` и №45 `subdivide_mesh`.
   - [`docs/CLAUDE_DESKTOP_SETUP.md`](../CLAUDE_DESKTOP_SETUP.md), [`docs/ANTIGRAVITY_SETUP.md`](../ANTIGRAVITY_SETUP.md), [`docs/ARCHITECTURE.md`](../ARCHITECTURE.md), [`SKILL.md`](../../SKILL.md): счётчики обновлены с `43` на `45`, добавлены `sculpt_stroke` и `subdivide_mesh`.
3. **Обновление и расширение контрактных тестов в [`src/cad/cad_engine.test.ts`](../../src/cad/cad_engine.test.ts)**:
   - `validates logical Engineering Workbenches and FEA quick load presets`: ожидание обновлено до `5` разделов (`['modeling', 'sculpting', 'fea', 'simulation', 'optimizer']`).
   - `verifies BUG-015`: ожидание каталога обновлено до `33` TS-инструментов, добавлены проверки наличия `sculpt_stroke` и `subdivide_mesh`.
   - `verifies BUG-021`: ожидания синхронизированы на `45 Rust / 33 TS` (`EXPECTED_33_TS_TOOLS`, `EXPECTED_45_RUST_TOOLS`, `DEFAULT_BRIDGE_STATUS.activeToolsCount === 33`, контракты `README.md`, `CLAUDE_DESKTOP_SETUP.md`, `ANTIGRAVITY_SETUP.md`, `ARCHITECTURE.md`, `MCP_API_REFERENCE.md`, `PROJECT_CONTEXT.md` и отсутствие устаревшего `'43 Rust'` в `workbenches.ts`).
   - `verifies P5-T32` и `verifies P5-T40`: обновлены до `45` инструментов и `57` якорных ссылок в оглавлении `docs/MCP_API_REFERENCE.md`.
   - `verifies P5-T39`: граница секции `### 43. query_simulation_frame` ограничена заголовком `## Группа 9: Цифровой скульптинг (Z-Sculpt)` вместо конца файла.
   - `verifies P5-T52`: якорная ссылка в `README.md` обновлена на `#-сводная-таблица-инструментов-mcp-45-tools`.
   - Добавлен целевой тест `verifies P5-T105`, проверяющий 1:1 паритет таблиц параметров (21 и 4), флагов обязательности и JSON-примеров `§44 sculpt_stroke` и `§45 subdivide_mesh` в `docs/MCP_API_REFERENCE.md` со схемами в `crates/mcp-cad-server/src/tools/mod.rs`.

---

## 3. Выявленные сопутствующие проблемы (заведены в `TASKS.md`)

- **`P5-T124 [S]`**: В Rust-обработчиках `sculpt_stroke` и `subdivide_mesh` (`crates/mcp-cad-server/src/tools/cad.rs:4830-5050`, а также `parse_sculpt_points:4785-4818`) опциональные числовые/целочисленные/булевы/строковые параметры разбираются мягким `.and_then(...)` без отклонения невалидных JSON-типов, а выход `iterations` / `radial_count` за пределы диапазонов `1..=3` / `1..=32` молча зажимается `.clamp(...)` вместо возврата `INVALID_ARGUMENT`.

---

## 4. Верификация

- `npx --yes tsx --test --test-name-pattern="Engineering Workbenches|BUG-015|BUG-021|P5-T32|P5-T40|P5-T39|P5-T52|P5-T66|P5-T82|P5-T83|P5-T105" src/cad/cad_engine.test.ts`: **11/11 PASS** (`0 failed`).
- `npm test` (все 15 TS-сьютов в `package.json`): **194/194 PASS** (`0 failed`, 100% PASS).
- `npm run build` (`vite build`): **PASS** (`1621` модулей, `0` ошибок).
- `npm run lint` (`tsc --noEmit`): **0** ошибок в изменённых файлах (сохраняются только 2 предсуществующие ошибки в `src/cad/__tests__/rust_scene_sync.test.ts:1239,1302`, отслеживаемые в `P5-T106`).
- `cargo test -p mcp-cad-server --test mcp_contract_tests --no-fail-fast`: **73/73 PASS** (`0 failed`).
