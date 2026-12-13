# Отчёт о выполнении задачи P5-T66: Динамическая актуализация счётчика MCP-инструментов в `ENGINEERING_WORKBENCHES[optimizer].subtitle` и усиление проверки `BUG-021`

**Статус:** ✅ ВЫПОЛНЕНО  
**Дата:** 03.12.2026  
**Компоненты:** `src/cad/workbenches.ts`, `src/cad/cad_engine.test.ts`, `src/cad/__tests__/ui_formatters.test.ts`

---

## 1. Контекст и постановка проблемы

При аудите счётчиков инструментов MCP в `P5-T42` было выявлено, что в `src/cad/workbenches.ts` поле `subtitle` воркбенча `'optimizer'` (используется как всплывающая подсказка `title={wb.subtitle}` на кнопке «Оптимизатор» в `src/components/CadTitleBar.tsx:223`) содержало зашитую строку вместо констант `RUST_MCP_TOOLS_COUNT` и `TS_MCP_TOOLS_COUNT` из `src/cad/native_bridge.ts`. На момент выполнения `P5-T66` в коде оставалась устаревшая зашитая строка `'Cost-Based оптимизация дерева DAG (SQL CBO), 43 Rust / 33 TS MCP-инструментов и QA эталоны'` при фактическом значении `RUST_MCP_TOOLS_COUNT = 45` и `TS_MCP_TOOLS_COUNT = 33`. При этом проверка `BUG-021` в `src/cad/cad_engine.test.ts:1222` отсеивала только устаревшее `'28'`, не проверяя наличие актуальных `${RUST_MCP_TOOLS_COUNT} Rust` и `${TS_MCP_TOOLS_COUNT} TS`.

---

## 2. Выполненные изменения

1. **Динамическая интерполяция в `src/cad/workbenches.ts`**:
   - Импортированы константы `RUST_MCP_TOOLS_COUNT` и `TS_MCP_TOOLS_COUNT` из `./native_bridge` (граф зависимостей остаётся строго ациклическим: ни `native_bridge.ts`, ни его транзитивные зависимости не импортируют `workbenches.ts`).
   - В `ENGINEERING_WORKBENCHES` (`id: 'optimizer'`) зашитая строка заменена на шаблонную строку:
     ``Cost-Based оптимизация дерева DAG (SQL CBO), ${RUST_MCP_TOOLS_COUNT} Rust / ${TS_MCP_TOOLS_COUNT} TS MCP-инструментов и QA эталоны``.

2. **Усиление проверки `BUG-021` и выделенные тесты `P5-T66`**:
   - В `src/cad/cad_engine.test.ts` (раздел 7 теста `BUG-021`) добавлены проверки `!optimizerBench.subtitle.includes('41 Rust')`, `optimizerBench.subtitle.includes(\`${RUST_MCP_TOOLS_COUNT} Rust\`)` и `optimizerBench.subtitle.includes(\`${TS_MCP_TOOLS_COUNT} TS\`)`.
   - В `src/cad/cad_engine.test.ts` и `src/cad/__tests__/ui_formatters.test.ts` добавлены целевые тесты `P5-T66`, проверяющие динамическую подстановку `RUST_MCP_TOOLS_COUNT / TS_MCP_TOOLS_COUNT` (`45 Rust / 33 TS`), отсутствие устаревших зашитых счётчиков и контракт исходника `src/cad/workbenches.ts`.

---

## 3. Верификация

- `npx --yes tsx --test src/cad/__tests__/ui_formatters.test.ts src/cad/__tests__/dag_inspector.test.ts`: **15/15 PASS** (`0 failed`).
- `npx --yes tsx --test --test-name-pattern="verifies P5-T66" src/cad/cad_engine.test.ts`: **1/1 PASS**.
- `npm test`: **167/171 PASS** (сохраняются только 4 предсуществующих падения в `cad_engine.test.ts` из-за незакрытой задачи `P5-T105` по счётчикам скульптинга; новых падений `0`).
- `npm run lint` (`tsc --noEmit`): **0** ошибок в изменённых файлах (`src/cad/workbenches.ts`, `src/cad/cad_engine.test.ts`, `src/cad/__tests__/ui_formatters.test.ts`; сохраняются только 2 предсуществующие ошибки в `src/cad/__tests__/rust_scene_sync.test.ts:1239,1302`, заведённые как `P5-T106`).
- `npm run build` (`vite build`): **PASS** (`0` ошибок).
- Живая браузерная проверка (`Playwright Chromium 1440×900` на `http://localhost:3000/?view=studio`): подтверждён атрибут `title="Cost-Based оптимизация дерева DAG (SQL CBO), 45 Rust / 33 TS MCP-инструментов и QA эталоны"` на кнопке раздела «Оптимизатор» в `CadTitleBar`, `0` ошибок и `0` предупреждений в консоли.
