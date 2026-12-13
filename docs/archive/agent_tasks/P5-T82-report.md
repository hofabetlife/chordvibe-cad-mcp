# Отчёт о выполнении задачи P5-T82: Устранение битых относительных ссылок в `docs/FACE_NAMING_DESIGN.md` и `docs/MIGRATION_TS_TO_RUST.md` и расширение проверки `P5-T52` на все `docs/*.md` и `docs/adr/*.md`

**Статус:** ✅ ВЫПОЛНЕНО  
**Дата:** 06.12.2026  
**Компоненты:** `docs/FACE_NAMING_DESIGN.md`, `docs/MIGRATION_TS_TO_RUST.md`, `src/cad/cad_engine.test.ts`

---

## 1. Контекст и постановка проблемы

При сквозном аудите Markdown-ссылок репозитория в задаче `P5-T52` были выявлены три битые относительные ссылки в документации, не охваченной прежним списком `keyMarkdownDocs`:
1. В `docs/FACE_NAMING_DESIGN.md:6` и `docs/FACE_NAMING_DESIGN.md:284` относительные ссылки указывали на отсутствующий файл `../agent_prompts/P1_kernel_migration.md`.
2. В `docs/MIGRATION_TS_TO_RUST.md:5` относительная ссылка указывала на отсутствующий файл `../fix/P1_architecture.md`.

Кроме того, контрактный тест `verifies P5-T52` в `src/cad/cad_engine.test.ts` проверял фиксированный список из 17 документов и не охватывал `docs/FACE_NAMING_DESIGN.md`, `docs/MIGRATION_TS_TO_RUST.md`, `docs/TRIAGE_AFTER_P0T1.md` и каталог `docs/adr/*.md`.

---

## 2. Выполненные изменения

1. **Исправление битых ссылок в `docs/FACE_NAMING_DESIGN.md`**:
   - В строках `6` и `284` битые относительные ссылки `../agent_prompts/P1_kernel_migration.md` заменены на ссылки на существующий отчёт [`docs/agent_tasks/P1-T4-report.md`](agent_tasks/P1-T4-report.md), а историческое имя `agent_prompts/P1_kernel_migration.md` оформлено как кодовая метка без битой ссылки.
2. **Исправление битой ссылки в `docs/MIGRATION_TS_TO_RUST.md`**:
   - В строке `5` битая относительная ссылка `../fix/P1_architecture.md` заменена на ссылку на существующий отчёт [`docs/agent_tasks/P1-T1-report.md`](agent_tasks/P1-T1-report.md), а исторический путь `fix/P1_architecture.md` оформлен как кодовая метка.
3. **Расширение контрактного теста в `src/cad/cad_engine.test.ts`**:
   - Вынесены общие helper-функции `collectRepoMarkdownFiles` и `assertMarkdownDocsLinksResolve`.
   - Тест `verifies P5-T52` расширен динамическим сбором всех файлов `docs/*.md` и `docs/adr/*.md` (включая `docs/FACE_NAMING_DESIGN.md` и `docs/MIGRATION_TS_TO_RUST.md`).
   - Добавлен регрессионный тест `verifies P5-T82: all docs/*.md and docs/adr/*.md links/anchors resolve without broken P1_kernel_migration or P1_architecture paths`, проверяющий 100% внутренних якорей и локальных относительных ссылок во всех 14 файлах `docs/*.md` и 2 файлах `docs/adr/*.md`, а также отсутствие прежних битых ссылок и наличие ссылок на `agent_tasks/P1-T4-report.md` и `agent_tasks/P1-T1-report.md`.

---

## 3. Выявленные сопутствующие проблемы

Новых проблем вне скоупа `P5-T82` не выявлено.

---

## 4. Верификация

- `npx --yes tsx --test --test-name-pattern="verifies P5-T52|verifies P5-T82" src/cad/cad_engine.test.ts`: **2/2 PASS** (`0 failed`).
- `npm test`: **182/186 PASS** (сохраняются только 4 предсуществующих падения счётчиков инструментов/воркбенчей в `src/cad/cad_engine.test.ts:509,537,1102,3218` — `P5-T105`; новых падений `0`).
- `npm run lint` (`tsc --noEmit`): **0** ошибок в изменённом коде (сохраняются только 2 предсуществующие ошибки в `src/cad/__tests__/rust_scene_sync.test.ts:1239,1302`, заведённые как `P5-T106`).
- `npm run build` (`vite build`): **PASS** (`0` ошибок).
