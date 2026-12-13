# Отчёт о выполнении задачи P5-T117: Подключение 2 пропущенных TS-сьютов (`reference_views.test.ts` и `sculpt_engine.test.ts`) в `package.json` `"test"`

**Статус:** ✅ ВЫПОЛНЕНО  
**Дата:** 06.12.2026  
**Компоненты:** `package.json`, `README.md`, `PROJECT_CONTEXT.md`, `src/cad/cad_engine.test.ts`

---

## 1. Контекст и постановка проблемы

При аудите тестовых сьютов в `P5-T83` было выявлено, что в каталоге `src/` присутствуют **17** файлов `*.test.ts`, однако скрипт `"test"` в [`package.json`](../../package.json) (используемый в CI `.github/workflows/ci.yml`) запускал только **15** из них. Два действующих сьюта — [`src/cad/reference_views.test.ts`](../../src/cad/reference_views.test.ts) (`5/5 PASS`) и [`src/cad/__tests__/sculpt_engine.test.ts`](../../src/cad/__tests__/sculpt_engine.test.ts) (`11/11 PASS`) — оставались неподключёнными.

---

## 2. Выполненные изменения

1. **Подключение всех 17 TS-сьютов в [`package.json`](../../package.json)**:
   - В скрипт `"test"` добавлены `src/cad/reference_views.test.ts` и `src/cad/__tests__/sculpt_engine.test.ts` — теперь `npm test` и CI выполняют все **17** тестовых файлов `src/**/*.test.ts`.
2. **Синхронизация документации ([`README.md`](../../README.md), [`PROJECT_CONTEXT.md`](../../PROJECT_CONTEXT.md), [`TASKS.md`](../../TASKS.md), [`CHANGELOG.md`](../../CHANGELOG.md))**:
   - В [`README.md`](../../README.md) обновлён бейдж тестов (`TS 217/217`), сводка статуса TypeScript-тестов (`все 17 TS-сьютов в npm test`, `217/217 PASS`) и прямая команда `npx tsx --test` (перечисляет все 17 сьютов в точном соответствии с `package.json` `"test"`).
   - В [`PROJECT_CONTEXT.md`](../../PROJECT_CONTEXT.md) (§7.3) добавлена актуальная запись о прогоне всех 17 TS-сьютов в `P5-T117`.
3. **Регрессионный контрактный тест ([`src/cad/cad_engine.test.ts`](../../src/cad/cad_engine.test.ts))**:
   - Добавлен тест `verifies P5-T117: package.json "test" runs all 17 *.test.ts suites under src/ and README.md matches`, рекурсивно проверяющий, что `package.json` `"test"` без дубликатов покрывает 100% файлов `*.test.ts` в `src/`, а `README.md` отражает **17** сьютов и точную команду `npx tsx --test`.

---

## 3. Новые проблемы

Новых проблем вне скоупа текущей задачи при выполнении `P5-T117` не обнаружено.

---

## 4. Верификация

- `npm test` (все **17** TS-сьютов из `package.json`): **217/217 PASS** (`0 failed`, 100% PASS).
- `npx --yes tsx --test --test-name-pattern="verifies P5-T52|verifies P5-T82|verifies P5-T83|verifies P5-T117" src/cad/cad_engine.test.ts`: **4/4 PASS** (`0 failed`).
- `npm run lint` (`tsc --noEmit`): **0** ошибок во всём проекте.
- `npm run build` (`vite build`): **PASS** (`0` ошибок).
