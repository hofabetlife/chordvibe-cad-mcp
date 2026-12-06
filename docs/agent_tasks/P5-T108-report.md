# Отчёт о выполнении задачи P5-T108: Строгая проверка JSON-типов ненулевых опциональных параметров Фазы 5 и `name` в TS `normalizeMaterialSpec` / `define_material`

**Статус:** ✅ ВЫПОЛНЕНО  
**Дата:** 06.12.2026  
**Компоненты:** `src/cad/materials.ts`, `src/cad/mcp_dispatcher.ts`, `src/cad/cad_engine.test.ts`

---

## 1. Контекст и постановка проблемы

При аудите паритета Rust ↔ TypeScript в [`P5-T60`](P5-T60-report.md) было выявлено, что в [`P5-T59`](P5-T59-report.md) строгий парсер `parseStrictFiniteNumber` применялся только к полю `hardening_modulus_gpa` в `normalizeMaterialSpec` ([`src/cad/materials.ts`](../../src/cad/materials.ts)):
- Остальные опциональные числовые параметры Фазы 5 (`ultimateStrengthPa`/`ultimate_strength_pa`/`ultimate_strength_mpa`, `hardeningModulusPa`/`hardening_modulus_pa`, `fractureStrain`/`fracture_strain`, `fractureEnergyJM2`/`fracture_energy_j_m2`, `frictionCoeff`/`friction_coeff`) использовали мягкое `Number(...)` (молча преобразуя `""` → `0`, `true` → `1`, `false` → `0`, `[]` → `0`), а короткое замыкание цепочек `!= null` пропускало затенённые алиасы с невалидными типами.
- Параметр `name` в `define_material` ([`src/cad/mcp_dispatcher.ts`](../../src/cad/mcp_dispatcher.ts)) использовал `String(params.name || matId)` (преобразуя числа/булевы/объекты в строку и молча подставляя `matId` при пустой строке `""`), а `normalizeMaterialSpec` и `validateMaterialSpec` не отклоняли нестроковое/пустое `name`.

---

## 2. Выполненные изменения

1. **Строгая валидация всех опциональных параметров Фазы 5 и `name` в [`src/cad/materials.ts`](../../src/cad/materials.ts)**:
   - В `validateMaterialSpec` добавлена проверка `typeof mat.name !== 'string' || !mat.name.trim()`.
   - В `normalizeMaterialSpec` добавлен общий хелпер `resolveOptionalStrictNumberGroup`, использующий `parseStrictFiniteNumber` для проверки **всех** ненулевых (`!= null`) алиасов группы (включая затенённые) до применения приоритета и возвращающий `NaN` при любом невалидном типе/значении (`""`, `"   "`, `"abc"`, `true`, `false`, `{}`, `[]`, `NaN`, `Infinity`).
   - На `resolveOptionalStrictNumberGroup` переведены все 5 групп Фазы 5 (`ultimateStrengthPa`/`ultimate_strength_pa`/`ultimate_strength_mpa`, `hardeningModulusPa`/`hardening_modulus_pa`/`hardening_modulus_gpa`, `fractureStrain`/`fracture_strain`, `fractureEnergyJM2`/`fracture_energy_j_m2`, `frictionCoeff`/`friction_coeff`); аналогичная проверка затенённого алиаса добавлена для `failureMode`/`failure_mode`.
   - При наличии ненулевого `raw.name` нестроковые или пустые/пробельные значения приводятся к `""` для отклонения в `validateMaterialSpec` / `assertValidMaterialSpec`, а валидная строка обрезается (`trim()`); при `null`/`undefined` сохраняется фолбэк на `id` / `'Custom Material'`.

2. **Строгая проверка `name` в TS `define_material` ([`src/cad/mcp_dispatcher.ts`](../../src/cad/mcp_dispatcher.ts))**:
   - Для явного (`!= null`) `params.name` добавлена проверка: нестроковые значения отклоняются с `INVALID_ARGUMENT: Invalid 'name': must be a string`, пустые/пробельные строки — с `INVALID_ARGUMENT: Invalid 'name': cannot be empty`, а валидные строки обрезаются (`trim()`). При `null`/`undefined` сохраняется фолбэк на `matId`.

3. **Автотесты в [`src/cad/cad_engine.test.ts`](../../src/cad/cad_engine.test.ts)**:
   - Добавлен тест `verifies P5-T108: normalizeMaterialSpec and define_material strictly validate name and all Phase 5 optional parameters (including shadowed aliases) in parity with Rust P5-T60`, проверяющий отклонение пустого/пробельного/нестрокового `name`, всех невалидных ненулевых значений и затенённых алиасов для всех 5 групп Фазы 5 и `failure_mode` без мутации `state.materials`, а также фолбэк при `null` и обрезку пробелов в `name`.

---

## 3. Выявленные сопутствующие проблемы (заведены в `TASKS.md`)

- **`P5-T125 [S]`**: В `normalizeMaterialSpec` ([`src/cad/materials.ts`](../../src/cad/materials.ts)) и TS `define_material` ([`src/cad/mcp_dispatcher.ts`](../../src/cad/mcp_dispatcher.ts)) базовые физические поля (`density_kg_m3`/`density`, `youngs_modulus_*`/`young_modulus_*`, `poissons_ratio`/`poisson_ratio`, `yield_strength_*`) по-прежнему используют мягкое `Number(...)` и короткое замыкание алиасов, что допускает булевы/нечисловые переопределения (`density_kg_m3: true`, `yield_strength_mpa: true`) и пропуск затенённых невалидных алиасов (до вывода TS-копии в `P6-T7`/`P6-T8`).

---

## 4. Верификация

Все проверки выполнены после финальных правок:
- `npx --yes tsx --test --test-name-pattern="verifies P5-T108|verifies P5-T59|verifies P5-T1|verifies P5-T11" src/cad/cad_engine.test.ts`: **8/8 PASS** (`0 failed`).
- `npm test` (все 15 TS-сьютов в `package.json`): **195/195 PASS** (`0 failed`, 100% PASS).
- `npm run lint` (`tsc --noEmit`): **PASS** (`0` ошибок во всём проекте, exit code `0`).
- `npm run build` (`vite build`): **PASS** (`0` ошибок).
- `npx --yes tsx --test --test-name-pattern="verifies P5-T52|verifies P5-T83" src/cad/cad_engine.test.ts`: проверено после обновления документации (**2/2 PASS**).
