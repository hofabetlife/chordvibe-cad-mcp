# Отчёт по задаче P5-T59: Поддержка алиаса `hardening_modulus_gpa` в TS `normalizeMaterialSpec` и возврат `hardening_modulus_gpa` / `ultimate_strength_mpa` в TS `define_material`

**Статус:** ✅ ВЫПОЛНЕНО  
**Дата:** 02.12.2026  
**Компоненты:** `src/cad/materials.ts`, `src/cad/mcp_dispatcher.ts`, `src/cad/cad_engine.test.ts`

---

## 1. Контекст и постановка проблемы

В рамках `P5-T24` в Rust-обработчик `define_material` (`crates/mcp-cad-server/src/tools/cad.rs`) и JSON-схему (`crates/mcp-cad-server/src/tools/mod.rs`) был добавлен опциональный алиас `hardening_modulus_gpa` (в гигапаскалях, с конвертацией в `Pa` через `* 1e9`), а также возврат полей `hardening_modulus_gpa` и `ultimate_strength_mpa` в ответе.

При этом TypeScript-слой Web Studio отставал от Rust-контракта:
1. Функция `normalizeMaterialSpec` (`src/cad/materials.ts:437-442`) читала только `hardeningModulusPa` и `hardening_modulus_pa`, игнорируя `hardening_modulus_gpa`.
2. Обработчик `case 'define_material'` (`src/cad/mcp_dispatcher.ts:1567-1580`) возвращал `ultimate_strength_pa` и `hardening_modulus_pa`, но не включал `ultimate_strength_mpa` и `hardening_modulus_gpa`.

---

## 2. Выполненные изменения

1. **Поддержка `hardening_modulus_gpa` в `normalizeMaterialSpec` (`src/cad/materials.ts`)**:
   - Добавлен вспомогательный строгий разбор `parseStrictFiniteNumber` для `raw.hardening_modulus_gpa` (отклоняет пустые/пробельные строки и булевы значения в `NaN` вместо молчаливого приведения `Number("") === 0`, сохраняя поддержку чисел и непустых числовых строк).
   - Реализована цепочка приоритета `hardeningModulusPa` → `hardening_modulus_pa` → `hardening_modulus_gpa` (`* 1e9`) → `defaults.hardeningModulusPa`.
   - Значение `hardening_modulus_gpa: 0` корректно переопределяет дефолт `0.01 * E` для пластичных (`ductile`) материалов, а отрицательные/неконечные/невалидные значения отклоняются через `validateMaterialSpec` / `assertValidMaterialSpec`.

2. **Синхронизация ответа `define_material` (`src/cad/mcp_dispatcher.ts`)**:
   - В объект `response` обработчика `case 'define_material'` добавлены поля:
     - `ultimate_strength_mpa: newMat.ultimateStrengthPa / 1e6`
     - `hardening_modulus_gpa: newMat.hardeningModulusPa / 1e9`

3. **Тестовое покрытие (`src/cad/cad_engine.test.ts`)**:
   - Добавлен тест `verifies P5-T59: normalizeMaterialSpec supports hardening_modulus_gpa alias and define_material returns hardening_modulus_gpa and ultimate_strength_mpa in parity with Rust`, проверяющий:
     - конвертацию `hardening_modulus_gpa` (вкл. `0` для переопределения `0.01 * E`);
     - приоритет `hardeningModulusPa` > `hardening_modulus_pa` > `hardening_modulus_gpa` и фолбэк при `null`;
     - отклонение `< 0`, `NaN`, `Infinity`, пустых строк и булевых значений без мутации `state.materials`;
     - наличие и точность `hardening_modulus_gpa` и `ultimate_strength_mpa` в ответе TS `define_material`.

---

## 3. Верификация и выявленные проблемы

- `npx --yes tsx --test --test-name-pattern="P5-T59|P5-T31|P5-T37|P5-T27|P5-T1\b" src/cad/cad_engine.test.ts`: **6/6 PASS** (`0 failed`).
- `npm run build` (`vite build` via `compile_applet`): **PASS**.
- `npm test`: **164/168 PASS** (`4` предсуществующих падения в `cad_engine.test.ts` из-за несинхронизированных счётчиков после добавления раздела `'sculpting'` и 2 инструментов `sculpt_stroke` / `subdivide_mesh` — `45 Rust / 33 TS` против старых `43 Rust / 31 TS` и `5` разделов против `4` — заведены в `TASKS.md` как **`P5-T105`**).
- `npm run lint` (`tsc --noEmit`): **0 ошибок** в изменённых файлах (`src/cad/materials.ts`, `src/cad/mcp_dispatcher.ts`, `src/cad/cad_engine.test.ts`); выявлены `2` предсуществующие ошибки типов в `src/cad/__tests__/rust_scene_sync.test.ts:1239,1302` (несоответствие мок-объектов `MeshGeometryData` и `DestructionSimConfig` в тесте скульптинга — заведено в `TASKS.md` как **`P5-T106`**).
