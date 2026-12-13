# Отчёт по задаче P5-T37: Отклонение явных пустых `id: ""` / `material_id: ""` в TS `define_material`

**Статус:** ✅ Выполнено  
**Дата:** 26.11.2026  

---

## 1. Описание проблемы
При аудите `case 'define_material'` в `P5-T31` было выявлено, что строка:
```ts
const matId = String(params.material_id || params.id || `mat_${Date.now()}`);
```
(`src/cad/mcp_dispatcher.ts:1305`) использует логическое `||`. Из-за этого явная передача пустой строки (`id: ""`, `material_id: ""`), пробельной строки (`"   "`) или нестрокового/нулевого значения (`null`, `123`) молча подменялась сгенерированным идентификатором `mat_<timestamp>` (или пропускалась к запасному алиасу) вместо выброса ошибки валидации — в отличие от Rust-реализации (`crates/mcp-cad-server/src/tools/cad.rs:3518-3520`), возвращающей `INVALID_ARGUMENT: Material 'id' cannot be empty`.

> **Примечание о выборе задачи в среде выполнения:** задачи `P5-T21`–`P5-T26` относятся к Rust-крейтам (`mcp-cad-fea`, `mcp-cad-server`) и требуют компиляции/проверки через `cargo test`, тогда как в данном веб-контейнере отсутствует Rust-тулчейн (`cargo`/`rustc`). `P5-T37` — первая открытая задача в `TASKS.md` (зависимость `P5-T31` выполнена), которую можно полностью выполнить и верифицировать в текущем окружении.

---

## 2. Реализованное решение и верификация
1. **[`src/cad/mcp_dispatcher.ts`](../../src/cad/mcp_dispatcher.ts)** (`case 'define_material'`, строки `1304–1324`):
   - Добавлена функция валидации `parseExplicitMaterialId(raw, fieldName)`, проверяющая, что явно переданный `material_id` или `id` является непустой строкой (`typeof raw === 'string' && raw.trim().length > 0`), возвращающая очищенный от краевых пробелов идентификатор (`raw.trim()`) и выбрасывающая `Error("INVALID_ARGUMENT: Material '<fieldName>' cannot be empty")` при пустой/пробельной строке или нестроковом значении (`null`, число, булево).
   - Оба поля проверяются независимо при наличии (`!== undefined`), поэтому явная пустая строка в одном из алиасов (`material_id: ""` или `id: "   "`) отклоняется даже при переданном валидном втором алиасе.
   - При полном отсутствии обоих ключей (`params.material_id === undefined && params.id === undefined`) сохранено обратно совместимое автогенерирование `mat_${Date.now()}`.
2. **[`src/cad/cad_engine.test.ts`](../../src/cad/cad_engine.test.ts)**:
   - Добавлен unit-тест `verifies P5-T37: define_material rejects explicit empty, whitespace, or non-string id/material_id in parity with Rust cad.rs` (строки `4212–4328`), проверяющий:
     - отклонение явных `id` (`""`, `"   "`, `"\t\n"`, `null`, `123`, `false`) без мутации `state.materials`;
     - отклонение явных `material_id` (`""`, `"   "`, `"\t\n"`, `null`, `456`, `true`);
     - отклонение смешанных комбинаций (`{ material_id: '', id: 'valid_fallback_id' }` и `{ material_id: 'valid_primary_id', id: '   ' }`);
     - сохранение автогенерации `mat_<timestamp>` при отсутствии обоих ключей;
     - успешную регистрацию и обрезку пробелов для валидных `id` и `material_id`.

---

## 3. Выявленные сопутствующие проблемы (добавлены в `TASKS.md`)
- **`P5-T50 [S]`**: В `case 'create_part'` (`src/cad/mcp_dispatcher.ts:543-569`) строка `const newId = String(params.part_id || \`part_${Date.now()}\`);` делает проверку `if (!newId.trim())` недостижимой для явного `part_id: ""` (молча генерируется `part_<timestamp>`), не валидирует пустое/пробельное `name: ""`/`"   "` и не запрещает зарезервированные идентификаторы `"ground"`/`"world"` (включая `import_stl` на строке `2076`), нарушая паритет с Rust `cad.rs` (`P2-T23`, `P5-T26`).

---

## 4. Затронутые и проверенные файлы
- `src/cad/mcp_dispatcher.ts`
- `src/cad/cad_engine.test.ts`
- `TASKS.md`
- `PROJECT_CONTEXT.md`
- `docs/PROGRESS.md`
- `CHANGELOG.md`
- `docs/agent_tasks/P5-T37-report.md`

---

## 5. Результаты проверок и тестов
1. **Целевые тесты (`npx --yes tsx --test --test-name-pattern="P5-T37|P5-T31|P5-T27|P5-T28|P5-T29" src/cad/cad_engine.test.ts`)**:
   - **5/5 PASS** (`0 failed`).
2. **Полный прогон всех 11 TypeScript-сьютов (`cad_engine`, `analyze_mechanism`, `destruction_engine`, `ortho_views`, `field_colormaps`, `coupled_sim_stream`, `helix_primitive`, `live_sync_adapter`, `press_simulation`, `rust_scene_sync`, `live_sync_store`)**:
   - **118/119 PASS** (`1` предсуществующее падение в `verifies P5-T35`, заведено в `TASKS.md` как `P5-T47`).
3. **`npm run lint` (`tsc --noEmit`) & `npm run build` (`vite build`)**:
   - **PASS** (`0` ошибок).
4. **Примечание по окружению**: `cargo` и `.git` в текущем контейнере отсутствуют (Rust-код в задаче `P5-T37` не изменялся; git-коммит невозможен без каталога `.git`).
