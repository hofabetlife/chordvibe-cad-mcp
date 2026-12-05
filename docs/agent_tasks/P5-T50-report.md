# Отчёт о выполнении задачи P5-T50

- **Задача**: `P5-T50 [S]` — Отклонение явных пустых/пробельных `part_id`/`name` и зарезервированных ID `"ground"`/`"world"` в TS `create_part` и `import_stl` (`src/cad/mcp_dispatcher.ts`)
- **Дата**: 29.11.2026
- **Статус**: ✅ DONE

---

## 1. Описание проблемы

Выявлено при аудите фолбэков `||` для идентификаторов в `src/cad/mcp_dispatcher.ts` в ходе `P5-T37`:
1. В `case 'create_part'` (`src/cad/mcp_dispatcher.ts:565-569`) выражение `const newId = String(params.part_id || \`part_${Date.now()}\`);` делало последующую проверку `if (!newId.trim())` недостижимой для явной пустой строки `part_id: ""` (молча генерировался `part_<timestamp>`, хотя `part_id: "   "` выбрасывал ошибку), а также не поддерживался/не валидировался алиас `id` и нестроковые значения (`null`, числа, булевы).
2. В `case 'create_part'` (`src/cad/mcp_dispatcher.ts:583`) и `case 'import_stl'` (`src/cad/mcp_dispatcher.ts:2236, 2243`) не отклонялись явные пустые/пробельные/нестроковые строки `name` и `part_id`/`id`, а также не запрещались зарезервированные идентификаторы статических физических якорей `"ground"` и `"world"` (регистронезависимо, в отличие от Rust `crates/mcp-cad-server/src/tools/cad.rs`, `P2-T23` и `P5-T26`).

---

## 2. Выполненные изменения

### `src/cad/mcp_dispatcher.ts`
- Добавлены чистые хелперы валидации идентификаторов и имён деталей (в паритете с Rust `tools::cad::create_part` / `import_stl` и `P5-T37`):
  - `RESERVED_PART_IDS = new Set(['ground', 'world'])`;
  - `parseExplicitNonEmptyStringArg(raw, fieldName)` — проверяет, что явно переданное (`!== undefined`) значение является строкой (`INVALID_ARGUMENT: Argument '<field>' must be a non-empty string`) и после `.trim()` не пусто (`INVALID_ARGUMENT: Argument '<field>' cannot be empty`);
  - `assertNotReservedPartId(partId)` — отклоняет `"ground"` и `"world"` регистронезависимо (включая пробельно-окружённые значения после `.trim()`) с ошибкой `INVALID_ARGUMENT: Part id '<partId>' is reserved ('ground' and 'world' are reserved static physics anchors)`;
  - `resolveOptionalPartIdArg(params, defaultId)` — независимо валидирует явно заданные `params.part_id` и алиас `params.id` (исключая молчаливый обход через `||` при невалидном одном алиасе и валидном другом), проверяет оба и итоговый ID на зарезервированность, а при отсутствии обоих ключей сохраняет прежний дефолт (`part_${Date.now()}` для `create_part`, `'imported_stl_part'` для `import_stl`);
  - `resolveOptionalPartNameArg(params, defaultName)` — валидирует и обрезает явно переданный `params.name`, сохраняя дефолт `defaultName` при `params.name === undefined`.
- В `case 'create_part'` и `case 'import_stl'` заменены небезопасные фолбэки `String(params.part_id || ...)` и `String(params.name || ...)` на вызовы `resolveOptionalPartIdArg` и `resolveOptionalPartNameArg`.

### `src/cad/cad_engine.test.ts`
- Добавлен комплексный unit-тест `verifies P5-T50: create_part and import_stl reject explicit empty/whitespace/non-string part_id, id, name and reserved ground/world IDs in parity with Rust cad.rs`, проверяющий для обоих инструментов (`create_part` и `import_stl`):
  1. Отклонение явных пустых/пробельных (`""`, `"   "`, `"\t\n"`) и нестроковых (`null`, `123`, `false`, `true`, `{}`, `[]`) значений `part_id`, `id` и `name` без мутации состояния;
  2. Отсутствие молчаливого обхода `||` в смешанных комбинациях `{ part_id: '', id: 'valid' }`, `{ part_id: 'valid', id: '   ' }` и `{ part_id: 'valid', id: 'WORLD' }`;
  3. Регистронезависимое отклонение `"ground"` и `"world"` (включая варианты с краевыми пробелами/табуляциями/переводами строк) на `part_id` и `id`;
  4. Сохранение дефолтных значений при опущенных `part_id`/`id`/`name` и обрезку краевых пробелов у валидных значений.

---

## 3. Верификация

1. **Целевые тесты (`npx --yes tsx --test --test-name-pattern="P5-T50|P5-T37|P5-T29|P2-T30" src/cad/cad_engine.test.ts`)**:
   - **4/4 PASS** (`0 failed`).
2. **Полный прогон всех 12 TypeScript-сьютов (`cad_engine`, `analyze_mechanism`, `destruction_engine`, `ortho_views`, `field_colormaps`, `coupled_sim_stream`, `dag_inspector`, `helix_primitive`, `live_sync_adapter`, `press_simulation`, `rust_scene_sync`, `live_sync_store`)**:
   - **140/140 PASS** (`0 failed`).
3. **Проверка типов и сборка веб-приложения**:
   - `npm run lint` (`tsc --noEmit`) & `npm run build` (`vite build`): **PASS** (`0` ошибок).

---

## 4. Обнаруженные сопутствующие задачи (добавлены в `TASKS.md`)

1. **`P5-T80 [S]`**: Потеря флага `is_fixed`, молчаливая перезапись дублирующего `part_id` (и коллизия `part_${Date.now()}`) в TS `create_part`, а также фолбэк `||` для явного пустого `file_path`/`filepath` в TS `import_stl` (`src/cad/mcp_dispatcher.ts:624-660, 2290-2335`).
2. **`P5-T81 [S]`**: Валидация явных пустых/пробельных/нестроковых и зарезервированных (`"ground"`/`"world"`) `new_part_id`/`result_id` в TS `boolean_difference`/`boolean_union`/`boolean_intersection` (`src/cad/mcp_dispatcher.ts:993`) и очистка `selectedPartId` при удалении последней детали в `delete_part` (`src/cad/mcp_dispatcher.ts:668`).
