# Отчёт о выполнении задачи P5-T128: Строгая проверка строкового типа ненулевого `angle_unit` в TS `sweep_joint`

**Статус:** ✅ ВЫПОЛНЕНО  
**Дата:** 07.12.2026  
**Компоненты:** `src/cad/mcp_dispatcher.ts`, `src/cad/cad_engine.test.ts`, `docs/MCP_API_REFERENCE.md`

---

## 1. Контекст и постановка проблемы

В ходе `P5-T115` строковый тип `length_unit` стал строго проверяться во всех обработчиках TS-диспетчера, однако `angle_unit` в `case 'sweep_joint'` ([`src/cad/mcp_dispatcher.ts`](../../src/cad/mcp_dispatcher.ts)) по-прежнему разбирался как `String(params.angle_unit ?? 'deg').toLowerCase()`:

- ненулевые нестроковые значения `['deg']` / `['rad']` молча приводились через `String(...)` к допустимым `'deg'` / `'rad'` и сканирование выполнялось вместо ошибки;
- ошибка для неизвестных значений не имела префикса `INVALID_ARGUMENT` и для нестроковых значений сообщала приведённое значение (`'[object object]'`, `'123'`) вместо типа;
- в отличие от Rust `physics.rs` (`sweep_joint`) не принимались обрезанные строки и алиасы `degree(s)` / `radian(s)`, т. е. TS и Rust расходились в обе стороны.

---

## 2. Выполненные изменения

1. **`parseAngleUnitArg`** (новый helper рядом с `parseLengthUnitArg` в `src/cad/mcp_dispatcher.ts`), в паритете с Rust `physics.rs`:
   - `undefined` / `null` → `'deg'`;
   - любой нестроковый JSON-тип (массив, число, булево, объект) → `INVALID_ARGUMENT: 'angle_unit' must be a string ('deg' or 'rad'), got <type>`;
   - строка обрезается и приводится к нижнему регистру; `deg|degree|degrees` → `'deg'`, `rad|radian|radians` → `'rad'`;
   - пустые/пробельные и неизвестные строки → `INVALID_ARGUMENT: Unsupported angle_unit '<значение>'. Supported: deg, rad`.
2. `case 'sweep_joint'` использует `parseAngleUnitArg(params.angle_unit)` вместо `String(...)`; в ответе (`angle_unit`, `joint_coordinate_unit`) всегда каноническое `'deg'` / `'rad'`.
3. **Документация**: строка `angle_unit` в разделе `sweep_joint` (§40) [`docs/MCP_API_REFERENCE.md`](../MCP_API_REFERENCE.md) дополнена правилами валидации (алиасы, регистр, отказ для нестроковых/пустых значений).
4. **Тест** `verifies P5-T128: TS sweep_joint strictly validates string angle_unit in parity with Rust physics.rs` ([`src/cad/cad_engine.test.ts`](../../src/cad/cad_engine.test.ts)):
   - 12 невалидных значений (`['deg']`, `['rad']`, `123`, `0`, `true`, `false`, `{}`, `{unit:'deg'}`, `''`, `'   '`, `'grad'`, `'turns'`) отклоняются с `INVALID_ARGUMENT ... angle_unit`;
   - `null` / `undefined` → `'deg'`; `'DEG'`, `' degrees '`, `'Degree'`, `'rad'`, `' RAD '`, `'radians'`, `'radian'` нормализуются в канонические единицы;
   - сканирование `0..30°` и `0..π/6 rad` даёт согласованные конечные значения координаты шарнира.

---

## 3. Новые проблемы

- **`P5-T139`**: остальные аргументы TS `sweep_joint` разбираются мягко (`String(params.joint_id || '')`, `Number(params.from/to/steps)`, `Boolean(params.ignore_adjacent)`, `params.part_ids.map(String)`), и умолчание `ignore_adjacent` в TS (`true`) расходится с Rust `physics.rs` и `docs/MCP_API_REFERENCE.md` (`false`): `ignore_adjacent: "false"` в TS превращается в `true`, а `from: "abc"` — в `NaN`.

---

## 4. Верификация

См. итоговые цифры в заголовке [`TASKS.md`](../../TASKS.md) и в `CHANGELOG.md`:

- `npm test` (все **17** TS-сьютов, включая проверку ссылок `TASKS.md`): **225/225 PASS** (`0 failed`);
- `npm run lint` (`tsc --noEmit`): **0** ошибок;
- `npm run build` (`vite build`): **PASS**;
- Rust-код не менялся (`cargo`-прогоны не требуются).
