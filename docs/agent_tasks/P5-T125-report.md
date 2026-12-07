# Отчёт о выполнении задачи P5-T125: Строгий парсинг базовых физических параметров (`density`, `youngs_modulus_*`, `poissons_ratio`, `yield_strength_*`) в TS `normalizeMaterialSpec` / `define_material`

**Статус:** ✅ ВЫПОЛНЕНО  
**Дата:** 07.12.2026  
**Компоненты:** `src/cad/materials.ts`, `src/cad/mcp_dispatcher.ts`, `src/cad/cad_engine.test.ts`

---

## 1. Контекст и постановка проблемы

В `P5-T108` опциональные параметры Фазы 5 (`ultimate_strength_*`, `hardening_modulus_*`, `fracture_*`, `friction_coeff`) были переведены на строгий парсер `parseStrictFiniteNumber` с проверкой всех ненулевых алиасов. Базовые физические поля остались на мягком приведении:

- `normalizeMaterialSpec` ([`src/cad/materials.ts`](../../src/cad/materials.ts)) использовал `Number(raw.density ?? raw.density_kg_m3 ?? 7850)` и цепочки `!= null ? Number(...)` для `youngs_modulus_*`, `poissons_ratio`, `yield_strength_*`;
- `define_material` ([`src/cad/mcp_dispatcher.ts`](../../src/cad/mcp_dispatcher.ts)) делал то же самое: `Number(params.density_kg_m3 ?? params.density ?? 7850)` и т.д.

Следствия: `density_kg_m3: true` превращался в `1 кг/м³`, `yield_strength_mpa: true` — в `1 МПа`, пустая строка — в `0` (а пробельная строка `'   '` для `poissons_ratio` — в `0`), и такие значения проходили проверку `> 0`; затенённые алиасы с невалидным типом (`youngs_modulus_pa: 200e9, youngs_modulus_gpa: "bad"`) молча игнорировались из-за короткого замыкания `??`.

---

## 2. Выполненные изменения

1. **[`src/cad/materials.ts`](../../src/cad/materials.ts)** — хелперы `parseStrictFiniteNumber` и `resolveOptionalStrictNumberGroup` перенесены в начало `normalizeMaterialSpec`; через них теперь разрешаются и базовые параметры:
   - `density` ← `density`, `density_kg_m3` (по умолчанию `7850`);
   - `youngsModulus` ← `youngsModulus`, `youngs_modulus_pa`, `young_modulus_pa`, `youngs_modulus_gpa·1e9`, `young_modulus_gpa·1e9` (по умолчанию `205e9`);
   - `poissonsRatio` ← `poissonsRatio`, `poissons_ratio`, `poisson_ratio` (по умолчанию `0.29`);
   - `yieldStrength` ← `yieldStrength`, `yield_strength_pa`, `yield_strength_mpa·1e6` (по умолчанию `250e6`).
   Прежний приоритет алиасов сохранён; любой ненулевой невалидный алиас (булево, пустая/пробельная/нечисловая строка, объект, массив, `NaN`, `±Infinity`) даёт `NaN`, который отклоняется `validateMaterialSpec` / `assertValidMaterialSpec`. Числовые строки (`'70'`) по-прежнему принимаются, как и для полей Фазы 5.
2. **[`src/cad/mcp_dispatcher.ts`](../../src/cad/mcp_dispatcher.ts)** — в `define_material` добавлен локальный строгий резолвер `resolveStrictMaterialNumber`: все ненулевые алиасы проверяются до применения приоритета (`density_kg_m3` > `density`; `youngs_modulus_pa` > `young_modulus_pa` > `youngs_modulus_gpa` > `young_modulus_gpa`; `poissons_ratio` > `poisson_ratio`; `yield_strength_pa` > `yield_strength_mpa`), невалидное значение отклоняется с `INVALID_ARGUMENT: Invalid '<ключ>': must be a finite number` до изменения состояния. Проверка положительности (`define_material requires positive density, youngs_modulus, and yield_strength`) сохранена.
3. **[`src/cad/cad_engine.test.ts`](../../src/cad/cad_engine.test.ts)**:
   - добавлен регрессионный тест `verifies P5-T125: normalizeMaterialSpec and define_material strictly parse base physical parameters (...)` — все 13 алиасов в `normalizeMaterialSpec` × 9 невалидных токенов, 5 затенённых комбинаций, числовые строки, приоритет алиасов и фолбэк `null`; все 10 ключей `define_material` × 8 невалидных токенов (без изменения `state.materials`) и успешный вызов с проверкой приоритетов;
   - тест `verifies P5-T31` обновлён: `youngs_modulus_pa: NaN` теперь отклоняется с явным именем поля (`Invalid 'youngs_modulus_pa': must be a finite number`) вместо общего сообщения о положительности.
4. Обновлены `TASKS.md`, `CHANGELOG.md`, `README.md` и `PROJECT_CONTEXT.md` (§7.3). `docs/MCP_API_REFERENCE.md` описывает Rust-контракт `define_material` и не менялся.

---

## 3. Новые проблемы

- **`P5-T135`**: PBR-поля материала в TS (`colorHex`/`color_hex`, `roughness`, `metalness`, `category`) в `normalizeMaterialSpec` / `define_material` приводятся мягко (`String(...)`, `Number(...)`, приведение типа `category`) и не проверяются `validateMaterialSpec`: `color_hex: 123` сохраняется как `"123"`, `roughness: true` — как `1`, `roughness: 'abc'` — как `NaN`.
- **`P5-T136`**: Rust `define_material` (`crates/mcp-cad-server/src/tools/cad.rs`) читает `young_modulus_gpa`, `poisson_ratio`, `yield_strength_mpa`, `density_kg_m3` и `id` через `.and_then(|v| v.as_f64()/as_str()).ok_or_else(Missing ...)`, поэтому значение неверного JSON-типа (`density_kg_m3: "7850"`, `true`) отклоняется с вводящим в заблуждение сообщением `Missing required argument '...'` вместо `Invalid '...'`.

---

## 4. Верификация

- `npx tsx --test src/cad/cad_engine.test.ts`: **94/94 PASS** (без исправления новый тест — **FAIL**).
- `npm test` (все **17** TS-сьютов из `package.json`): **224/224 PASS** (`0 failed`).
- `npm run lint` (`tsc --noEmit`): **0** ошибок.
- `npm run build` (`vite build`): **PASS**.
- Rust-код не менялся; Rust-тесты и `clippy` не перезапускались (статус по `P5-T124`).
