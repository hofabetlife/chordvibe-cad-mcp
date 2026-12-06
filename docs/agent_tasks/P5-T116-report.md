# Отчёт о выполнении задачи P5-T116: Бесколлизионная генерация `id` пользовательского материала в `handleDefineMaterialSubmit` (`src/components/CadLeftSidebar.tsx`)

**Статус:** ✅ ВЫПОЛНЕНО  
**Дата:** 06.12.2026  
**Компоненты:** `src/components/CadLeftSidebar.tsx`, `src/cad/__tests__/ui_formatters.test.ts`

---

## 1. Контекст и постановка проблемы

При работе над `CadLeftSidebar.tsx` в ходе `P5-T77` было выявлено, что обработчик `handleDefineMaterialSubmit` (`src/components/CadLeftSidebar.tsx:439-443`) формировал идентификатор пользовательского материала как:
`` `custom_${newMatName.toLowerCase().replace(/[^a-z0-9]+/g, '_')}_${Date.now().toString().slice(-3)}` ``.

Такой способ имел три дефекта:
1. Не проверял существующий список `materials` в рабочей области.
2. Использовал только 3 младшие цифры миллисекунд (`Date.now().toString().slice(-3)`), что создавало риск коллизий при быстром повторном создании материалов.
3. Схлопывал не-ASCII названия (например, `"Свой сплав"`) в `custom___123`.

---

## 2. Выполненные изменения

1. **Бесколлизионная генерация ID и транслитерация в `src/components/CadLeftSidebar.tsx`**:
   - Добавлена экспортируемая функция `slugifyMaterialName(name)`:
     - выполняет транслитерацию кириллицы в читаемый ASCII-slug (до `NFKD`-нормализации, чтобы `й`/`ё`/`ї` не теряли диакритику) и `NFKD`-нормализацию латинских диакритических символов с последующим приведением к нижнему регистру;
     - заменяет последовательности не-ASCII-алфавитных символов на `_`, обрезает крайние `_` и возвращает детерминированный фолбэк `'alloy'`, если после очистки строка пуста (например, `"!!!"`, `"   "`, `"合金"`).
   - Добавлена экспортируемая функция `generateUniqueCustomMaterialId(name, existingMaterials)`:
     - формирует базовый ID `custom_<slug>` и проверяет множество существующих идентификаторов `materials` (регистронезависимо);
     - при совпадении подбирает суффиксы `_2`, `_3`, ... до первого свободного идентификатора.
   - Вынесена экспортируемая функция `buildCustomMaterialSpec(draft)`:
     - нормализует пустое/пробельное имя к `'Свой сплав'`, генерирует уникальный `id` через `generateUniqueCustomMaterialId`, безопасно проверяет `Number.isFinite` перед клампированием параметров (`density`, `youngsModulus`, `poissonsRatio`, `yieldStrength`) и вычисляет нелинейные параметры Фазы 5 через `deriveNonlinearMaterialDefaults`.
   - `handleDefineMaterialSubmit` переведён на вызов `buildCustomMaterialSpec(...)`.

2. **Unit-тесты (`src/cad/__tests__/ui_formatters.test.ts`)**:
   - Добавлен тест `P5-T116: CadLeftSidebar custom material ID generation transliterates non-ASCII names and avoids collisions`, проверяющий:
     - `slugifyMaterialName` на ASCII (`'Inconel 718'`), кириллице (`'Свой сплав'` → `'svoy_splav'`, `'Титан ВТ6'` → `'titan_vt6'`), латинской диакритике (`'Acier Trempé №1'` → `'acier_trempe_no1'`) и фолбэках (`'!!!'`, `'   '`, `'合金'` → `'alloy'`);
     - `generateUniqueCustomMaterialId` на конфликтах с существующими и разнорегистровыми ID (`CUSTOM_INCONEL_718_2` → `custom_inconel_718_3`);
     - 30 последовательных созданий в `buildCustomMaterialSpec` без единой коллизии и без паттернов `custom___*`;
     - фолбэк имени при пробельном вводе и защиту от `NaN`/выхода за границы;
     - отсутствие устаревшего `Date.now().toString().slice(-3)` в `src/components/CadLeftSidebar.tsx`.

---

## 3. Новые проблемы

Новых проблем вне скоупа текущей задачи при выполнении `P5-T116` не обнаружено.

---

## 4. Верификация

- `npx --yes tsx --test src/cad/__tests__/ui_formatters.test.ts`: **13/13 PASS** (`0 failed`).
- `npm test` (все 15 TS-сьютов из `package.json`): **200/200 PASS** (`0 failed`, 100% PASS).
- `npm run lint` (`tsc --noEmit`): **0** ошибок во всём проекте.
- `npm run build` (`vite build`): **PASS** (`0` ошибок).
