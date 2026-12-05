# Отчёт о выполнении задачи P5-T68: Обработка отсутствующих файлов `/qa/artifacts/*.png` (`onError`-фолбэк) в карточке «Эталонные рендеры Windows WGPU» (`src/components/CadRightSidebar.tsx`)

**Статус:** ✅ ВЫПОЛНЕНО  
**Дата:** 06.12.2026  
**Компоненты:** `src/components/CadRightSidebar.tsx`, `src/cad/__tests__/ui_formatters.test.ts`

---

## 1. Контекст и постановка проблемы

При визуальной браузерной проверке `P5-T42` (`Playwright Chromium 1440×900`, вкладка `Оптимизатор` → `Эталоны`) было выявлено, что в карточке «Эталонные рендеры Windows WGPU» компонента `CadRightSidebar` тег `<img src="/qa/artifacts/...">` отображал системную иконку сломанного изображения, когда каталог `qa/artifacts/` отсутствует локально (при отсутствии предварительного локального прогона Windows WGPU QA сервер `server.ts` возвращает строгий `HTTP 404`, согласно `P5-T87`).

---

## 2. Выполненные изменения

1. **Выделенный компонент `QaArtifactPreview` и `onError`-фолбэк в `src/components/CadRightSidebar.tsx`**:
   - Добавлено состояние `const [imgError, setImgError] = useState(false)` и сброс `useEffect(() => { setImgError(false); }, [artifactImgUrl])` при переключении эталонной детали или шейдер-режима (`shaded`, `wireframe`, `normals`, `backfaces`, `boundary_edges`).
   - Вынесен и экспортирован компонент `QaArtifactPreview`, который при `imgError === false` рендерит `<img key={artifactImgUrl} src={artifactImgUrl} ... onError={onImageError} onLoad={onImageLoad} />`, а при ошибке загрузки (`imgError === true`) заменяет `<img>` на инженерную заглушку `[data-testid="qa-artifact-fallback"]` с текстом «Эталонный PNG не найден», путём `/qa/artifacts/<id>_<mode>.png` и подсказкой генерации эталонов (`MCP_CAD_QA_WRITE_REPO=1 cargo test -p mcp-cad-server --test qa_wide_scan`).
2. **Автотесты (`src/cad/__tests__/ui_formatters.test.ts`)**:
   - Добавлен тест `P5-T68: QaArtifactPreview renders <img> when available and clean fallback without broken img on error`, проверяющий через `react-dom/server` (`renderToStaticMarkup`) как отображение `<img src="/qa/artifacts/...">` при наличии ресурса, так и рендер fallback-блока без `<img>` при ошибке, а также контрактную связь состояния `imgError` и `useEffect([artifactImgUrl])` в `CadRightSidebar.tsx`.

---

## 3. Выявленные сопутствующие проблемы

Новых проблем в скоупе и смежных модулях не выявлено.

---

## 4. Верификация

- `npx --yes tsx --test src/cad/__tests__/ui_formatters.test.ts src/cad/__tests__/dag_inspector.test.ts`: **17/17 PASS** (`0 failed`).
- `npm test`: **170/174 PASS** (сохраняются только 4 предсуществующих падения в `src/cad/cad_engine.test.ts` из-за незакрытой задачи `P5-T105`; новых падений `0`).
- `npm run lint` (`tsc --noEmit`): **0** ошибок в изменённых файлах (`src/components/CadRightSidebar.tsx`, `src/cad/__tests__/ui_formatters.test.ts`; сохраняются 2 предсуществующие ошибки в `src/cad/__tests__/rust_scene_sync.test.ts:1239,1302`, заведённые как `P5-T106`).
- `npm run build` (`vite build`): **PASS** (`0` ошибок).
- **Живая браузерная верификация** (`http://localhost:3000/?view=studio`, `1440×900`, вкладка `Оптимизатор` → `Эталоны`):
  - При `404` на `/qa/artifacts/spur_gear_hub_keyway_shaded.png`, переключении на режим `wireframe` (`/qa/artifacts/spur_gear_hub_keyway_wireframe.png`) и смене модели на `wheel_rim` (`/qa/artifacts/wheel_rim_5spoke_wireframe.png`) отображается чистый fallback-блок `[data-testid="qa-artifact-fallback"]` без сломанных `<img>` (`0` элементов `<img>` в карточке), без обрезания текста/иконки и с `0` ошибок консоли браузера.
