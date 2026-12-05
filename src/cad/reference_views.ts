export type ReferenceViewSlot =
  | 'front'
  | 'right'
  | 'left'
  | 'top'
  | 'back'
  | 'isometric';

export type ReferenceUploadMode = 'single' | 'multi';

export interface ReferenceImageEntry {
  id: string;
  slot: ReferenceViewSlot | 'single';
  name: string;
  dataUrl: string;
  width: number;
  height: number;
  updatedAt: number;
}

export interface ReferenceViewsState {
  mode: ReferenceUploadMode;
  enabled: boolean;
  showOverlayInViewport: boolean;
  single: ReferenceImageEntry | null;
  views: Partial<Record<ReferenceViewSlot, ReferenceImageEntry>>;
}

export interface ReferenceViewSlotMeta {
  slot: ReferenceViewSlot;
  labelRu: string;
  shortRu: string;
  labelEn: string;
  cameraPreset: ReferenceViewSlot;
  orthoView: 'front' | 'right' | 'top' | 'perspective';
}

export const REFERENCE_VIEW_SLOTS: readonly ReferenceViewSlotMeta[] = [
  {
    slot: 'front',
    labelRu: 'Спереди (Front)',
    shortRu: 'Спереди',
    labelEn: 'Front',
    cameraPreset: 'front',
    orthoView: 'front',
  },
  {
    slot: 'right',
    labelRu: 'Сбоку / Справа (Side)',
    shortRu: 'Сбоку',
    labelEn: 'Side / Right',
    cameraPreset: 'right',
    orthoView: 'right',
  },
  {
    slot: 'left',
    labelRu: 'Слева (Left Side)',
    shortRu: 'Слева',
    labelEn: 'Left',
    cameraPreset: 'left',
    orthoView: 'right',
  },
  {
    slot: 'top',
    labelRu: 'Сверху (Top)',
    shortRu: 'Сверху',
    labelEn: 'Top',
    cameraPreset: 'top',
    orthoView: 'top',
  },
  {
    slot: 'back',
    labelRu: 'Сзади (Back)',
    shortRu: 'Сзади',
    labelEn: 'Back',
    cameraPreset: 'back',
    orthoView: 'front',
  },
  {
    slot: 'isometric',
    labelRu: 'Изометрия / Общий (3D)',
    shortRu: 'Изометрия',
    labelEn: 'Isometric',
    cameraPreset: 'isometric',
    orthoView: 'perspective',
  },
] as const;

export function getReferenceSlotLabelRu(slot: ReferenceViewSlot | 'single'): string {
  if (slot === 'single') return 'Универсальный референс';
  const found = REFERENCE_VIEW_SLOTS.find((s) => s.slot === slot);
  return found ? found.shortRu : slot;
}

export function createDefaultReferenceViewsState(): ReferenceViewsState {
  return {
    mode: 'single',
    enabled: true,
    showOverlayInViewport: false,
    single: null,
    views: {},
  };
}

export function countLoadedReferenceImages(state: ReferenceViewsState): number {
  if (!state) return 0;
  if (state.mode === 'single') {
    return state.single ? 1 : Object.keys(state.views).length;
  }
  const viewCount = Object.values(state.views).filter(Boolean).length;
  return viewCount > 0 ? viewCount : state.single ? 1 : 0;
}

/**
 * Auto-detects a reference view slot from a filename (supports Russian & English terms).
 */
export function detectViewSlotFromFilename(filename: string): ReferenceViewSlot | null {
  if (!filename) return null;
  const base = filename
    .toLowerCase()
    .replace(/\.[a-z0-9]+$/i, '')
    .trim();

  // Check Left before generic Side
  if (/(^|[\s_\-.])(left|слева|левый|левая|бок_л)([\s_\-.]|$)/i.test(base) || base.includes('слева') || base.includes('left')) {
    return 'left';
  }
  // Side / Right ("вид сбоку", "сбоку", "справа", "side", "right", "profile")
  if (
    /(^|[\s_\-.])(side|right|profile|сбоку|справа|профиль|боковой|бок)([\s_\-.]|$)/i.test(base) ||
    base.includes('сбоку') ||
    base.includes('справа') ||
    base.includes('профиль') ||
    base.includes('side') ||
    base.includes('right')
  ) {
    return 'right';
  }
  // Front ("спереди", "фасад", "анфас", "front")
  if (
    /(^|[\s_\-.])(front|спереди|фасад|анфас|лицо|перед)([\s_\-.]|$)/i.test(base) ||
    base.includes('спереди') ||
    base.includes('анфас') ||
    base.includes('front')
  ) {
    return 'front';
  }
  // Top ("сверху", "верх", "top")
  if (
    /(^|[\s_\-.])(top|up|plan|сверху|верх)([\s_\-.]|$)/i.test(base) ||
    base.includes('сверху') ||
    base.includes('top')
  ) {
    return 'top';
  }
  // Back ("сзади", "зад", "спина", "back", "rear")
  if (
    /(^|[\s_\-.])(back|rear|сзади|спина|задний|зад)([\s_\-.]|$)/i.test(base) ||
    base.includes('сзади') ||
    base.includes('back') ||
    base.includes('rear')
  ) {
    return 'back';
  }
  // Isometric ("изометрия", "общий", "iso", "3d")
  if (
    /(^|[\s_\-.])(iso|isometric|3d|persp|perspective|изометрия|общий)([\s_\-.]|$)/i.test(base) ||
    base.includes('изометрия') ||
    base.includes('isometric')
  ) {
    return 'isometric';
  }

  return null;
}

export interface ResolveViewSlotInput {
  cameraPreset?: string | null;
  view?: string | null;
  cameraAzimuthDeg?: number | null;
  cameraElevationDeg?: number | null;
  activeViewportView?: string | null;
}

function parseExplicitViewString(raw?: string | null): {
  slot: ReferenceViewSlot;
  isGenericSide: boolean;
} | null {
  if (!raw || typeof raw !== 'string') return null;
  const v = raw.trim().toLowerCase();
  if (!v) return null;

  if (v === 'front' || v === 'спереди' || v === 'xz' || v === '-y' || v === 'анфас') {
    return { slot: 'front', isGenericSide: false };
  }
  if (v === 'side' || v === 'profile' || v === 'сбоку' || v === 'профиль' || v === 'бок') {
    return { slot: 'right', isGenericSide: true };
  }
  if (v === 'right' || v === 'справа' || v === 'yz' || v === '+x' || v === 'x') {
    return { slot: 'right', isGenericSide: false };
  }
  if (v === 'left' || v === 'слева' || v === '-x') {
    return { slot: 'left', isGenericSide: false };
  }
  if (v === 'top' || v === 'up' || v === 'сверху' || v === 'xy' || v === '+z' || v === 'z') {
    return { slot: 'top', isGenericSide: false };
  }
  if (v === 'back' || v === 'rear' || v === 'сзади' || v === '+y') {
    return { slot: 'back', isGenericSide: false };
  }
  if (
    v === 'isometric' ||
    v === 'iso' ||
    v === 'perspective' ||
    v === 'persp' ||
    v === '3d' ||
    v === 'общий'
  ) {
    return { slot: 'isometric', isGenericSide: false };
  }
  return null;
}

function normalizeAngleDeg(deg: number): number {
  let a = ((deg % 360) + 360) % 360;
  if (a > 180) a -= 360;
  return a;
}

/**
 * Resolves which view slot is being requested by a CAD capture call.
 */
export function resolveRequestedViewSlot(input: ResolveViewSlotInput = {}): ReferenceViewSlot {
  // 1. Explicit camera_preset or view parameter takes highest priority
  const fromPreset = parseExplicitViewString(input.cameraPreset);
  if (fromPreset) return fromPreset.slot;

  const fromView = parseExplicitViewString(input.view);
  if (fromView) return fromView.slot;

  // 2. Explicit camera azimuth / elevation angles if provided
  if (
    typeof input.cameraAzimuthDeg === 'number' &&
    Number.isFinite(input.cameraAzimuthDeg)
  ) {
    const el =
      typeof input.cameraElevationDeg === 'number' &&
      Number.isFinite(input.cameraElevationDeg)
        ? input.cameraElevationDeg
        : 0;

    if (el >= 65) {
      return 'top';
    }
    if (Math.abs(el) <= 28) {
      const az = normalizeAngleDeg(input.cameraAzimuthDeg);
      if (Math.abs(az) <= 30) return 'right';
      if (Math.abs(az - -90) <= 30) return 'front';
      if (Math.abs(Math.abs(az) - 180) <= 30) return 'left';
      if (Math.abs(az - 90) <= 30) return 'back';
    }
  } else if (
    typeof input.cameraElevationDeg === 'number' &&
    Number.isFinite(input.cameraElevationDeg) &&
    input.cameraElevationDeg >= 65
  ) {
    return 'top';
  }

  // 3. Active viewport orientation if available
  const fromActive = parseExplicitViewString(input.activeViewportView);
  if (fromActive) return fromActive.slot;

  return 'isometric';
}

export interface SelectedReferenceResult {
  entry: ReferenceImageEntry;
  matchedSlot: ReferenceViewSlot | 'single';
  requestedSlot: ReferenceViewSlot;
}

/**
 * Selects the appropriate user-uploaded reference image for a CAD frame request.
 *
 * Rules:
 * - If disabled or no references exist, returns null.
 * - If a specific view is requested (e.g. side view 'right'/'side', 'front', 'top', 'left', 'back'):
 *   - First checks if the user added that exact view in `state.views[requestedSlot]`.
 *   - If side view ('right' or generic 'side') is requested and `views.right` is empty,
 *     checks `views.left` when in multi mode or when generic side was requested.
 *   - In 'single' mode, falls back to `state.single` (the universal reference image).
 *   - In 'multi' mode, only attaches if the requested view exists (or if 'isometric' is requested
 *     and `views.isometric` or `single` exists).
 */
export function selectReferenceForCapture(
  state: ReferenceViewsState | null | undefined,
  requestedInput?: ResolveViewSlotInput | ReferenceViewSlot | string
): SelectedReferenceResult | null {
  if (!state || !state.enabled) return null;

  const normalizedInput: ResolveViewSlotInput =
    typeof requestedInput === 'string'
      ? { cameraPreset: requestedInput, view: requestedInput }
      : requestedInput ?? {};

  const requestedSlot = resolveRequestedViewSlot(normalizedInput);

  const explicitPreset =
    parseExplicitViewString(normalizedInput.cameraPreset) ??
    parseExplicitViewString(normalizedInput.view) ??
    parseExplicitViewString(normalizedInput.activeViewportView);

  if (state.mode === 'single') {
    // Even in 'single' mode, if a specific view slot matches and single is empty (or view slot was also populated), check appropriately:
    if (state.single) {
      return {
        entry: state.single,
        matchedSlot: 'single',
        requestedSlot,
      };
    }
    const exactInSingle = state.views[requestedSlot];
    if (exactInSingle) {
      return {
        entry: exactInSingle,
        matchedSlot: requestedSlot,
        requestedSlot,
      };
    }
    return null;
  }

  // Multi-view mode ('multi')
  const exactMatch = state.views[requestedSlot];
  if (exactMatch) {
    return {
      entry: exactMatch,
      matchedSlot: requestedSlot,
      requestedSlot,
    };
  }

  // Side view fallback: if "вид сбоку" (right/side) is requested and user placed their side photo in 'left' (or vice versa for generic 'side')
  if (requestedSlot === 'right' && state.views.left) {
    const isExplicitRightOnly =
      explicitPreset &&
      !explicitPreset.isGenericSide &&
      (normalizedInput.cameraPreset?.toLowerCase() === 'right' ||
        normalizedInput.view?.toLowerCase() === 'right') &&
      Boolean(state.views.right);
    if (!isExplicitRightOnly) {
      return {
        entry: state.views.left,
        matchedSlot: 'left',
        requestedSlot,
      };
    }
  }

  // If isometric / general 3D view is requested in multi mode:
  if (requestedSlot === 'isometric') {
    if (state.single) {
      return {
        entry: state.single,
        matchedSlot: 'single',
        requestedSlot,
      };
    }
    // If only one reference view was uploaded in multi-mode, or front/right exists for general overview:
    const candidateSlots: ReferenceViewSlot[] = ['front', 'right', 'left', 'top', 'back'];
    const loadedEntries = candidateSlots
      .map((slot) => ({ slot, entry: state.views[slot] }))
      .filter((item): item is { slot: ReferenceViewSlot; entry: ReferenceImageEntry } =>
        Boolean(item.entry)
      );
    if (loadedEntries.length === 1) {
      return {
        entry: loadedEntries[0].entry,
        matchedSlot: loadedEntries[0].slot,
        requestedSlot,
      };
    }
  }

  return null;
}

export interface IncomingReferenceFile {
  name: string;
  dataUrl: string;
  width: number;
  height: number;
}

const MULTI_SLOT_ASSIGN_ORDER: readonly ReferenceViewSlot[] = [
  'front',
  'right',
  'top',
  'left',
  'back',
  'isometric',
];

/**
 * Pure helper to assign one or multiple uploaded/dropped images into `ReferenceViewsState`.
 */
export function assignDroppedImagesToReferenceState(
  prevState: ReferenceViewsState,
  files: IncomingReferenceFile[],
  options: {
    targetSlot?: ReferenceViewSlot | 'single' | 'auto';
    activeViewportView?: string | null;
    now?: number;
  } = {}
): ReferenceViewsState {
  if (!files || files.length === 0) return prevState;
  const now = options.now ?? Date.now();
  const targetSlot = options.targetSlot ?? 'auto';

  const makeEntry = (
    file: IncomingReferenceFile,
    slot: ReferenceViewSlot | 'single',
    idx: number
  ): ReferenceImageEntry => ({
    id: `ref_${slot}_${now}_${idx}`,
    slot,
    name: file.name || `${slot}.png`,
    dataUrl: file.dataUrl,
    width: Math.max(1, file.width || 512),
    height: Math.max(1, file.height || 512),
    updatedAt: now,
  });

  // Explicit single slot assignment
  if (targetSlot === 'single') {
    const first = files[0];
    return {
      ...prevState,
      mode: 'single',
      enabled: true,
      single: makeEntry(first, 'single', 0),
    };
  }

  // Explicit view slot assignment (e.g. dropped directly onto "Сбоку" slot)
  if (targetSlot !== 'auto') {
    const first = files[0];
    return {
      ...prevState,
      mode: 'multi',
      enabled: true,
      views: {
        ...prevState.views,
        [targetSlot]: makeEntry(first, targetSlot, 0),
      },
    };
  }

  // Auto assignment when 1 file is dropped
  if (files.length === 1) {
    const file = files[0];
    const detectedSlot = detectViewSlotFromFilename(file.name);

    if (prevState.mode === 'multi') {
      // In multi mode: use filename detection, or active viewport ortho view, or first empty slot
      const activeOrtho = parseExplicitViewString(options.activeViewportView);
      const chosenSlot: ReferenceViewSlot =
        detectedSlot ??
        (activeOrtho && activeOrtho.slot !== 'isometric' ? activeOrtho.slot : null) ??
        MULTI_SLOT_ASSIGN_ORDER.find((s) => !prevState.views[s]) ??
        'front';

      return {
        ...prevState,
        mode: 'multi',
        enabled: true,
        views: {
          ...prevState.views,
          [chosenSlot]: makeEntry(file, chosenSlot, 0),
        },
      };
    }

    // In 'single' mode with 1 dropped file:
    // If filename explicitly names a specific view (e.g. "сбоку.png" or "side.png") AND there's already a single image or view image, switch to multi!
    const hasExistingSingleOrViews =
      Boolean(prevState.single) || Object.values(prevState.views).some(Boolean);

    if (detectedSlot && hasExistingSingleOrViews) {
      const nextViews = { ...prevState.views };
      // Preserve previous single image as 'front' if no front view existed yet and detectedSlot !== 'front'
      if (prevState.single && Object.keys(nextViews).length === 0) {
        const prevDetected = detectViewSlotFromFilename(prevState.single.name) ?? 'front';
        const fallbackPrevSlot = prevDetected === detectedSlot ? 'front' : prevDetected;
        nextViews[fallbackPrevSlot] = {
          ...prevState.single,
          slot: fallbackPrevSlot,
        };
      }
      nextViews[detectedSlot] = makeEntry(file, detectedSlot, 0);
      return {
        ...prevState,
        mode: 'multi',
        enabled: true,
        views: nextViews,
      };
    }

    // Otherwise store as the single image (and if detectedSlot is present, also populate that view slot so switching to 'multi' later already has it)
    const singleEntry = makeEntry(file, 'single', 0);
    const nextViews = detectedSlot
      ? {
          ...prevState.views,
          [detectedSlot]: makeEntry(file, detectedSlot, 0),
        }
      : prevState.views;

    return {
      ...prevState,
      mode: 'single',
      enabled: true,
      single: singleEntry,
      views: nextViews,
    };
  }

  // Multiple files dropped at once -> automatically switch to 'multi' mode
  const nextViews: Partial<Record<ReferenceViewSlot, ReferenceImageEntry>> = {
    ...prevState.views,
  };
  const assignedInThisBatch = new Set<ReferenceViewSlot>();
  const unassignedFiles: Array<{ file: IncomingReferenceFile; index: number }> = [];

  files.forEach((file, index) => {
    const detected = detectViewSlotFromFilename(file.name);
    if (detected && !assignedInThisBatch.has(detected)) {
      nextViews[detected] = makeEntry(file, detected, index);
      assignedInThisBatch.add(detected);
    } else {
      unassignedFiles.push({ file, index });
    }
  });

  for (const { file, index } of unassignedFiles) {
    const freeSlot =
      MULTI_SLOT_ASSIGN_ORDER.find(
        (s) => !assignedInThisBatch.has(s) && !nextViews[s]
      ) ??
      MULTI_SLOT_ASSIGN_ORDER.find((s) => !assignedInThisBatch.has(s)) ??
      'isometric';

    nextViews[freeSlot] = makeEntry(file, freeSlot, index);
    assignedInThisBatch.add(freeSlot);
  }

  return {
    ...prevState,
    mode: 'multi',
    enabled: true,
    views: nextViews,
  };
}

export interface SideBySideCompositeLayout {
  totalWidth: number;
  totalHeight: number;
  leftPanelWidth: number;
  dividerWidth: number;
  dividerX: number;
  refDrawX: number;
  refDrawY: number;
  refDrawWidth: number;
  refDrawHeight: number;
  cadDrawX: number;
  cadDrawY: number;
  cadDrawWidth: number;
  cadDrawHeight: number;
}

/**
 * Computes the side-by-side frame geometry where the reference image is placed on the LEFT
 * and the CAD sculpture render is placed on the RIGHT.
 */
export function computeSideBySideCompositeLayout(
  refWidth: number,
  refHeight: number,
  cadWidth: number,
  cadHeight: number,
  dividerWidth = 4
): SideBySideCompositeLayout {
  const safeCadW = Math.max(1, Math.round(cadWidth));
  const safeCadH = Math.max(1, Math.round(cadHeight));
  const safeRefW = Math.max(1, Math.round(refWidth));
  const safeRefH = Math.max(1, Math.round(refHeight));
  const safeDivider = Math.max(0, Math.round(dividerWidth));

  const totalHeight = safeCadH;
  const refAspect = safeRefW / safeRefH;

  // Target proportional width at full CAD height, clamped to keep balanced frame proportions
  const rawLeftWidth = Math.round(totalHeight * refAspect);
  const minLeftWidth = Math.max(1, Math.min(safeCadW, Math.round(totalHeight * 0.35)));
  const maxLeftWidth = Math.max(minLeftWidth, Math.round(safeCadW * 1.35));
  const leftPanelWidth = Math.max(minLeftWidth, Math.min(maxLeftWidth, rawLeftWidth));

  // Fit reference image inside (leftPanelWidth x totalHeight) preserving aspect ratio
  let refDrawWidth = leftPanelWidth;
  let refDrawHeight = Math.max(1, Math.round(refDrawWidth / refAspect));
  if (refDrawHeight > totalHeight) {
    refDrawHeight = totalHeight;
    refDrawWidth = Math.max(1, Math.round(refDrawHeight * refAspect));
  }

  const refDrawX = Math.floor((leftPanelWidth - refDrawWidth) / 2);
  const refDrawY = Math.floor((totalHeight - refDrawHeight) / 2);

  const dividerX = leftPanelWidth;
  const cadDrawX = leftPanelWidth + safeDivider;
  const cadDrawY = 0;
  const totalWidth = cadDrawX + safeCadW;

  return {
    totalWidth,
    totalHeight,
    leftPanelWidth,
    dividerWidth: safeDivider,
    dividerX,
    refDrawX,
    refDrawY,
    refDrawWidth,
    refDrawHeight,
    cadDrawX,
    cadDrawY,
    cadDrawWidth: safeCadW,
    cadDrawHeight: safeCadH,
  };
}

export interface RgbaBuffer {
  width: number;
  height: number;
  data: Uint8Array | Uint8ClampedArray;
}

/**
 * Pure RGBA pixel buffer stitcher: places `refImg` on the LEFT and `cadImg` on the RIGHT.
 * Completely independent of browser DOM APIs so it can be unit-tested in Node.js.
 */
export function stitchReferenceAndCadBuffersLeftToRight(
  refImg: RgbaBuffer,
  cadImg: RgbaBuffer,
  options: {
    dividerWidth?: number;
    bgRgba?: [number, number, number, number];
    dividerRgba?: [number, number, number, number];
  } = {}
): RgbaBuffer {
  const layout = computeSideBySideCompositeLayout(
    refImg.width,
    refImg.height,
    cadImg.width,
    cadImg.height,
    options.dividerWidth ?? 4
  );

  const bg = options.bgRgba ?? [24, 27, 34, 255];
  const div = options.dividerRgba ?? [56, 189, 248, 255];

  const out = new Uint8Array(layout.totalWidth * layout.totalHeight * 4);

  // Fill background
  for (let i = 0; i < out.length; i += 4) {
    out[i] = bg[0];
    out[i + 1] = bg[1];
    out[i + 2] = bg[2];
    out[i + 3] = bg[3];
  }

  // 1. Draw scaled Reference Image on the LEFT
  for (let dy = 0; dy < layout.refDrawHeight; dy++) {
    const sy = Math.min(
      refImg.height - 1,
      Math.floor((dy * refImg.height) / Math.max(1, layout.refDrawHeight))
    );
    const outY = layout.refDrawY + dy;
    if (outY < 0 || outY >= layout.totalHeight) continue;

    for (let dx = 0; dx < layout.refDrawWidth; dx++) {
      const sx = Math.min(
        refImg.width - 1,
        Math.floor((dx * refImg.width) / Math.max(1, layout.refDrawWidth))
      );
      const outX = layout.refDrawX + dx;
      if (outX < 0 || outX >= layout.leftPanelWidth) continue;

      const srcIdx = (sy * refImg.width + sx) * 4;
      const dstIdx = (outY * layout.totalWidth + outX) * 4;
      out[dstIdx] = refImg.data[srcIdx];
      out[dstIdx + 1] = refImg.data[srcIdx + 1];
      out[dstIdx + 2] = refImg.data[srcIdx + 2];
      out[dstIdx + 3] = refImg.data[srcIdx + 3];
    }
  }

  // 2. Draw vertical divider between Reference (left) and CAD Sculpture (right)
  for (let y = 0; y < layout.totalHeight; y++) {
    for (let dx = 0; dx < layout.dividerWidth; dx++) {
      const outX = layout.dividerX + dx;
      if (outX < 0 || outX >= layout.totalWidth) continue;
      const dstIdx = (y * layout.totalWidth + outX) * 4;
      out[dstIdx] = div[0];
      out[dstIdx + 1] = div[1];
      out[dstIdx + 2] = div[2];
      out[dstIdx + 3] = div[3];
    }
  }

  // 3. Draw CAD Sculpture Frame on the RIGHT
  for (let y = 0; y < layout.cadDrawHeight; y++) {
    const sy = Math.min(cadImg.height - 1, y);
    for (let x = 0; x < layout.cadDrawWidth; x++) {
      const sx = Math.min(cadImg.width - 1, x);
      const outX = layout.cadDrawX + x;
      const srcIdx = (sy * cadImg.width + sx) * 4;
      const dstIdx = (y * layout.totalWidth + outX) * 4;
      out[dstIdx] = cadImg.data[srcIdx];
      out[dstIdx + 1] = cadImg.data[srcIdx + 1];
      out[dstIdx + 2] = cadImg.data[srcIdx + 2];
      out[dstIdx + 3] = cadImg.data[srcIdx + 3];
    }
  }

  return {
    width: layout.totalWidth,
    height: layout.totalHeight,
    data: out,
  };
}

/**
 * Browser Canvas helper: synchronously stitches a decoded reference image (`HTMLImageElement | HTMLCanvasElement`)
 * on the LEFT of the captured CAD `<canvas>` and returns a PNG Data URL.
 */
export function compositeReferenceLeftOfCadCanvas(
  refSource: HTMLImageElement | HTMLCanvasElement,
  refWidth: number,
  refHeight: number,
  cadCanvas: HTMLCanvasElement,
  viewLabelRu?: string
): { dataUrl: string; width: number; height: number } {
  const cadW = Math.max(1, cadCanvas.width || cadCanvas.clientWidth || 800);
  const cadH = Math.max(1, cadCanvas.height || cadCanvas.clientHeight || 600);
  const layout = computeSideBySideCompositeLayout(refWidth, refHeight, cadW, cadH, 4);

  const outCanvas = document.createElement('canvas');
  outCanvas.width = layout.totalWidth;
  outCanvas.height = layout.totalHeight;

  const ctx = outCanvas.getContext('2d');
  if (!ctx) {
    return {
      dataUrl: cadCanvas.toDataURL('image/png'),
      width: cadW,
      height: cadH,
    };
  }

  // Dark studio background
  ctx.fillStyle = '#181b22';
  ctx.fillRect(0, 0, layout.totalWidth, layout.totalHeight);

  // 1. Draw Reference Image on the LEFT
  ctx.drawImage(
    refSource,
    layout.refDrawX,
    layout.refDrawY,
    layout.refDrawWidth,
    layout.refDrawHeight
  );

  // 2. Draw vertical divider line
  ctx.fillStyle = '#38bdf8';
  ctx.fillRect(layout.dividerX, 0, layout.dividerWidth, layout.totalHeight);

  // 3. Draw CAD Sculpture frame on the RIGHT
  ctx.drawImage(
    cadCanvas,
    layout.cadDrawX,
    layout.cadDrawY,
    layout.cadDrawWidth,
    layout.cadDrawHeight
  );

  // 4. Subtle top-left corner captions for clarity ("РЕФЕРЕНС: ..." on left, "CAD / СКУЛЬПТУРА" on right)
  const fontSize = Math.max(11, Math.min(16, Math.round(layout.totalHeight * 0.024)));
  ctx.font = `600 ${fontSize}px Inter, system-ui, sans-serif`;
  const badgeTextLeft = viewLabelRu ? `РЕФЕРЕНС · ${viewLabelRu.toUpperCase()}` : 'РЕФЕРЕНС';
  const padX = 8;
  const padY = 5;
  const leftTextWidth = ctx.measureText(badgeTextLeft).width;

  ctx.fillStyle = 'rgba(13, 15, 20, 0.78)';
  ctx.fillRect(10, 10, leftTextWidth + padX * 2, fontSize + padY * 2);
  ctx.strokeStyle = 'rgba(56, 189, 248, 0.45)';
  ctx.lineWidth = 1;
  ctx.strokeRect(10, 10, leftTextWidth + padX * 2, fontSize + padY * 2);

  ctx.fillStyle = '#7dd3fc';
  ctx.textBaseline = 'top';
  ctx.fillText(badgeTextLeft, 10 + padX, 10 + padY);

  return {
    dataUrl: outCanvas.toDataURL('image/png'),
    width: layout.totalWidth,
    height: layout.totalHeight,
  };
}

const decodedImageCache = new Map<string, HTMLImageElement>();

/**
 * Synchronously retrieves a pre-decoded HTMLImageElement for a reference dataUrl if cached.
 */
export function getCachedReferenceImageElement(dataUrl: string): HTMLImageElement | null {
  if (!dataUrl || typeof Image === 'undefined') return null;
  const cached = decodedImageCache.get(dataUrl);
  if (cached && cached.complete && cached.naturalWidth > 0) {
    return cached;
  }
  // Trigger background decode for future calls if not yet cached
  const img = new Image();
  img.decoding = 'sync';
  img.src = dataUrl;
  decodedImageCache.set(dataUrl, img);
  if (img.complete && img.naturalWidth > 0) {
    return img;
  }
  return null;
}

/**
 * Preloads and caches an HTMLImageElement from a dataUrl, resolving with its natural dimensions.
 */
export function preloadReferenceImageElement(
  dataUrl: string
): Promise<{ element: HTMLImageElement; width: number; height: number }> {
  return new Promise((resolve, reject) => {
    if (typeof Image === 'undefined') {
      reject(new Error('Image API unavailable outside browser'));
      return;
    }
    const existing = decodedImageCache.get(dataUrl);
    if (existing && existing.complete && existing.naturalWidth > 0) {
      resolve({
        element: existing,
        width: existing.naturalWidth,
        height: existing.naturalHeight,
      });
      return;
    }
    const img = new Image();
    img.onload = () => {
      decodedImageCache.set(dataUrl, img);
      resolve({
        element: img,
        width: Math.max(1, img.naturalWidth || img.width || 512),
        height: Math.max(1, img.naturalHeight || img.height || 512),
      });
    };
    img.onerror = () => {
      reject(new Error('Не удалось декодировать изображение референса'));
    };
    img.src = dataUrl;
  });
}

/**
 * Reads an array or FileList of user-selected or dragged-and-dropped image files,
 * pre-decodes them into HTMLImageElement cache, and returns IncomingReferenceFile descriptors.
 */
export async function readImageFilesToIncomingReferences(
  fileList: FileList | File[]
): Promise<IncomingReferenceFile[]> {
  const files = Array.from(fileList).filter(
    (f) =>
      f.type.startsWith('image/') ||
      /\.(png|jpe?g|webp|gif|bmp|svg|avif)$/i.test(f.name)
  );

  const results: IncomingReferenceFile[] = [];

  for (const file of files) {
    const dataUrl = await new Promise<string>((resolve, reject) => {
      const reader = new FileReader();
      reader.onload = () => resolve(String(reader.result || ''));
      reader.onerror = () => reject(new Error(`Ошибка чтения файла ${file.name}`));
      reader.readAsDataURL(file);
    });

    if (!dataUrl) continue;

    try {
      const decoded = await preloadReferenceImageElement(dataUrl);
      results.push({
        name: file.name,
        dataUrl,
        width: decoded.width,
        height: decoded.height,
      });
    } catch {
      results.push({
        name: file.name,
        dataUrl,
        width: 512,
        height: 512,
      });
    }
  }

  return results;
}

