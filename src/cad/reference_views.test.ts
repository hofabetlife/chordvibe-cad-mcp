import test from 'node:test';
import assert from 'node:assert/strict';
import {
  assignDroppedImagesToReferenceState,
  computeSideBySideCompositeLayout,
  createDefaultReferenceViewsState,
  detectViewSlotFromFilename,
  resolveRequestedViewSlot,
  selectReferenceForCapture,
  stitchReferenceAndCadBuffersLeftToRight,
} from './reference_views.ts';

test('detectViewSlotFromFilename recognizes Russian and English view names', () => {
  assert.equal(detectViewSlotFromFilename('вид_сбоку.png'), 'right');
  assert.equal(detectViewSlotFromFilename('профиль_справа.jpg'), 'right');
  assert.equal(detectViewSlotFromFilename('sculpture_side_view.webp'), 'right');
  assert.equal(detectViewSlotFromFilename('char_right.png'), 'right');
  assert.equal(detectViewSlotFromFilename('вид_слева.png'), 'left');
  assert.equal(detectViewSlotFromFilename('head_left.jpg'), 'left');
  assert.equal(detectViewSlotFromFilename('спереди_анфас.png'), 'front');
  assert.equal(detectViewSlotFromFilename('bust_front.png'), 'front');
  assert.equal(detectViewSlotFromFilename('вид_сверху.png'), 'top');
  assert.equal(detectViewSlotFromFilename('helmet_top.png'), 'top');
  assert.equal(detectViewSlotFromFilename('сзади.png'), 'back');
  assert.equal(detectViewSlotFromFilename('statue_back.png'), 'back');
  assert.equal(detectViewSlotFromFilename('общий_изометрия.png'), 'isometric');
  assert.equal(detectViewSlotFromFilename('random_photo_123.png'), null);
});

test('resolveRequestedViewSlot resolves camera presets, Russian/English view strings, and angles', () => {
  assert.equal(resolveRequestedViewSlot({ cameraPreset: 'right' }), 'right');
  assert.equal(resolveRequestedViewSlot({ cameraPreset: 'side' }), 'right');
  assert.equal(resolveRequestedViewSlot({ view: 'сбоку' }), 'right');
  assert.equal(resolveRequestedViewSlot({ view: 'front' }), 'front');
  assert.equal(resolveRequestedViewSlot({ cameraPreset: 'top' }), 'top');
  assert.equal(resolveRequestedViewSlot({ cameraPreset: 'left' }), 'left');
  assert.equal(resolveRequestedViewSlot({ cameraPreset: 'back' }), 'back');

  // Angles: azimuth 0, elevation 0 -> right (side)
  assert.equal(
    resolveRequestedViewSlot({ cameraAzimuthDeg: 0, cameraElevationDeg: 0 }),
    'right'
  );
  // Angles: azimuth -90, elevation 0 -> front
  assert.equal(
    resolveRequestedViewSlot({ cameraAzimuthDeg: -90, cameraElevationDeg: 0 }),
    'front'
  );
  // Angles: elevation 89 -> top
  assert.equal(
    resolveRequestedViewSlot({ cameraAzimuthDeg: -90, cameraElevationDeg: 89 }),
    'top'
  );
  // Fallback to activeViewportView
  assert.equal(
    resolveRequestedViewSlot({ activeViewportView: 'right' }),
    'right'
  );
});

test('selectReferenceForCapture handles empty state, single reference mode, and view-specific multi mode', () => {
  let state = createDefaultReferenceViewsState();

  // 1. Empty state -> null
  assert.equal(selectReferenceForCapture(state, { cameraPreset: 'right' }), null);

  // 2. Single reference image uploaded -> attaches to any requested view
  state = assignDroppedImagesToReferenceState(state, [
    {
      name: 'concept_art.png',
      dataUrl: 'data:image/png;base64,SINGLE_REF',
      width: 600,
      height: 800,
    },
  ]);
  assert.equal(state.mode, 'single');

  const singleForFront = selectReferenceForCapture(state, { cameraPreset: 'front' });
  assert.ok(singleForFront);
  assert.equal(singleForFront.entry.dataUrl, 'data:image/png;base64,SINGLE_REF');

  const singleForSide = selectReferenceForCapture(state, { cameraPreset: 'right' });
  assert.ok(singleForSide);
  assert.equal(singleForSide.entry.dataUrl, 'data:image/png;base64,SINGLE_REF');

  // 3. Multi-view references: Front and Side (Сбоку) uploaded, Top is NOT uploaded
  let multiState = createDefaultReferenceViewsState();
  multiState = assignDroppedImagesToReferenceState(multiState, [
    {
      name: 'герой_спереди.png',
      dataUrl: 'data:image/png;base64,FRONT_REF',
      width: 500,
      height: 600,
    },
    {
      name: 'герой_сбоку.png',
      dataUrl: 'data:image/png;base64,SIDE_REF',
      width: 500,
      height: 600,
    },
  ]);

  assert.equal(multiState.mode, 'multi');

  // Requesting side view ('right' or 'side' or 'сбоку') returns the exact side reference
  const matchedSide1 = selectReferenceForCapture(multiState, { cameraPreset: 'right' });
  assert.ok(matchedSide1);
  assert.equal(matchedSide1.matchedSlot, 'right');
  assert.equal(matchedSide1.entry.dataUrl, 'data:image/png;base64,SIDE_REF');

  const matchedSide2 = selectReferenceForCapture(multiState, { view: 'side' });
  assert.ok(matchedSide2);
  assert.equal(matchedSide2.matchedSlot, 'right');
  assert.equal(matchedSide2.entry.dataUrl, 'data:image/png;base64,SIDE_REF');

  // Requesting front view returns front reference
  const matchedFront = selectReferenceForCapture(multiState, { cameraPreset: 'front' });
  assert.ok(matchedFront);
  assert.equal(matchedFront.matchedSlot, 'front');
  assert.equal(matchedFront.entry.dataUrl, 'data:image/png;base64,FRONT_REF');

  // Requesting top view when top reference was NOT added returns null ("при условии если они есть")
  const matchedTop = selectReferenceForCapture(multiState, { cameraPreset: 'top' });
  assert.equal(matchedTop, null);
});

test('computeSideBySideCompositeLayout and stitchReferenceAndCadBuffersLeftToRight place reference strictly on the LEFT of the CAD frame', () => {
  const layout = computeSideBySideCompositeLayout(400, 600, 800, 600, 4);

  // Reference is on the left (x starts at >= 0 and ends at <= leftPanelWidth)
  assert.equal(layout.totalHeight, 600);
  assert.equal(layout.refDrawX, 0);
  assert.equal(layout.refDrawWidth, 400);
  assert.equal(layout.dividerX, 400);
  // CAD sculpture is on the right (starts after leftPanelWidth + dividerWidth)
  assert.equal(layout.cadDrawX, 404);
  assert.equal(layout.cadDrawWidth, 800);
  assert.equal(layout.totalWidth, 1204);
  assert.ok(layout.refDrawX < layout.cadDrawX);

  // Pixel buffer stitching verification:
  // Reference = solid RED (255, 10, 20, 255) of size 10x10
  // CAD frame = solid GREEN (15, 240, 30, 255) of size 10x10
  const refBuf = new Uint8Array(10 * 10 * 4);
  for (let i = 0; i < refBuf.length; i += 4) {
    refBuf[i] = 255;
    refBuf[i + 1] = 10;
    refBuf[i + 2] = 20;
    refBuf[i + 3] = 255;
  }

  const cadBuf = new Uint8Array(10 * 10 * 4);
  for (let i = 0; i < cadBuf.length; i += 4) {
    cadBuf[i] = 15;
    cadBuf[i + 1] = 240;
    cadBuf[i + 2] = 30;
    cadBuf[i + 3] = 255;
  }

  const stitched = stitchReferenceAndCadBuffersLeftToRight(
    { width: 10, height: 10, data: refBuf },
    { width: 10, height: 10, data: cadBuf },
    { dividerWidth: 2, dividerRgba: [56, 189, 248, 255] }
  );

  assert.equal(stitched.width, 10 + 2 + 10);
  assert.equal(stitched.height, 10);

  // Check pixel on the LEFT (x=3, y=5) -> must be Reference RED (255, 10, 20)
  const leftIdx = (5 * stitched.width + 3) * 4;
  assert.equal(stitched.data[leftIdx], 255);
  assert.equal(stitched.data[leftIdx + 1], 10);
  assert.equal(stitched.data[leftIdx + 2], 20);

  // Check pixel on the DIVIDER (x=10, y=5) -> must be Divider Cyan (56, 189, 248)
  const divIdx = (5 * stitched.width + 10) * 4;
  assert.equal(stitched.data[divIdx], 56);
  assert.equal(stitched.data[divIdx + 1], 189);
  assert.equal(stitched.data[divIdx + 2], 248);

  // Check pixel on the RIGHT (x=15, y=5) -> must be CAD Sculpture GREEN (15, 240, 30)
  const rightIdx = (5 * stitched.width + 15) * 4;
  assert.equal(stitched.data[rightIdx], 15);
  assert.equal(stitched.data[rightIdx + 1], 240);
  assert.equal(stitched.data[rightIdx + 2], 30);
});

test('executeMcpToolOnEngineState capture_viewport attaches matching side view on the left when present', async () => {
  const { executeMcpToolOnEngineState } = await import('./mcp_dispatcher.ts');
  const { DEFAULT_MATERIALS } = await import('./materials.ts');
  const { createSculptBustBlankMesh } = await import('./primitives.ts');

  const bustMesh = createSculptBustBlankMesh(0.08, 3, 1800);
  let refState = createDefaultReferenceViewsState();
  refState = assignDroppedImagesToReferenceState(refState, [
    {
      name: 'скульптура_спереди.png',
      dataUrl: 'data:image/png;base64,REF_FRONT_DATA',
      width: 400,
      height: 600,
    },
    {
      name: 'скульптура_сбоку.png',
      dataUrl: 'data:image/png;base64,REF_SIDE_DATA',
      width: 400,
      height: 600,
    },
  ]);

  const engineState = {
    parts: [
      {
        id: 'sculpt_bust',
        name: 'Бюст',
        materialId: 'steel_1045',
        visible: true,
        position: [0, 0, 0] as [number, number, number],
        rotation: [0, 0, 0] as [number, number, number],
        scale: [1, 1, 1] as [number, number, number],
        dag: [],
        mesh: bustMesh,
      },
    ],
    selectedPartId: 'sculpt_bust',
    joints: [],
    materials: DEFAULT_MATERIALS,
    feaResult: null,
    physicsFrames: [],
    quality: 'standard' as const,
    renderMode: 'shaded' as const,
    referenceViews: refState,
  };

  // Request side view ('right') -> attaches user's side reference on the left
  const sideCapture = executeMcpToolOnEngineState(
    engineState,
    'capture_viewport',
    { width: 800, height: 600, camera_preset: 'right' },
    (opts) => `data:image/png;base64,STITCHED_${opts?.cameraPreset}`
  );
  assert.equal(sideCapture.response.status, 'captured');
  assert.equal(sideCapture.response.requested_view, 'right');
  assert.equal(sideCapture.response.reference_attached, true);
  assert.equal(sideCapture.response.reference_view, 'right');
  assert.equal(sideCapture.response.reference_name, 'скульптура_сбоку.png');
  assert.equal(sideCapture.response.reference_placement, 'left');
  assert.equal(sideCapture.response.image_base64, 'STITCHED_right');

  // Request top view ('top') where no top reference was uploaded -> reference_attached is false
  const topCapture = executeMcpToolOnEngineState(
    engineState,
    'capture_viewport',
    { width: 800, height: 600, camera_preset: 'top' },
    (opts) => `data:image/png;base64,RAW_${opts?.cameraPreset}`
  );
  assert.equal(topCapture.response.requested_view, 'top');
  assert.equal(topCapture.response.reference_attached, false);
  assert.equal(topCapture.response.reference_view, null);
  assert.equal(topCapture.response.reference_placement, null);
});

