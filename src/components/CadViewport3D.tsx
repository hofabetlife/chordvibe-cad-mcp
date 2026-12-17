import React, { useEffect, useLayoutEffect, useRef, useState } from 'react';
import * as THREE from 'three';
import { RoomEnvironment } from 'three/examples/jsm/environments/RoomEnvironment.js';
import {
  CadPart,
  DeformationScalePreset,
  DestructionCache,
  DestructionFieldMode,
  EngineeringWorkbench,
  FeaSimulationResult,
  KinematicJoint,
  MaterialSpec,
  ProjectionMode,
  RenderMode,
  ViewportLayout,
} from '../types/cad';
import { getMaterialById } from '../cad/materials';
import { computeOrthoCameraPose, OrthoViewId } from '../cad/ortho_views';
import {
  applyOrbitRotationFromAnchor,
  computeOrbitCameraBasis,
  computeOrbitPanDelta,
  computeOrbitPivotIndicatorState,
  createOrbitDragAnchor,
  OrbitDragAnchor,
  OrbitPivotSource,
  stepOrbitAngles,
  Vec3Tuple,
} from '../cad/orbit_camera';
import {
  applyRigidAwareScaledDeformation,
  buildCreasedSurfaceTopology,
  buildFieldLegend,
  DEFORMATION_SCALE_PRESETS,
  evalDamageColormap,
  evalPlasticStrainColormap,
  evalVonMisesColormap,
  fillVertexFieldColors,
} from '../cad/field_colormaps';
import {
  Eye,
  Layers,
  Maximize2,
  ShieldCheck,
  Brush,
  Image as ImageIcon,
  Upload,
  Camera,
  SlidersHorizontal,
  X,
} from 'lucide-react';
import {
  assignDroppedImagesToReferenceState,
  compositeReferenceLeftOfCadCanvas,
  countLoadedReferenceImages,
  getCachedReferenceImageElement,
  getReferenceSlotLabelRu,
  readImageFilesToIncomingReferences,
  REFERENCE_VIEW_SLOTS,
  ReferenceViewsState,
  ReferenceViewSlot,
  resolveRequestedViewSlot,
  selectReferenceForCapture,
} from '../cad/reference_views';
import { CadReferenceViewsPanel } from './CadReferenceViewsPanel';
import {
  computePartsWorldBounds,
  computeSectionWorldPlane,
  DEFAULT_SECTION_PLANE,
  normalizeOpaqueHexColor,
  resolvePartSectionCapColorHex,
} from '../cad/section_plane';
import { CadSectionControlHud } from './CadSectionControlHud';
import {
  resolveSculptDyntopoConfig,
  SCULPT_BRUSH_CATALOG,
  SCULPT_MATCAP_CATALOG,
  SculptBrushConfig,
  SculptMatcapId,
  SculptStrokePoint,
} from '../cad/sculpt_ui_catalog';
import {
  buildDestructionForceVisuals,
  buildFeaForceAndSupportVisuals,
  buildKinematicsForceVisuals,
  computeForceArrowLengths,
  computePartWorldAabb,
  type FixedSupportVisual,
  type ForceVectorCategory,
  type ForceVectorVisual,
} from '../cad/force_vectors';
import {
  DEFAULT_FORCE_CATEGORY_FILTER,
  drawPlacedForceCallouts,
  hitTestForceCallouts,
  layoutScreenCallouts,
  measureCalloutPillSize,
  selectForceCalloutCandidates,
  type ForceCalloutAnchor,
  type ForceCategoryFilter,
  type ForceLabelDisplayMode,
  type PlacedScreenCallout,
  type ProjectedForceHitTarget,
  type ScreenCalloutCandidate,
} from '../cad/force_label_layout';
import type { LivePhysicsSimulation } from '../cad/live_sync_adapter';

import type {
  DestructionActions,
  DestructionBakeState,
  DestructionVisualState,
  FeaBundle,
  SceneBundle,
  SculptingBundle,
  ViewportDisplayActions,
  ViewportDisplayState,
} from '../types/ui_contracts';

const WGPU_ISO_THETA = Math.PI / 4; // 45 deg
const WGPU_ISO_PHI = Math.acos(1 / Math.sqrt(3)); // ~54.7356 deg (eye at [+d, +d, +d])

const FORCE_UP_Y = new THREE.Vector3(0, 1, 0);
const FORCE_AXIS_X = new THREE.Vector3(1, 0, 0);
const FORCE_SHAFT_GEOM = new THREE.CylinderGeometry(1, 1, 1, 14);
const FORCE_HEAD_GEOM = new THREE.ConeGeometry(1, 1, 16);
const FORCE_ANCHOR_GEOM = new THREE.SphereGeometry(1, 12, 10);
const FIXED_SUPPORT_GEOM = new THREE.ConeGeometry(1, 1, 4);
const torqueArcGeomCache = new Map<string, THREE.TorusGeometry>();

function getTorqueArcGeometry(
  sweepRad: number,
  tubeRatio: number
): THREE.TorusGeometry {
  const qSweep = Math.max(0.5, Math.min(Math.PI * 1.9, Math.round(sweepRad * 20) / 20));
  const qTube = Math.max(0.035, Math.min(0.14, Math.round(tubeRatio * 100) / 100));
  const key = `${qSweep.toFixed(2)}_${qTube.toFixed(2)}`;
  let geom = torqueArcGeomCache.get(key);
  if (!geom) {
    geom = new THREE.TorusGeometry(1, qTube, 10, 36, qSweep);
    torqueArcGeomCache.set(key, geom);
  }
  return geom;
}

function disposePartMeshTree(root: THREE.Object3D): void {
  const rootMesh = root as THREE.Mesh;
  const rootGeom = rootMesh.geometry;
  root.traverse((obj) => {
    if (obj === root) return;
    if (obj instanceof THREE.Mesh || obj instanceof THREE.LineSegments) {
      if (obj.geometry && obj.geometry !== rootGeom) {
        obj.geometry.dispose();
      }
      if (Array.isArray(obj.material)) {
        obj.material.forEach((m) => m.dispose());
      } else if (obj.material) {
        obj.material.dispose();
      }
    }
  });
  if (rootGeom) {
    rootGeom.dispose();
  }
  if (Array.isArray(rootMesh.material)) {
    rootMesh.material.forEach((m) => m.dispose());
  } else if (rootMesh.material) {
    rootMesh.material.dispose();
  }
}

const forceMatCache = new Map<string, THREE.MeshBasicMaterial>();

function getForceVectorMaterial(
  colorHex: number,
  alwaysOnTop: boolean,
  opacity = 0.96
): THREE.MeshBasicMaterial {
  const key = `${colorHex}_${alwaysOnTop ? 1 : 0}_${opacity.toFixed(2)}`;
  const existing = forceMatCache.get(key);
  if (existing) return existing;
  const mat = new THREE.MeshBasicMaterial({
    color: colorHex,
    transparent: alwaysOnTop || opacity < 1,
    opacity,
    depthTest: !alwaysOnTop,
    depthWrite: !alwaysOnTop,
  });
  forceMatCache.set(key, mat);
  return mat;
}

const sculptMatcapTextureCache = new Map<SculptMatcapId, THREE.CanvasTexture>();

function getSculptMatcapTexture(matcapId: SculptMatcapId): THREE.CanvasTexture | null {
  if (matcapId === 'cad_pbr') return null;
  const cached = sculptMatcapTextureCache.get(matcapId);
  if (cached) return cached;

  const size = 256;
  const canvas = document.createElement('canvas');
  canvas.width = size;
  canvas.height = size;
  const ctx = canvas.getContext('2d');
  if (!ctx) return null;

  const palettes: Record<
    Exclude<SculptMatcapId, 'cad_pbr'>,
    {
      base: [number, number, number];
      shadow: [number, number, number];
      spec: [number, number, number];
      rim: [number, number, number];
      specSharpness: number;
      specIntensity: number;
    }
  > = {
    zbrush_red_wax: {
      base: [176, 52, 42],
      shadow: [48, 12, 10],
      spec: [255, 224, 210],
      rim: [235, 96, 72],
      specSharpness: 38,
      specIntensity: 0.72,
    },
    terracotta_clay: {
      base: [192, 98, 64],
      shadow: [58, 24, 15],
      spec: [255, 232, 214],
      rim: [224, 136, 98],
      specSharpness: 18,
      specIntensity: 0.34,
    },
    plastiline_grey: {
      base: [132, 140, 150],
      shadow: [38, 43, 50],
      spec: [242, 248, 255],
      rim: [178, 194, 212],
      specSharpness: 28,
      specIntensity: 0.52,
    },
    bronze_patina: {
      base: [152, 114, 66],
      shadow: [36, 26, 14],
      spec: [255, 236, 194],
      rim: [212, 166, 98],
      specSharpness: 52,
      specIntensity: 0.92,
    },
    skin_ceramic: {
      base: [224, 206, 189],
      shadow: [88, 68, 56],
      spec: [255, 252, 248],
      rim: [245, 228, 212],
      specSharpness: 34,
      specIntensity: 0.58,
    },
  };

  const p = palettes[matcapId];
  const img = ctx.createImageData(size, size);
  const data = img.data;

  // Normalized key, fill, and rim light vectors in view space
  const kx = -0.42,
    ky = 0.62,
    kz = 0.66;
  const kLen = Math.hypot(kx, ky, kz);
  const lx = kx / kLen,
    ly = ky / kLen,
    lz = kz / kLen;

  // Halfway vector with view (0, 0, 1)
  const hx = lx,
    hy = ly,
    hz = lz + 1;
  const hLen = Math.hypot(hx, hy, hz);
  const nhx = hx / hLen,
    nhy = hy / hLen,
    nhz = hz / hLen;

  const fx = 0.65,
    fy = -0.35,
    fz = 0.67;
  const fLen = Math.hypot(fx, fy, fz);
  const flx = fx / fLen,
    fly = fy / fLen,
    flz = fz / fLen;

  for (let py = 0; py < size; py++) {
    const ny = 1 - (2 * (py + 0.5)) / size;
    for (let px = 0; px < size; px++) {
      const nx = (2 * (px + 0.5)) / size - 1;
      const rSq = nx * nx + ny * ny;
      const nz = rSq < 1 ? Math.sqrt(1 - rSq) : 0;
      const len = rSq >= 1 ? Math.sqrt(rSq) : 1;
      const unx = nx / len;
      const uny = ny / len;
      const unz = nz;

      const ndl = Math.max(0, unx * lx + uny * ly + unz * lz);
      const wrapDiff = Math.max(0, (unx * lx + uny * ly + unz * lz + 0.45) / 1.45);
      const fillDiff = Math.max(0, unx * flx + uny * fly + unz * flz) * 0.25;
      const fresnel = Math.pow(1 - Math.max(0, unz), 2.6) * 0.55;
      const specDot = Math.max(0, unx * nhx + uny * nhy + unz * nhz);
      const spec = Math.pow(specDot, p.specSharpness) * p.specIntensity * (ndl > 0 ? 1 : 0.2);

      const shade = Math.min(1.15, wrapDiff * 0.82 + fillDiff + 0.14);
      const r = Math.min(
        255,
        p.shadow[0] * (1 - shade) + p.base[0] * shade + p.rim[0] * fresnel + p.spec[0] * spec
      );
      const g = Math.min(
        255,
        p.shadow[1] * (1 - shade) + p.base[1] * shade + p.rim[1] * fresnel + p.spec[1] * spec
      );
      const b = Math.min(
        255,
        p.shadow[2] * (1 - shade) + p.base[2] * shade + p.rim[2] * fresnel + p.spec[2] * spec
      );

      const idx = (py * size + px) * 4;
      data[idx] = Math.max(0, Math.round(r));
      data[idx + 1] = Math.max(0, Math.round(g));
      data[idx + 2] = Math.max(0, Math.round(b));
      data[idx + 3] = 255;
    }
  }

  ctx.putImageData(img, 0, 0);
  const tex = new THREE.CanvasTexture(canvas);
  tex.colorSpace = THREE.SRGBColorSpace;
  tex.needsUpdate = true;
  sculptMatcapTextureCache.set(matcapId, tex);
  return tex;
}

export interface CaptureViewportOptions {
  cameraPreset?: string | null;
  view?: string | null;
  cameraAzimuthDeg?: number | null;
  cameraElevationDeg?: number | null;
  includeReference?: boolean;
}

export interface CaptureViewportResult {
  dataUrl: string;
  width: number;
  height: number;
  requestedSlot: ReferenceViewSlot;
  matchedSlot: ReferenceViewSlot | 'single' | null;
  referenceAttached: boolean;
}

export interface ViewportReferenceViewsBundle {
  state: ReferenceViewsState;
  onChangeState: React.Dispatch<React.SetStateAction<ReferenceViewsState>>;
  lastCapturedFrame?: {
    dataUrl: string;
    requestedSlot: ReferenceViewSlot;
    matchedSlot: ReferenceViewSlot | 'single' | null;
    width: number;
    height: number;
  } | null;
  onRequestCaptureView?: (cameraPreset?: ReferenceViewSlot) => void;
  onNotifyPhotoDropped?: (text: string) => void;
}

export interface ViewportDestructionProps {
  cache?: DestructionBakeState['cache'];
  frameIndex?: number;
  visual?: Partial<DestructionVisualState>;
  onChangeFieldMode?: DestructionActions['onChangeFieldMode'];
  onChangeDeformScale?: DestructionActions['onChangeDeformScale'];
}

export interface ViewportCallbacks {
  onFpsUpdate: (fps: number) => void;
  onRegisterCapture?: (
    fn: (options?: CaptureViewportOptions) => string | null,
    richFn?: (options?: CaptureViewportOptions) => CaptureViewportResult | null
  ) => void;
}

export interface ViewportOptions {
  minimalistWindow?: boolean;
  windowsWgpuArtifactUrl?: string | null;
  hideAssemblyBar?: boolean;
}

export interface CadViewport3DProps {
  scene: Pick<
    SceneBundle,
    'parts' | 'joints' | 'materials' | 'selectedPartId'
  > & {
    onSelectPart: (id: string) => void;
  };
  display: ViewportDisplayState;
  displayActions?: Pick<
    ViewportDisplayActions,
    'onChangeViewportLayout' | 'onToggleViewportLayout' | 'onChangeSectionPlane'
  >;
  fea: Pick<FeaBundle, 'result' | 'deformScale' | 'onChangeDeformScale' | 'draftConditions'>;
  physics?: {
    liveSimulation?: LivePhysicsSimulation | null;
    liveTimeSec?: number;
    isSimulating?: boolean;
  };
  destruction?: ViewportDestructionProps;
  activeWorkbench?: EngineeringWorkbench;
  sculpting?: SculptingBundle;
  referenceViews?: ViewportReferenceViewsBundle;
  fitTrigger: number;
  callbacks: ViewportCallbacks;
  options?: ViewportOptions;
}

function createWorldSpaceNormalMaterial(): THREE.ShaderMaterial {
  return new THREE.ShaderMaterial({
    clipping: true,
    vertexShader: `
      varying vec3 vWorldNormal;
      #include <clipping_planes_pars_vertex>
      void main() {
        #include <begin_vertex>
        vWorldNormal = normalize(mat3(modelMatrix) * normal);
        vec4 mvPosition = modelViewMatrix * vec4(transformed, 1.0);
        gl_Position = projectionMatrix * mvPosition;
        #include <clipping_planes_vertex>
      }
    `,
    fragmentShader: `
      varying vec3 vWorldNormal;
      #include <clipping_planes_pars_fragment>
      void main() {
        #include <clipping_planes_fragment>
        vec3 n = normalize(vWorldNormal);
        gl_FragColor = vec4(n * 0.5 + 0.5, 1.0);
      }
    `,
  });
}

function vonMisesToRgb(t: number): [number, number, number] {
  const s = Math.max(0, Math.min(1, t));
  if (s < 0.25) {
    const u = s / 0.25;
    return [0.05, u * 0.85, 0.95];
  } else if (s < 0.5) {
    const u = (s - 0.25) / 0.25;
    return [0.05, 0.85 + 0.15 * u, 0.95 * (1 - u)];
  } else if (s < 0.75) {
    const u = (s - 0.5) / 0.25;
    return [u, 1.0, 0.0];
  } else {
    const u = (s - 0.75) / 0.25;
    return [1.0, 1.0 - u * 0.9, 0.05];
  }
}

export const CadViewport3D: React.FC<CadViewport3DProps> = ({
  scene,
  display,
  displayActions,
  fea,
  physics,
  destruction,
  activeWorkbench = 'modeling',
  sculpting,
  referenceViews,
  fitTrigger,
  callbacks,
  options,
}) => {
  const { parts, joints, selectedPartId, onSelectPart, materials } = scene;
  const {
    renderMode,
    showCadEdges,
    projectionMode,
    viewportLayout,
    showReferenceGrid = false,
    showForceVectors = true,
    sectionPlane,
  } = display;
  const onChangeViewportLayout = displayActions?.onChangeViewportLayout;
  const onToggleViewportLayout = displayActions?.onToggleViewportLayout;
  const onChangeSectionPlane = displayActions?.onChangeSectionPlane;
  const {
    result: feaResult,
    deformScale,
    onChangeDeformScale,
    draftConditions: draftFeaConditions,
  } = fea;
  const livePhysicsSimulation = physics?.liveSimulation ?? null;
  const livePhysicsTimeSec = physics?.liveTimeSec ?? 0;
  const isSimulatingPhysics = physics?.isSimulating ?? false;
  const { onFpsUpdate, onRegisterCapture } = callbacks;
  const minimalistWindow = options?.minimalistWindow ?? false;
  const windowsWgpuArtifactUrl = options?.windowsWgpuArtifactUrl ?? null;
  const hideAssemblyBar = options?.hideAssemblyBar ?? false;
  const destructionCache = destruction?.cache ?? null;
  const destructionFrameIndex = destruction?.frameIndex ?? 0;
  const destructionFieldMode = destruction?.visual?.fieldMode ?? 'shaded';
  const destructionDeformScale = destruction?.visual?.deformScale ?? 1;
  const showDestructionStressGlow = destruction?.visual?.showStressGlow ?? true;
  const showDestructionSparks = destruction?.visual?.showSparks ?? true;
  const onChangeDestructionFieldMode = destruction?.onChangeFieldMode;
  const onChangeDestructionDeformScale = destruction?.onChangeDeformScale;
  const containerRef = useRef<HTMLDivElement | null>(null);
  const middleDownRef = useRef<{ x: number; y: number; time: number } | null>(null);
  const sceneRef = useRef<THREE.Scene | null>(null);
  const rendererRef = useRef<THREE.WebGLRenderer | null>(null);
  const renderOnceRef = useRef<(() => void) | null>(null);
  const perspCameraRef = useRef<THREE.PerspectiveCamera | null>(null);
  const orthoCameraRef = useRef<THREE.OrthographicCamera | null>(null);
  const partGroupRef = useRef<THREE.Group | null>(null);
  const partMeshCacheRef = useRef<
    Map<
      string,
      {
        mesh: THREE.Mesh;
        meshDataRef: CadPart['mesh'];
        styleKey: string;
      }
    >
  >(new Map());
  const partMeshVersionRef = useRef<number>(0);
  const jointGroupRef = useRef<THREE.Group | null>(null);
  const forceVectorGroupRef = useRef<THREE.Group | null>(null);
  const forceVectorSigRef = useRef<string>('');
  const forceLabelCanvasRef = useRef<HTMLCanvasElement | null>(null);
  const forceCalloutAnchorsRef = useRef<ForceCalloutAnchor[]>([]);
  const forcePlacedCalloutsRef = useRef<PlacedScreenCallout[]>([]);
  const forceProjectedTargetsRef = useRef<ProjectedForceHitTarget[]>([]);
  const hoveredForceIdRef = useRef<string | null>(null);
  const showForceVectorsRef = useRef<boolean>(showForceVectors);
  showForceVectorsRef.current = showForceVectors;
  const [forceLabelMode, setForceLabelMode] =
    useState<ForceLabelDisplayMode>('auto');
  const forceLabelModeRef = useRef<ForceLabelDisplayMode>('auto');
  forceLabelModeRef.current = forceLabelMode;
  const [forceCategoryFilter, setForceCategoryFilter] =
    useState<ForceCategoryFilter>(() => ({ ...DEFAULT_FORCE_CATEGORY_FILTER }));
  const forceCategoryFilterRef = useRef<ForceCategoryFilter>(
    forceCategoryFilter
  );
  forceCategoryFilterRef.current = forceCategoryFilter;
  const [isVectorPopoverOpen, setIsVectorPopoverOpen] = useState(false);
  const [forceVectorCounts, setForceVectorCounts] = useState<{
    total: number;
    byCategory: Record<ForceVectorCategory, number>;
  }>({
    total: 0,
    byCategory: {
      applied_fea: 0,
      motor_drive: 0,
      contact: 0,
      reaction: 0,
    },
  });
  const destructionActiveRef = useRef<boolean>(false);
  const destructionGroupRef = useRef<THREE.Group | null>(null);
  const destructionBenchRef = useRef<THREE.Group | null>(null);
  const shardEntriesRef = useRef<
    {
      group: THREE.Group;
      parentPartId: string;
      outerMat: THREE.MeshStandardMaterial;
      innerMat: THREE.MeshStandardMaterial;
      baseOuterColor: THREE.Color;
      baseInnerColor: THREE.Color;
      baseRoughness: number;
      baseMetalness: number;
    }[]
  >([]);
  const femSurfaceEntriesRef = useRef<
    Map<
      string,
      {
        mesh: THREE.Mesh;
        geometry: THREE.BufferGeometry;
        material: THREE.MeshStandardMaterial;
        baseColorHex: string;
        baseRoughness: number;
        baseMetalness: number;
        lastIndicesRef: Uint32Array | null;
        sourceVertexMap: Uint32Array | null;
        scaledPositionsScratch: Float32Array | null;
        rawColorsScratch: Float32Array | null;
      }
    >
  >(new Map());
  const sparksLineRef = useRef<THREE.LineSegments | null>(null);
  const loadedCacheIdRef = useRef<string | null>(null);
  const gridHelperRef = useRef<THREE.GridHelper | null>(null);
  const axesHelperRef = useRef<THREE.AxesHelper | null>(null);
  const sectionPlaneObjRef = useRef<THREE.Plane>(
    new THREE.Plane(new THREE.Vector3(-1, 0, 0), 0)
  );
  const sectionCapGroupRef = useRef<THREE.Group | null>(null);
  const sectionCapGeomRef = useRef<THREE.PlaneGeometry | null>(null);
  const sectionCapMatRef = useRef<THREE.MeshStandardMaterial | null>(null);
  const sectionEnabledRef = useRef<boolean>(false);

  type CadViewportId = 'perspective' | 'top' | 'right' | 'front';

  interface ViewCameraState {
    radius: number;
    target: THREE.Vector3;
    theta?: number;
    phi?: number;
  }

  const centerRaycasterRef = useRef<THREE.Raycaster>(new THREE.Raycaster());
  const centerNdcRef = useRef<THREE.Vector2>(new THREE.Vector2(0, 0));
  const sculptRaycasterRef = useRef<THREE.Raycaster>(new THREE.Raycaster());
  const sculptCursorGroupRef = useRef<THREE.Group | null>(null);
  const sculptPrimaryCursorRef = useRef<THREE.Group | null>(null);
  const sculptMirrorCursorRef = useRef<THREE.Group | null>(null);
  const sculptSessionRef = useRef<{
    partId: string;
    meshObj: THREE.Mesh;
    effectiveConfig: SculptBrushConfig;
    points: SculptStrokePoint[];
    lastLocalPos: [number, number, number];
    lastLocalNormal: [number, number, number];
    dragPlaneWorld: THREE.Plane;
  } | null>(null);
  const sculptTriCountElRef = useRef<HTMLSpanElement | null>(null);
  const sculptDragRafRef = useRef<number>(0);
  const pendingSculptMoveRef = useRef<{ x: number; y: number } | null>(null);
  const sculptHoverRafRef = useRef<number>(0);
  const pendingSculptHoverRef = useRef<{ x: number; y: number } | null>(null);
  const sculptScratchRef = useRef({
    ndc: new THREE.Vector2(),
    invMat4: new THREE.Matrix4(),
    normMat3: new THREE.Matrix3(),
    localPt: new THREE.Vector3(),
    worldHit: new THREE.Vector3(),
    faceNormal: new THREE.Vector3(),
    worldNormal: new THREE.Vector3(),
    vA: new THREE.Vector3(),
    vB: new THREE.Vector3(),
    vC: new THREE.Vector3(),
    nA: new THREE.Vector3(),
    nB: new THREE.Vector3(),
    nC: new THREE.Vector3(),
    bary: new THREE.Vector3(),
    interp: new THREE.Vector3(),
    zAxis: new THREE.Vector3(0, 0, 1),
    quat: new THREE.Quaternion(),
    mirrorPos: new THREE.Vector3(),
    mirrorNorm: new THREE.Vector3(),
    mirrorQuat: new THREE.Quaternion(),
    camForward: new THREE.Vector3(),
  });
  const [isSculptingStroke, setIsSculptingStroke] = useState(false);

  const orbitRef = useRef<{
    theta: number;
    phi: number;
    radius: number;
    target: THREE.Vector3;
    isDragging: boolean;
    isPanning: boolean;
    lastX: number;
    lastY: number;
    dragAnchor: OrbitDragAnchor | null;
    pivot: Vec3Tuple;
    pivotSource: OrbitPivotSource | 'idle';
  }>({
    theta: WGPU_ISO_THETA,
    phi: WGPU_ISO_PHI,
    radius: 0.12,
    target: new THREE.Vector3(0, 0, 0),
    isDragging: false,
    isPanning: false,
    lastX: 0,
    lastY: 0,
    dragAnchor: null,
    pivot: [0, 0, 0],
    pivotSource: 'idle',
  });

  const viewsCameraRef = useRef<Record<CadViewportId, ViewCameraState>>({
    perspective: {
      theta: WGPU_ISO_THETA,
      phi: WGPU_ISO_PHI,
      radius: 0.12,
      target: new THREE.Vector3(0, 0, 0),
    },
    top: {
      radius: 0.12,
      target: new THREE.Vector3(0, 0, 0),
    },
    right: {
      radius: 0.12,
      target: new THREE.Vector3(0, 0, 0),
    },
    front: {
      radius: 0.12,
      target: new THREE.Vector3(0, 0, 0),
    },
  });

  const activeInteractionViewportRef = useRef<CadViewportId>('perspective');

  const [cameraHud, setCameraHud] = useState({
    azDeg: 45,
    elDeg: 35,
    distMm: 120,
    targetX: 0,
    targetY: 0,
    targetZ: 0,
    eyeX: 0,
    eyeY: 0,
    eyeZ: 0,
    pivotX: 0,
    pivotY: 0,
    pivotZ: 0,
    pivotSource: 'idle' as OrbitPivotSource | 'idle',
  });

  const [compareOverlayActive, setCompareOverlayActive] = useState<boolean>(false);
  const [compareOpacity, setCompareOpacity] = useState<number>(50);
  const [isOrbiting, setIsOrbiting] = useState<boolean>(false);
  const [isViewportFileDragOver, setIsViewportFileDragOver] = useState<boolean>(false);
  const [viewportDropSlotHover, setViewportDropSlotHover] = useState<
    ReferenceViewSlot | 'single' | 'auto' | null
  >(null);
  const [isRefPopoverOpen, setIsRefPopoverOpen] = useState<boolean>(false);

  const layoutRef = useRef<ViewportLayout>(viewportLayout);
  const projRef = useRef<ProjectionMode>(projectionMode);
  const renderModeRef = useRef<RenderMode>(renderMode);
  const [activeView, setActiveView] = useState<CadViewportId>('perspective');
  const activeViewRef = useRef<CadViewportId>('perspective');
  const referenceStateRef = useRef<ReferenceViewsState | null>(
    referenceViews?.state ?? null
  );

  useEffect(() => {
    referenceStateRef.current = referenceViews?.state ?? null;
  }, [referenceViews?.state]);

  useEffect(() => {
    layoutRef.current = viewportLayout;
    renderOnceRef.current?.();
  }, [viewportLayout]);
  useEffect(() => {
    projRef.current = projectionMode;
    syncCamerasFromOrbit();
    renderOnceRef.current?.();
  }, [projectionMode]);
  useEffect(() => {
    renderModeRef.current = renderMode;
    renderOnceRef.current?.();
  }, [renderMode]);
  useEffect(() => {
    activeViewRef.current = activeView;
    renderOnceRef.current?.();
  }, [activeView]);

  const applyPerspectiveCameras = (
    target: THREE.Vector3,
    radius: number,
    theta: number,
    phi: number,
    aspect: number
  ) => {
    const safeRadius = Number.isFinite(radius) ? Math.max(1e-4, radius) : 0.12;
    const safeTheta = Number.isFinite(theta) ? theta : WGPU_ISO_THETA;
    const safePhi = Number.isFinite(phi) ? phi : WGPU_ISO_PHI;
    const tx = Number.isFinite(target.x) ? target.x : 0;
    const ty = Number.isFinite(target.y) ? target.y : 0;
    const tz = Number.isFinite(target.z) ? target.z : 0;
    const safeAspect = Number.isFinite(aspect) && aspect > 0 ? aspect : 1;

    const { up } = computeOrbitCameraBasis(safeTheta, safePhi);
    const dirX = Math.sin(safePhi) * Math.cos(safeTheta);
    const dirY = Math.cos(safePhi);
    const dirZ = Math.sin(safePhi) * Math.sin(safeTheta);

    const px = tx + safeRadius * dirX;
    const py = ty + safeRadius * dirY;
    const pz = tz + safeRadius * dirZ;

    if (perspCameraRef.current) {
      perspCameraRef.current.position.set(px, py, pz);
      perspCameraRef.current.up.set(up[0], up[1], up[2]);
      perspCameraRef.current.lookAt(tx, ty, tz);
      perspCameraRef.current.aspect = safeAspect;
      perspCameraRef.current.updateProjectionMatrix();
      perspCameraRef.current.updateMatrixWorld(true);
    }

    if (orthoCameraRef.current) {
      const frustumHalfH = safeRadius * 0.55;
      // Keep orthographic standoff outside the model so zooming in never clips the front surface
      const orthoDist = Math.max(safeRadius * 2, 10);
      orthoCameraRef.current.left = -frustumHalfH * safeAspect;
      orthoCameraRef.current.right = frustumHalfH * safeAspect;
      orthoCameraRef.current.top = frustumHalfH;
      orthoCameraRef.current.bottom = -frustumHalfH;
      orthoCameraRef.current.near = 0.001;
      orthoCameraRef.current.far = orthoDist * 2 + 50;
      orthoCameraRef.current.position.set(
        tx + dirX * orthoDist,
        ty + dirY * orthoDist,
        tz + dirZ * orthoDist
      );
      orthoCameraRef.current.up.set(up[0], up[1], up[2]);
      orthoCameraRef.current.lookAt(tx, ty, tz);
      orthoCameraRef.current.updateProjectionMatrix();
      orthoCameraRef.current.updateMatrixWorld(true);
    }

    return { px, py, pz, safeRadius, safeTheta, safePhi, tx, ty, tz };
  };

  const syncCamerasFromOrbit = () => {
    const v = viewsCameraRef.current.perspective;
    const theta = v.theta ?? orbitRef.current.theta;
    const phi = v.phi ?? orbitRef.current.phi;
    const aspect = containerRef.current
      ? Math.max(1, containerRef.current.clientWidth) /
        Math.max(1, containerRef.current.clientHeight)
      : 1;

    const { px, py, pz, safeRadius, safeTheta, safePhi, tx, ty, tz } =
      applyPerspectiveCameras(v.target, v.radius, theta, phi, aspect);

    const [opx, opy, opz] = orbitRef.current.pivot;
    setCameraHud({
      azDeg: Math.round(((safeTheta * 180) / Math.PI) % 360),
      elDeg: Math.round(90 - (safePhi * 180) / Math.PI),
      distMm: Math.round(safeRadius * 1000),
      targetX: Number(tx.toFixed(6)),
      targetY: Number(ty.toFixed(6)),
      targetZ: Number(tz.toFixed(6)),
      eyeX: Number(px.toFixed(6)),
      eyeY: Number(py.toFixed(6)),
      eyeZ: Number(pz.toFixed(6)),
      pivotX: Number(opx.toFixed(6)),
      pivotY: Number(opy.toFixed(6)),
      pivotZ: Number(opz.toFixed(6)),
      pivotSource: orbitRef.current.pivotSource,
    });
  };

  /**
   * Casts a ray from the center of the active 3D camera (NDC 0, 0) against
   * visible CAD part and destruction meshes. Returns the closest world-space
   * intersection point, or null if the ray misses all objects.
   */
  const raycastCenterObjectHit = (): Vec3Tuple | null => {
    const rayCam =
      layoutRef.current === 'single' && projRef.current === 'orthographic'
        ? orthoCameraRef.current
        : perspCameraRef.current;
    if (!rayCam) return null;

    rayCam.updateMatrixWorld(true);
    rayCam.updateProjectionMatrix();

    const targets: THREE.Object3D[] = [];
    const partGroup = partGroupRef.current;
    if (partGroup && partGroup.visible) {
      for (const child of partGroup.children) {
        if (child instanceof THREE.Mesh && child.visible && child.userData?.partId) {
          child.updateWorldMatrix(true, false);
          targets.push(child);
        }
      }
    }

    const dGroup = destructionGroupRef.current;
    if (dGroup && dGroup.visible) {
      for (const child of dGroup.children) {
        if (!child.visible) continue;
        if (child instanceof THREE.Mesh) {
          child.updateWorldMatrix(true, false);
          targets.push(child);
        } else if (child instanceof THREE.Group) {
          for (const sub of child.children) {
            if (sub instanceof THREE.Mesh && sub.visible) {
              sub.updateWorldMatrix(true, false);
              targets.push(sub);
            }
          }
        }
      }
    }

    if (targets.length === 0) return null;

    const raycaster = centerRaycasterRef.current;
    raycaster.setFromCamera(centerNdcRef.current, rayCam);
    const hits = raycaster.intersectObjects(targets, false);
    for (const hit of hits) {
      if (
        hit.distance > 0 &&
        Number.isFinite(hit.point.x) &&
        Number.isFinite(hit.point.y) &&
        Number.isFinite(hit.point.z)
      ) {
        return [hit.point.x, hit.point.y, hit.point.z];
      }
    }
    return null;
  };

  const computePartsFitBounds = (targetParts: CadPart[]) => {
    const visible = targetParts.filter((p) => p.visible);
    if (visible.length === 0) return null;

    let minX = Infinity,
      minY = Infinity,
      minZ = Infinity;
    let maxX = -Infinity,
      maxY = -Infinity,
      maxZ = -Infinity;

    for (const p of visible) {
      const b = p.mesh.boundingBox;
      const sx = Math.abs(p.scale[0]);
      const sy = Math.abs(p.scale[1]);
      const sz = Math.abs(p.scale[2]);
      const px = p.position[0];
      const py = p.position[1];
      const pz = p.position[2];

      minX = Math.min(minX, px + b.min[0] * sx);
      minY = Math.min(minY, py + b.min[1] * sy);
      minZ = Math.min(minZ, pz + b.min[2] * sz);
      maxX = Math.max(maxX, px + b.max[0] * sx);
      maxY = Math.max(maxY, py + b.max[1] * sy);
      maxZ = Math.max(maxZ, pz + b.max[2] * sz);
    }

    if (
      !Number.isFinite(minX) ||
      !Number.isFinite(minY) ||
      !Number.isFinite(minZ) ||
      !Number.isFinite(maxX) ||
      !Number.isFinite(maxY) ||
      !Number.isFinite(maxZ)
    ) {
      return null;
    }

    const cx = 0.5 * (minX + maxX);
    const cy = 0.5 * (minY + maxY);
    const cz = 0.5 * (minZ + maxZ);
    const dx = maxX - minX;
    const dy = maxY - minY;
    const dz = maxZ - minZ;
    const diag = Math.sqrt(dx * dx + dy * dy + dz * dz);
    const r = Math.max(0.035, Math.min(4.0, diag * 1.18));
    return { cx, cy, cz, diag, r };
  };

  const fitCameraToParts = (targetParts: CadPart[]) => {
    const bounds = computePartsFitBounds(targetParts);
    if (!bounds) return;
    const { cx, cy, cz, r } = bounds;

    // Reset / fit all 4 independent cameras to object center and fitting radius
    viewsCameraRef.current.perspective.target.set(cx, cy, cz);
    viewsCameraRef.current.perspective.theta = WGPU_ISO_THETA;
    viewsCameraRef.current.perspective.phi = WGPU_ISO_PHI;
    viewsCameraRef.current.perspective.radius = r;

    viewsCameraRef.current.top.target.set(cx, cy, cz);
    viewsCameraRef.current.top.radius = r;

    viewsCameraRef.current.right.target.set(cx, cy, cz);
    viewsCameraRef.current.right.radius = r;

    viewsCameraRef.current.front.target.set(cx, cy, cz);
    viewsCameraRef.current.front.radius = r;

    orbitRef.current.target.set(cx, cy, cz);
    orbitRef.current.theta = WGPU_ISO_THETA;
    orbitRef.current.phi = WGPU_ISO_PHI;
    orbitRef.current.radius = r;
    orbitRef.current.dragAnchor = null;
    orbitRef.current.pivot = [0, 0, 0];
    orbitRef.current.pivotSource = 'idle';
    setIsOrbiting(false);

    syncCamerasFromOrbit();
  };

  // Initialize Three.js WebGLRenderer & WGPU-Matched Studio Lighting
  useEffect(() => {
    const container = containerRef.current;
    if (!container) return;

    const width = Math.max(1, container.clientWidth);
    const height = Math.max(1, container.clientHeight);

    const scene = new THREE.Scene();
    // Matches exact Windows WGPU offscreen render slate background (#262b33 = RGB(38, 43, 51))
    scene.background = new THREE.Color(0x262b33);
    sceneRef.current = scene;

    // Matches Windows WGPU PerspectiveCamera FOV = 45 deg
    const perspCam = new THREE.PerspectiveCamera(45, width / height, 0.001, 50);
    perspCameraRef.current = perspCam;

    const orthoCam = new THREE.OrthographicCamera(
      -0.2,
      0.2,
      0.15,
      -0.15,
      0.001,
      50
    );
    orthoCameraRef.current = orthoCam;

    const renderer = new THREE.WebGLRenderer({
      antialias: true,
      powerPreference: 'high-performance',
      preserveDrawingBuffer: true,
      stencil: true,
    });
    renderer.localClippingEnabled = true;

    const gl = renderer.getContext();
    const debugInfo = gl.getExtension('WEBGL_debug_renderer_info');
    const rendererStr = debugInfo
      ? gl.getParameter(debugInfo.UNMASKED_RENDERER_WEBGL)
      : '';
    const isSoftwareGl = /SwiftShader|llvmpipe|Software|Microsoft Basic Render/i.test(
      rendererStr
    );

    renderer.setSize(width, height);
    renderer.setPixelRatio(
      isSoftwareGl ? 1 : Math.min(window.devicePixelRatio, 2)
    );
    renderer.toneMapping = THREE.ACESFilmicToneMapping;
    renderer.toneMappingExposure = 1.15;
    renderer.shadowMap.enabled = !isSoftwareGl;
    renderer.shadowMap.type = THREE.PCFSoftShadowMap;

    container.innerHTML = '';
    container.appendChild(renderer.domElement);
    rendererRef.current = renderer;

    const handleNativeMiddleDown = (e: MouseEvent) => {
      if (e.button === 1) {
        e.preventDefault();
      }
    };
    container.addEventListener('mousedown', handleNativeMiddleDown, { passive: false });
    container.addEventListener('auxclick', handleNativeMiddleDown, { passive: false });

    const pmremGenerator = new THREE.PMREMGenerator(renderer);
    scene.environment = pmremGenerator.fromScene(
      new RoomEnvironment(),
      0.04
    ).texture;

    // Precision CAD Reference Grid & Coordinate Axes (hidden in Windows WGPU preview mode)
    const gridHelper = new THREE.GridHelper(1.2, 24, 0x38bdf8, 0x2e3543);
    gridHelper.position.y = -0.0002;
    gridHelper.visible = showReferenceGrid;
    scene.add(gridHelper);
    gridHelperRef.current = gridHelper;

    const axesHelper = new THREE.AxesHelper(0.08);
    axesHelper.position.set(0, 0.0004, 0);
    axesHelper.visible = showReferenceGrid;
    scene.add(axesHelper);
    axesHelperRef.current = axesHelper;

    // WGPU Blinn-Phong / Studio Key + Fill + Rim Lights
    const ambientLight = new THREE.AmbientLight(0xdbeafe, 0.55);
    scene.add(ambientLight);

    const keyLight = new THREE.DirectionalLight(0xffffff, 1.85);
    keyLight.position.set(0.5, 0.85, 0.6);
    if (!isSoftwareGl) {
      keyLight.castShadow = true;
      keyLight.shadow.mapSize.width = 1024;
      keyLight.shadow.mapSize.height = 1024;
    }
    scene.add(keyLight);

    const fillLight = new THREE.DirectionalLight(0x93c5fd, 0.85);
    fillLight.position.set(-0.6, 0.35, -0.45);
    scene.add(fillLight);

    const rimLight = new THREE.DirectionalLight(0xfde68a, 0.55);
    rimLight.position.set(0.1, -0.6, -0.6);
    scene.add(rimLight);

    const partGroup = new THREE.Group();
    scene.add(partGroup);
    partGroupRef.current = partGroup;

    const sectionCapGroup = new THREE.Group();
    sectionCapGroup.visible = false;
    scene.add(sectionCapGroup);
    sectionCapGroupRef.current = sectionCapGroup;
    const sectionCapGeom = new THREE.PlaneGeometry(1, 1);
    sectionCapGeomRef.current = sectionCapGeom;
    const sectionCapMat = new THREE.MeshStandardMaterial({
      color: new THREE.Color('#f97316'),
      emissive: new THREE.Color('#f97316'),
      emissiveIntensity: 0.35,
      roughness: 0.55,
      metalness: 0.05,
      side: THREE.FrontSide,
      stencilWrite: true,
      stencilRef: 0,
      stencilFunc: THREE.NotEqualStencilFunc,
      stencilFail: THREE.ZeroStencilOp,
      stencilZFail: THREE.ZeroStencilOp,
      stencilZPass: THREE.ZeroStencilOp,
    });
    sectionCapMatRef.current = sectionCapMat;

    const jointGroup = new THREE.Group();
    scene.add(jointGroup);
    jointGroupRef.current = jointGroup;

    const forceVectorGroup = new THREE.Group();
    scene.add(forceVectorGroup);
    forceVectorGroupRef.current = forceVectorGroup;

    const destructionGroup = new THREE.Group();
    scene.add(destructionGroup);
    destructionGroupRef.current = destructionGroup;

    const destructionBench = new THREE.Group();
    destructionBench.visible = false;
    scene.add(destructionBench);
    destructionBenchRef.current = destructionBench;

    // Reusable sparks streak line buffer (up to 160 metallic sparks, zero per-frame allocation)
    const maxSparks = 160;
    const sparkPosArr = new Float32Array(maxSparks * 2 * 3);
    const sparkColArr = new Float32Array(maxSparks * 2 * 3);
    const sparkGeom = new THREE.BufferGeometry();
    sparkGeom.setAttribute('position', new THREE.BufferAttribute(sparkPosArr, 3));
    sparkGeom.setAttribute('color', new THREE.BufferAttribute(sparkColArr, 3));
    sparkGeom.setDrawRange(0, 0);
    const sparkMat = new THREE.LineBasicMaterial({
      vertexColors: true,
      transparent: true,
      opacity: 0.95,
    });
    const sparksLine = new THREE.LineSegments(sparkGeom, sparkMat);
    sparksLine.frustumCulled = false;
    scene.add(sparksLine);
    sparksLineRef.current = sparksLine;

    // ZBrush Dual-Ring 3D Surface Brush Cursor + Mirror Symmetry Ring
    const buildBrushRingHelper = (hexColor: number) => {
      const g = new THREE.Group();
      const segs = 48;
      const outerPts: THREE.Vector3[] = [];
      const innerPts: THREE.Vector3[] = [];
      for (let i = 0; i <= segs; i++) {
        const a = (i / segs) * Math.PI * 2;
        outerPts.push(new THREE.Vector3(Math.cos(a), Math.sin(a), 0.0004));
        innerPts.push(new THREE.Vector3(Math.cos(a) * 0.48, Math.sin(a) * 0.48, 0.0005));
      }
      const outerGeom = new THREE.BufferGeometry().setFromPoints(outerPts);
      const innerGeom = new THREE.BufferGeometry().setFromPoints(innerPts);
      const pinGeom = new THREE.BufferGeometry().setFromPoints([
        new THREE.Vector3(0, 0, 0),
        new THREE.Vector3(0, 0, 0.45),
      ]);
      const outerMat = new THREE.LineBasicMaterial({
        color: hexColor,
        depthTest: false,
        transparent: true,
        opacity: 0.95,
      });
      const innerMat = new THREE.LineBasicMaterial({
        color: hexColor,
        depthTest: false,
        transparent: true,
        opacity: 0.55,
      });
      const outerLine = new THREE.Line(outerGeom, outerMat);
      const innerLine = new THREE.Line(innerGeom, innerMat);
      const pinLine = new THREE.Line(pinGeom, outerMat);
      outerLine.renderOrder = 999;
      innerLine.renderOrder = 999;
      pinLine.renderOrder = 999;
      g.add(outerLine, innerLine, pinLine);
      g.visible = false;
      return g;
    };

    const cursorRoot = new THREE.Group();
    const primaryCursor = buildBrushRingHelper(0xf43f5e);
    const mirrorCursor = buildBrushRingHelper(0xd946ef);
    cursorRoot.add(primaryCursor, mirrorCursor);
    scene.add(cursorRoot);
    sculptCursorGroupRef.current = cursorRoot;
    sculptPrimaryCursorRef.current = primaryCursor;
    sculptMirrorCursorRef.current = mirrorCursor;

    syncCamerasFromOrbit();

    const projectScratchA = new THREE.Vector3();
    const projectScratchO = new THREE.Vector3();
    const projectScratchOut = new THREE.Vector3();

    const renderForceCalloutOverlay = (
      cam: THREE.Camera,
      vpX: number,
      vpY: number,
      vpW: number,
      vpH: number,
      fullW: number,
      fullH: number
    ) => {
      const overlayCanvas = forceLabelCanvasRef.current;
      if (!overlayCanvas) return;
      const dpr = Math.min(window.devicePixelRatio || 1, 2);
      const targetW = Math.max(1, Math.round(fullW * dpr));
      const targetH = Math.max(1, Math.round(fullH * dpr));
      if (overlayCanvas.width !== targetW || overlayCanvas.height !== targetH) {
        overlayCanvas.width = targetW;
        overlayCanvas.height = targetH;
      }
      const ctx = overlayCanvas.getContext('2d');
      if (!ctx) return;

      ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
      ctx.clearRect(0, 0, fullW, fullH);

      const anchors = forceCalloutAnchorsRef.current;
      if (!showForceVectorsRef.current || anchors.length === 0) {
        forcePlacedCalloutsRef.current = [];
        forceProjectedTargetsRef.current = [];
        return;
      }

      const categoryFilter = forceCategoryFilterRef.current;
      const projectPt = (
        world: [number, number, number],
        scratch: THREE.Vector3
      ): { x: number; y: number; inFront: boolean } => {
        scratch.set(world[0], world[1], world[2]).project(cam);
        return {
          x: vpX + (scratch.x * 0.5 + 0.5) * vpW,
          y: vpY + (-scratch.y * 0.5 + 0.5) * vpH,
          inFront: scratch.z >= -1 && scratch.z <= 1,
        };
      };

      const projectedTargets: ProjectedForceHitTarget[] = [];
      const projectedMap = new Map<
        string,
        { ax: number; ay: number; ox: number; oy: number; dirX: number; dirY: number }
      >();

      for (const a of anchors) {
        if (!categoryFilter[a.category]) continue;
        const pa = projectPt(a.worldAnchor, projectScratchA);
        if (!pa.inFront) continue;
        const po = projectPt(a.worldOrigin, projectScratchO);
        const pout = projectPt(
          [
            a.worldAnchor[0] + a.worldOutward[0] * 0.01,
            a.worldAnchor[1] + a.worldOutward[1] * 0.01,
            a.worldAnchor[2] + a.worldOutward[2] * 0.01,
          ],
          projectScratchOut
        );
        const rawDx = pout.x - pa.x;
        const rawDy = pout.y - pa.y;
        const dLen = Math.hypot(rawDx, rawDy);
        const dirX = dLen > 1e-4 ? rawDx / dLen : 0;
        const dirY = dLen > 1e-4 ? rawDy / dLen : 0;

        projectedTargets.push({
          id: a.id,
          ax: pa.x,
          ay: pa.y,
          ox: po.inFront ? po.x : pa.x,
          oy: po.inFront ? po.y : pa.y,
        });
        projectedMap.set(a.id, {
          ax: pa.x,
          ay: pa.y,
          ox: po.inFront ? po.x : pa.x,
          oy: po.inFront ? po.y : pa.y,
          dirX,
          dirY,
        });
      }

      forceProjectedTargetsRef.current = projectedTargets;

      const selection = selectForceCalloutCandidates({
        anchors,
        mode: forceLabelModeRef.current,
        categoryFilter,
        hoveredId: hoveredForceIdRef.current,
        maxAutoLabels: vpW < 520 ? 4 : 6,
      });

      if (selection.selected.length === 0) {
        forcePlacedCalloutsRef.current = [];
        return;
      }

      const screenCandidates: ScreenCalloutCandidate[] = [];
      for (const item of selection.selected) {
        const proj = projectedMap.get(item.anchor.id);
        if (!proj) continue;
        const measured = measureCalloutPillSize(
          ctx,
          item.anchor.label,
          item.duplicateCount
        );
        screenCandidates.push({
          id: item.anchor.id,
          category: item.anchor.category,
          label: item.anchor.label,
          duplicateCount: item.duplicateCount,
          colorHex: item.anchor.colorHex,
          ax: proj.ax,
          ay: proj.ay,
          ox: proj.ox,
          oy: proj.oy,
          dirX: proj.dirX,
          dirY: proj.dirY,
          width: measured.width,
          height: measured.height,
          priority: item.priority,
          hovered: item.hovered,
        });
      }

      const placed = layoutScreenCallouts(screenCandidates, {
        x: vpX,
        y: vpY,
        width: vpW,
        height: vpH,
        padTop: 56,
        padRight: 16,
        padBottom: 56,
        padLeft: 16,
      });

      forcePlacedCalloutsRef.current = placed;
      drawPlacedForceCallouts(ctx, placed, hoveredForceIdRef.current, {
        x: vpX,
        y: vpY,
        width: vpW,
        height: vpH,
      });
    };

    const getCompositedCaptureCanvas = (glCanvas: HTMLCanvasElement): HTMLCanvasElement => {
      const overlayCanvas = forceLabelCanvasRef.current;
      if (
        !overlayCanvas ||
        !showForceVectorsRef.current ||
        forcePlacedCalloutsRef.current.length === 0
      ) {
        return glCanvas;
      }
      const out = document.createElement('canvas');
      out.width = Math.max(1, glCanvas.width || glCanvas.clientWidth || 800);
      out.height = Math.max(1, glCanvas.height || glCanvas.clientHeight || 600);
      const outCtx = out.getContext('2d');
      if (!outCtx) return glCanvas;
      outCtx.drawImage(glCanvas, 0, 0, out.width, out.height);
      outCtx.drawImage(overlayCanvas, 0, 0, out.width, out.height);
      return out;
    };

    const performViewportCapture = (
      captureOptions?: CaptureViewportOptions
    ): CaptureViewportResult | null => {
      if (!rendererRef.current) return null;
      const glCanvas = rendererRef.current.domElement;

      const requestedSlot = resolveRequestedViewSlot({
        cameraPreset: captureOptions?.cameraPreset,
        view: captureOptions?.view,
        cameraAzimuthDeg: captureOptions?.cameraAzimuthDeg,
        cameraElevationDeg: captureOptions?.cameraElevationDeg,
        activeViewportView: activeViewRef.current,
      });

      const hasExplicitCameraRequest = Boolean(
        captureOptions?.cameraPreset ||
          captureOptions?.view ||
          typeof captureOptions?.cameraAzimuthDeg === 'number' ||
          typeof captureOptions?.cameraElevationDeg === 'number'
      );

      // If an explicit view preset or angle was requested (e.g. side view 'right'/'side', 'front', 'top', 'left', 'back'),
      // orient a capture camera to that exact viewpoint and render the 3D scene before capturing.
      if (hasExplicitCameraRequest && sceneRef.current && perspCameraRef.current) {
        const w = Math.max(1, container.clientWidth);
        const h = Math.max(1, container.clientHeight);
        const vPersp = viewsCameraRef.current.perspective;
        const target = vPersp.target.clone();
        const dist = Math.max(0.02, vPersp.radius);

        const prevPos = perspCameraRef.current.position.clone();
        const prevUp = perspCameraRef.current.up.clone();
        const prevQuat = perspCameraRef.current.quaternion.clone();

        if (requestedSlot === 'right') {
          perspCameraRef.current.position.set(target.x + dist, target.y, target.z);
          perspCameraRef.current.up.set(0, 1, 0);
        } else if (requestedSlot === 'left') {
          perspCameraRef.current.position.set(target.x - dist, target.y, target.z);
          perspCameraRef.current.up.set(0, 1, 0);
        } else if (requestedSlot === 'front') {
          perspCameraRef.current.position.set(target.x, target.y, target.z + dist);
          perspCameraRef.current.up.set(0, 1, 0);
        } else if (requestedSlot === 'back') {
          perspCameraRef.current.position.set(target.x, target.y, target.z - dist);
          perspCameraRef.current.up.set(0, 1, 0);
        } else if (requestedSlot === 'top') {
          perspCameraRef.current.position.set(target.x, target.y + dist, target.z);
          perspCameraRef.current.up.set(0, 0, -1);
        } else {
          const theta = vPersp.theta ?? WGPU_ISO_THETA;
          const phi = vPersp.phi ?? WGPU_ISO_PHI;
          const { up } = computeOrbitCameraBasis(theta, phi);
          perspCameraRef.current.position.set(
            target.x + dist * Math.sin(phi) * Math.cos(theta),
            target.y + dist * Math.cos(phi),
            target.z + dist * Math.sin(phi) * Math.sin(theta)
          );
          perspCameraRef.current.up.set(up[0], up[1], up[2]);
        }

        perspCameraRef.current.lookAt(target);
        perspCameraRef.current.aspect = w / h;
        perspCameraRef.current.updateProjectionMatrix();

        // Ensure shaded surfaces are visible during capture even if user was in an ortho wireframe pane
        if (partGroupRef.current) {
          partGroupRef.current.traverse((child) => {
            if (child instanceof THREE.Mesh && child.userData?.partId) {
              child.material.visible = true;
            }
          });
        }

        rendererRef.current.setScissorTest(false);
        rendererRef.current.setViewport(0, 0, w, h);
        rendererRef.current.render(sceneRef.current, perspCameraRef.current);
        renderForceCalloutOverlay(perspCameraRef.current, 0, 0, w, h, w, h);

        // Restore camera transform state
        perspCameraRef.current.position.copy(prevPos);
        perspCameraRef.current.up.copy(prevUp);
        perspCameraRef.current.quaternion.copy(prevQuat);
        perspCameraRef.current.updateProjectionMatrix();
      }

      const captureSourceCanvas = getCompositedCaptureCanvas(glCanvas);

      // Check if a matching reference image exists for the requested view
      const selectedRef =
        captureOptions?.includeReference === false
          ? null
          : selectReferenceForCapture(referenceStateRef.current, {
              cameraPreset: captureOptions?.cameraPreset,
              view: captureOptions?.view,
              cameraAzimuthDeg: captureOptions?.cameraAzimuthDeg,
              cameraElevationDeg: captureOptions?.cameraElevationDeg,
              activeViewportView: activeViewRef.current,
            });

      if (selectedRef) {
        const refImg = getCachedReferenceImageElement(selectedRef.entry.dataUrl);
        if (refImg) {
          const comp = compositeReferenceLeftOfCadCanvas(
            refImg,
            selectedRef.entry.width,
            selectedRef.entry.height,
            captureSourceCanvas,
            getReferenceSlotLabelRu(selectedRef.matchedSlot)
          );
          if (hasExplicitCameraRequest) {
            renderOnceRef.current?.();
          }
          return {
            dataUrl: comp.dataUrl,
            width: comp.width,
            height: comp.height,
            requestedSlot,
            matchedSlot: selectedRef.matchedSlot,
            referenceAttached: true,
          };
        }
      }

      const rawDataUrl = captureSourceCanvas.toDataURL('image/png');
      const rawW = Math.max(1, captureSourceCanvas.width || captureSourceCanvas.clientWidth || 800);
      const rawH = Math.max(1, captureSourceCanvas.height || captureSourceCanvas.clientHeight || 600);
      if (hasExplicitCameraRequest) {
        renderOnceRef.current?.();
      }
      return {
        dataUrl: rawDataUrl,
        width: rawW,
        height: rawH,
        requestedSlot,
        matchedSlot: null,
        referenceAttached: false,
      };
    };

    if (onRegisterCapture) {
      onRegisterCapture(
        (opts) => performViewportCapture(opts)?.dataUrl ?? null,
        (opts) => performViewportCapture(opts)
      );
    }

    const quadCam = new THREE.OrthographicCamera(
      -0.15,
      0.15,
      0.15,
      -0.15,
      0.001,
      100
    );

    const applyOrthoPose = (
      viewId: OrthoViewId,
      target: THREE.Vector3,
      radius: number,
      aspect: number
    ) => {
      const pose = computeOrthoCameraPose(
        viewId,
        [target.x, target.y, target.z],
        radius,
        aspect
      );
      quadCam.left = pose.left;
      quadCam.right = pose.right;
      quadCam.top = pose.top;
      quadCam.bottom = pose.bottom;
      quadCam.near = pose.near;
      quadCam.far = pose.far;
      quadCam.position.set(pose.position[0], pose.position[1], pose.position[2]);
      quadCam.up.set(pose.up[0], pose.up[1], pose.up[2]);
      quadCam.lookAt(pose.target[0], pose.target[1], pose.target[2]);
      quadCam.updateProjectionMatrix();
    };

    let frameCount = 0;
    let lastFpsTime = performance.now();
    let animId = 0;
    let timeoutId = 0;
    let disposed = false;

    const scheduleAfterDraw = (cb: () => void) => {
      const glCtx = renderer.getContext() as WebGL2RenderingContext;
      if (glCtx && typeof glCtx.fenceSync === 'function') {
        const sync = glCtx.fenceSync(glCtx.SYNC_GPU_COMMANDS_COMPLETE, 0);
        glCtx.flush();
        const poll = () => {
          if (disposed) {
            if (sync) glCtx.deleteSync(sync);
            return;
          }
          const state = sync && glCtx.getSyncParameter(sync, glCtx.SYNC_STATUS);
          if (state === glCtx.UNSIGNALED) {
            timeoutId = window.setTimeout(poll, 5);
          } else {
            if (sync) glCtx.deleteSync(sync);
            timeoutId = window.setTimeout(cb, 30);
          }
        };
        timeoutId = window.setTimeout(poll, 5);
      } else {
        timeoutId = window.setTimeout(cb, 30);
      }
    };

    const renderFrame = () => {
      if (disposed) return;
      const w = Math.max(1, container.clientWidth);
      const h = Math.max(1, container.clientHeight);
      const activeCam =
        projRef.current === 'orthographic' ? orthoCam : perspCam;

      const isWireframeMode = renderModeRef.current === 'wireframe';

      const setC4dWireframeOnly = (wireframeOnly: boolean) => {
        if (sectionCapGroupRef.current) {
          sectionCapGroupRef.current.visible =
            !wireframeOnly && sectionEnabledRef.current;
        }
        if (!partGroupRef.current) return;
        partGroupRef.current.traverse((child) => {
          if (child instanceof THREE.Mesh && child.userData?.partId) {
            child.material.visible = !wireframeOnly;
          }
          if (child.userData?.isC4dLines) {
            child.visible = wireframeOnly || isWireframeMode;
          }
          if (child.userData?.isSectionStencil) {
            child.visible = !wireframeOnly && sectionEnabledRef.current;
          }
          if (
            child.userData?.isWfOverlay ||
            child.userData?.isBackfacesOverlay ||
            child.userData?.isBoundaryOverlay ||
            child.userData?.isCadEdgesOverlay
          ) {
            child.visible = !wireframeOnly;
          }
        });
      };

      if (layoutRef.current === 'single') {
        renderer.setScissorTest(false);
        renderer.setViewport(0, 0, w, h);
        const aspect = w / h;

        if (activeViewRef.current === 'perspective') {
          const v = viewsCameraRef.current.perspective;
          const theta = v.theta ?? WGPU_ISO_THETA;
          const phi = v.phi ?? WGPU_ISO_PHI;
          applyPerspectiveCameras(v.target, v.radius, theta, phi, aspect);

          setC4dWireframeOnly(isWireframeMode);
          renderer.render(scene, activeCam);
          renderForceCalloutOverlay(activeCam, 0, 0, w, h, w, h);
        } else {
          setC4dWireframeOnly(true);
          const orthoViewId = activeViewRef.current as OrthoViewId;
          const v = viewsCameraRef.current[orthoViewId];
          applyOrthoPose(orthoViewId, v.target, v.radius, aspect);
          renderer.render(scene, quadCam);
          renderForceCalloutOverlay(quadCam, 0, 0, w, h, w, h);
          setC4dWireframeOnly(isWireframeMode);
        }
      } else {
        renderer.setScissorTest(true);
        const halfW = Math.floor(w / 2);
        const halfH = Math.floor(h / 2);
        const aspect = Math.max(1, halfW) / Math.max(1, halfH);

        renderer.setViewport(0, halfH, halfW, halfH);
        renderer.setScissor(0, halfH, halfW, halfH);
        const vPersp = viewsCameraRef.current.perspective;
        const theta = vPersp.theta ?? WGPU_ISO_THETA;
        const phi = vPersp.phi ?? WGPU_ISO_PHI;
        applyPerspectiveCameras(vPersp.target, vPersp.radius, theta, phi, aspect);
        setC4dWireframeOnly(isWireframeMode);
        renderer.render(scene, perspCam);
        renderForceCalloutOverlay(perspCam, 0, 0, halfW, halfH, w, h);

        const orthoQuads: { x: number; y: number; id: OrthoViewId }[] = [
          { x: halfW, y: halfH, id: 'top' },
          { x: 0, y: 0, id: 'right' },
          { x: halfW, y: 0, id: 'front' },
        ];

        setC4dWireframeOnly(true);
        for (const q of orthoQuads) {
          renderer.setViewport(q.x, q.y, halfW, halfH);
          renderer.setScissor(q.x, q.y, halfW, halfH);
          const v = viewsCameraRef.current[q.id];
          applyOrthoPose(q.id, v.target, v.radius, aspect);
          renderer.render(scene, quadCam);
        }
        setC4dWireframeOnly(isWireframeMode);
      }
    };

    renderOnceRef.current = renderFrame;

    const animate = () => {
      if (disposed) return;
      frameCount++;
      const now = performance.now();
      if (now - lastFpsTime >= 500) {
        onFpsUpdate(Math.round((frameCount * 1000) / (now - lastFpsTime)));
        frameCount = 0;
        lastFpsTime = now;
      }

      renderFrame();

      if (isSoftwareGl) {
        scheduleAfterDraw(animate);
      } else {
        animId = requestAnimationFrame(animate);
      }
    };

    // Defer initial draw until sibling useEffects mount parts & fit camera
    animId = requestAnimationFrame(animate);

    const resizeObserver = new ResizeObserver(() => {
      if (!container || !rendererRef.current) return;
      const nw = Math.max(1, container.clientWidth);
      const nh = Math.max(1, container.clientHeight);
      rendererRef.current.setSize(nw, nh);
      syncCamerasFromOrbit();
      renderOnceRef.current?.();
    });
    resizeObserver.observe(container);

    return () => {
      disposed = true;
      renderOnceRef.current = null;
      cancelAnimationFrame(animId);
      if (sculptDragRafRef.current) cancelAnimationFrame(sculptDragRafRef.current);
      if (sculptHoverRafRef.current) cancelAnimationFrame(sculptHoverRafRef.current);
      clearTimeout(timeoutId);
      resizeObserver.disconnect();
      container.removeEventListener('mousedown', handleNativeMiddleDown);
      container.removeEventListener('auxclick', handleNativeMiddleDown);
      for (const ch of sectionCapGroup.children) {
        if (
          ch instanceof THREE.Mesh &&
          ch.material instanceof THREE.Material &&
          ch.material !== sectionCapMat
        ) {
          ch.material.dispose();
        }
      }
      sectionCapGeom.dispose();
      sectionCapMat.dispose();
      sectionCapGeomRef.current = null;
      sectionCapMatRef.current = null;
      sectionCapGroupRef.current = null;
      for (const entry of partMeshCacheRef.current.values()) {
        disposePartMeshTree(entry.mesh);
      }
      partMeshCacheRef.current.clear();
      forceVectorSigRef.current = '';
      pmremGenerator.dispose();
      renderer.dispose();
      renderer.forceContextLoss();
    };
  }, []);

  // Auto-fit camera when preset/fitTrigger changes
  useEffect(() => {
    fitCameraToParts(parts);
    renderOnceRef.current?.();
  }, [fitTrigger]);

  // Synchronize Three.js part meshes incrementally: fast transform-only updates during
  // physics playback (zero geometry/EdgesGeometry rebuilds), full rebuild only when a
  // part's mesh data, material, selection, or render overlays actually change.
  useEffect(() => {
    const group = partGroupRef.current;
    if (!group) return;

    const cache = partMeshCacheRef.current;
    const activeIds = new Set<string>();
    let anyRebuilt = false;

    let sectionPartIndex = 0;
    for (const part of parts) {
      activeIds.add(part.id);
      const partStencilIdx = part.visible ? sectionPartIndex++ : -1;

      const matSpec = getMaterialById(part.materialId, materials);
      const effectiveColorHex = part.colorHex || matSpec.colorHex;
      const sculptMatcapPreset =
        activeWorkbench === 'sculpting' &&
        sculpting &&
        sculpting.config.clayMatcap !== 'cad_pbr' &&
        renderMode !== 'normals' &&
        renderMode !== 'fea_heatmap'
          ? SCULPT_MATCAP_CATALOG.find(
              (m) => m.id === sculpting.config.clayMatcap
            )
          : null;
      const sectionCapColorHex = resolvePartSectionCapColorHex(
        sculptMatcapPreset ? sculptMatcapPreset.colorHex : part.colorHex,
        matSpec.colorHex,
        DEFAULT_SECTION_PLANE.capColorHex
      );
      const isSelected = part.id === selectedPartId;
      const feaMaxStress =
        renderMode === 'fea_heatmap'
          ? (part.mesh.feaSurfaceMesh?.maxVonMisesMPa ??
              feaResult?.maxVonMisesMPa ??
              100)
          : 0;

      const styleKey = [
        renderMode,
        showCadEdges ? 1 : 0,
        effectiveColorHex,
        matSpec.roughness,
        matSpec.metalness,
        isSelected ? 1 : 0,
        renderMode === 'fea_heatmap' ? deformScale : 0,
        feaMaxStress,
        viewportLayout,
        activeView,
        activeWorkbench,
        sculpting?.config.clayMatcap ?? '',
        sculpting?.config.wireframeOverlay ? 1 : 0,
        partStencilIdx,
      ].join('|');

      const cached = cache.get(part.id);
      if (cached && cached.meshDataRef === part.mesh && cached.styleKey === styleKey) {
        cached.mesh.visible = part.visible;
        cached.mesh.position.set(part.position[0], part.position[1], part.position[2]);
        cached.mesh.rotation.set(part.rotation[0], part.rotation[1], part.rotation[2]);
        cached.mesh.scale.set(part.scale[0], part.scale[1], part.scale[2]);
        continue;
      }

      if (cached) {
        group.remove(cached.mesh);
        disposePartMeshTree(cached.mesh);
        cache.delete(part.id);
      }

      if (!part.visible) {
        anyRebuilt = true;
        continue;
      }

      anyRebuilt = true;
      const useFeaSurface =
        renderMode === 'fea_heatmap' && Boolean(part.mesh.feaSurfaceMesh);
      const renderSource = useFeaSurface ? part.mesh.feaSurfaceMesh! : part.mesh;

      const geom = new THREE.BufferGeometry();
      const verts = new Float32Array(renderSource.vertices);

      if (
        renderMode === 'fea_heatmap' &&
        renderSource.feaDisplacements &&
        renderSource.feaDisplacements.length === verts.length
      ) {
        const disp = renderSource.feaDisplacements;
        for (let i = 0; i < verts.length; i++) {
          verts[i] += disp[i] * deformScale;
        }
      }

      geom.setAttribute('position', new THREE.BufferAttribute(verts, 3));
      geom.setAttribute(
        'normal',
        new THREE.BufferAttribute(renderSource.normals, 3)
      );
      geom.setIndex(new THREE.BufferAttribute(renderSource.indices, 1));

      let material: THREE.Material;

      if (renderMode === 'normals') {
        // Matches WGPU World-Space Normals shader (rgb = normalize(worldNormal) * 0.5 + 0.5)
        material = createWorldSpaceNormalMaterial();
      } else if (renderMode === 'backfaces') {
        // Matches WGPU Backfaces shader: normal metallic shaded front-faces, bright #ff007f magenta on back-faces
        material = new THREE.MeshStandardMaterial({
          color: new THREE.Color(effectiveColorHex),
          roughness: matSpec.roughness,
          metalness: matSpec.metalness,
          side: THREE.FrontSide,
        });
      } else if (renderMode === 'boundary_edges') {
        // Matches WGPU Boundary Edges mode: slate body so #ffd700 yellow open boundary edges stand out
        material = new THREE.MeshStandardMaterial({
          color: new THREE.Color(effectiveColorHex),
          roughness: matSpec.roughness,
          metalness: matSpec.metalness,
        });
      } else if (renderMode === 'wireframe') {
        // WGPU Wireframe mode: shaded steel solid + crisp dark triangulation lines
        material = new THREE.MeshStandardMaterial({
          color: new THREE.Color(effectiveColorHex),
          roughness: matSpec.roughness,
          metalness: matSpec.metalness,
          polygonOffset: true,
          polygonOffsetFactor: 1,
          polygonOffsetUnits: 1,
        });
      } else if (renderMode === 'fea_heatmap' && renderSource.feaStressMPa) {
        const stresses = renderSource.feaStressMPa;
        const maxStress = Math.max(
          part.mesh.feaSurfaceMesh?.maxVonMisesMPa ??
            feaResult?.maxVonMisesMPa ??
            100,
          1e-3
        );
        const colors = new Float32Array(renderSource.vertexCount * 3);

        for (let i = 0; i < renderSource.vertexCount; i++) {
          const [r, g, b] = vonMisesToRgb(stresses[i] / maxStress);
          colors[i * 3] = r;
          colors[i * 3 + 1] = g;
          colors[i * 3 + 2] = b;
        }
        geom.setAttribute('color', new THREE.BufferAttribute(colors, 3));
        material = new THREE.MeshStandardMaterial({
          vertexColors: true,
          roughness: 0.35,
          metalness: 0.15,
        });
      } else {
        const isSculptMatcap =
          activeWorkbench === 'sculpting' &&
          sculpting &&
          sculpting.config.clayMatcap !== 'cad_pbr';
        const matcapPreset = isSculptMatcap
          ? SCULPT_MATCAP_CATALOG.find(
              (m) => m.id === sculpting.config.clayMatcap
            )
          : null;
        const matcapTex = matcapPreset
          ? getSculptMatcapTexture(matcapPreset.id)
          : null;

        if (matcapTex && renderMode === 'shaded') {
          material = new THREE.MeshMatcapMaterial({
            matcap: matcapTex,
            flatShading: false,
            polygonOffset: true,
            polygonOffsetFactor: 1,
            polygonOffsetUnits: 1,
          });
        } else {
          material = new THREE.MeshStandardMaterial({
            color: new THREE.Color(
              matcapPreset ? matcapPreset.colorHex : effectiveColorHex
            ),
            roughness: matcapPreset ? matcapPreset.roughness : matSpec.roughness,
            metalness: matcapPreset ? matcapPreset.metalness : matSpec.metalness,
            flatShading: renderMode === 'flat_shading',
            emissive: matcapPreset
              ? new THREE.Color(matcapPreset.emissiveHex)
              : isSelected
                ? new THREE.Color(0x1e293b)
                : new THREE.Color(0x000000),
            emissiveIntensity: matcapPreset ? 0.25 : isSelected ? 0.22 : 0,
            polygonOffset: true,
            polygonOffsetFactor: 1,
            polygonOffsetUnits: 1,
          });
        }
      }

      const meshObj = new THREE.Mesh(geom, material);
      meshObj.position.set(...part.position);
      meshObj.rotation.set(...part.rotation);
      meshObj.scale.set(...part.scale);
      meshObj.castShadow = true;
      meshObj.receiveShadow = true;
      meshObj.userData = {
        partId: part.id,
        basePositions: new Float32Array(renderSource.vertices),
        baseNormals: new Float32Array(renderSource.normals),
        baseColorHex: effectiveColorHex,
        sectionCapColorHex,
        baseRoughness: matSpec.roughness,
        baseMetalness: matSpec.metalness,
        vertexCount: renderSource.vertexCount,
        isDeformed: false,
      };

      // Cinema 4D Wireframe Overlay for Orthographic Viewports (built lazily only when needed!)
      if (
        renderMode === 'wireframe' ||
        viewportLayout === 'quad' ||
        activeView !== 'perspective'
      ) {
        const c4dWfGeom = new THREE.WireframeGeometry(geom);
        const c4dLinesMat = new THREE.LineBasicMaterial({
          color: 0x000000,
          linewidth: 1,
          transparent: false,
          depthTest: true,
        });
        const c4dLines = new THREE.LineSegments(c4dWfGeom, c4dLinesMat);
        c4dLines.renderOrder = 2;
        c4dLines.userData = { isC4dLines: true };
        c4dLines.visible = renderMode === 'wireframe' || activeView !== 'perspective';
        meshObj.add(c4dLines);
      }

      // 1. WGPU Wireframe Mode Overlay: full dark triangle wireframe matching `spur_gear_hub_keyway_wireframe.png`
      if (renderMode === 'wireframe') {
        const wfGeom = new THREE.WireframeGeometry(geom);
        const wfMat = new THREE.LineBasicMaterial({
          color: 0x141820,
          transparent: true,
          opacity: 0.82,
        });
        const wfMesh = new THREE.LineSegments(wfGeom, wfMat);
        wfMesh.userData = { isWfOverlay: true };
        meshObj.add(wfMesh);
      }

      // 2. WGPU Backfaces Mode Overlay: magenta #ff007f on all back-facing triangles (!gl_FrontFacing)
      if (renderMode === 'backfaces') {
        const bfMat = new THREE.MeshBasicMaterial({
          color: 0xff007f,
          side: THREE.BackSide,
          polygonOffset: true,
          polygonOffsetFactor: 1,
          polygonOffsetUnits: 1,
        });
        const bfMesh = new THREE.Mesh(geom, bfMat);
        bfMesh.userData = { isBackfacesOverlay: true };
        meshObj.add(bfMesh);
      }

      // 3. WGPU Boundary Edges Mode Overlay: bright #ffd700 yellow lines ONLY on open boundary edges
      if (
        renderMode === 'boundary_edges' &&
        part.mesh.boundaryEdgePositions &&
        part.mesh.boundaryEdgePositions.length > 0
      ) {
        const bGeom = new THREE.BufferGeometry();
        bGeom.setAttribute(
          'position',
          new THREE.BufferAttribute(part.mesh.boundaryEdgePositions, 3)
        );
        const bMat = new THREE.LineBasicMaterial({
          color: 0xffd700,
          linewidth: 2,
        });
        const bMesh = new THREE.LineSegments(bGeom, bMat);
        bMesh.userData = { isBoundaryOverlay: true };
        meshObj.add(bMesh);
      }

      // 4. Crisp CAD Feature Edges in Shaded / Flat / FEA modes (skipped in organic Sculpting workbench)
      if (
        showCadEdges &&
        activeWorkbench !== 'sculpting' &&
        (renderMode === 'shaded' ||
          renderMode === 'flat_shading' ||
          renderMode === 'fea_heatmap')
      ) {
        const edgesGeom = new THREE.EdgesGeometry(geom, 22);
        const edgesMat = new THREE.LineBasicMaterial({
          color: isSelected ? 0x38bdf8 : 0x141820,
          transparent: true,
          opacity: isSelected ? 0.65 : 0.42,
        });
        const edgesMesh = new THREE.LineSegments(edgesGeom, edgesMat);
        edgesMesh.userData = { isCadEdgesOverlay: true };
        meshObj.add(edgesMesh);
      }

      // 5. ZBrush Polyframe Overlay when enabled in Sculpting mode
      if (
        activeWorkbench === 'sculpting' &&
        sculpting?.config.wireframeOverlay &&
        renderMode !== 'wireframe'
      ) {
        const polyWfGeom = new THREE.WireframeGeometry(geom);
        const polyWfMat = new THREE.LineBasicMaterial({
          color: 0x1e1424,
          transparent: true,
          opacity: 0.32,
        });
        const polyWfMesh = new THREE.LineSegments(polyWfGeom, polyWfMat);
        polyWfMesh.userData = { isWfOverlay: true };
        meshObj.add(polyWfMesh);
      }

      // Stencil back/front helper meshes for solid colored cross-section capping
      meshObj.userData.sectionPartIndex = partStencilIdx;
      const backStencilMat = new THREE.MeshBasicMaterial({
        depthWrite: false,
        depthTest: false,
        colorWrite: false,
        side: THREE.BackSide,
        stencilWrite: true,
        stencilFunc: THREE.AlwaysStencilFunc,
        stencilFail: THREE.IncrementWrapStencilOp,
        stencilZFail: THREE.IncrementWrapStencilOp,
        stencilZPass: THREE.IncrementWrapStencilOp,
      });
      const backStencilMesh = new THREE.Mesh(geom, backStencilMat);
      backStencilMesh.renderOrder = partStencilIdx * 3 + 1;
      backStencilMesh.userData = { isSectionStencil: true };
      backStencilMesh.visible = false;
      meshObj.add(backStencilMesh);

      const frontStencilMat = new THREE.MeshBasicMaterial({
        depthWrite: false,
        depthTest: false,
        colorWrite: false,
        side: THREE.FrontSide,
        stencilWrite: true,
        stencilFunc: THREE.AlwaysStencilFunc,
        stencilFail: THREE.DecrementWrapStencilOp,
        stencilZFail: THREE.DecrementWrapStencilOp,
        stencilZPass: THREE.DecrementWrapStencilOp,
      });
      const frontStencilMesh = new THREE.Mesh(geom, frontStencilMat);
      frontStencilMesh.renderOrder = partStencilIdx * 3 + 2;
      frontStencilMesh.userData = { isSectionStencil: true };
      frontStencilMesh.visible = false;
      meshObj.add(frontStencilMesh);

      group.add(meshObj);
      cache.set(part.id, {
        mesh: meshObj,
        meshDataRef: part.mesh,
        styleKey,
      });
    }

    for (const [cachedId, cachedEntry] of Array.from(cache.entries())) {
      if (!activeIds.has(cachedId)) {
        group.remove(cachedEntry.mesh);
        disposePartMeshTree(cachedEntry.mesh);
        cache.delete(cachedId);
        anyRebuilt = true;
      }
    }

    if (anyRebuilt) {
      partMeshVersionRef.current += 1;
      renderOnceRef.current?.();
    }
  }, [
    parts,
    selectedPartId,
    renderMode,
    showCadEdges,
    materials,
    feaResult,
    deformScale,
    viewportLayout,
    activeView,
    activeWorkbench,
    sculpting?.config.clayMatcap,
    sculpting?.config.wireframeOverlay,
  ]);

  // Synchronize reference grid, axes, and kinematic joint axis arrows independently of per-frame part poses
  useEffect(() => {
    const jGroup = jointGroupRef.current;
    if (gridHelperRef.current) {
      gridHelperRef.current.visible = showReferenceGrid;
    }
    if (axesHelperRef.current) {
      axesHelperRef.current.visible = showReferenceGrid;
    }
    if (!jGroup) return;

    while (jGroup.children.length > 0) {
      jGroup.remove(jGroup.children[0]);
    }

    if (showReferenceGrid) {
      for (const j of joints) {
        const anchorVec = new THREE.Vector3(...j.anchor);
        const axisVec = new THREE.Vector3(...j.axis).normalize();
        const arrowColor =
          j.type === 'gear'
            ? 0xf59e0b
            : j.motorEnabled
              ? 0x10b981
              : 0x38bdf8;
        const arrow = new THREE.ArrowHelper(
          axisVec,
          anchorVec,
          0.035,
          arrowColor,
          0.008,
          0.005
        );
        jGroup.add(arrow);
      }
    }
    renderOnceRef.current?.();
  }, [joints, showReferenceGrid]);

  // Redraw 2D callout overlay immediately when user changes label mode
  useEffect(() => {
    forceLabelModeRef.current = forceLabelMode;
    renderOnceRef.current?.();
  }, [forceLabelMode]);

  // Render 3D force action vectors, curved torque arcs & FEA fixed support markers
  useEffect(() => {
    const fGroup = forceVectorGroupRef.current;
    if (!fGroup) return;

    const updateVectorCountsIfChanged = (
      nextCounts: Record<ForceVectorCategory, number>,
      total: number
    ) => {
      setForceVectorCounts((prev) => {
        if (
          prev.total === total &&
          prev.byCategory.applied_fea === nextCounts.applied_fea &&
          prev.byCategory.motor_drive === nextCounts.motor_drive &&
          prev.byCategory.contact === nextCounts.contact &&
          prev.byCategory.reaction === nextCounts.reaction
        ) {
          return prev;
        }
        return { total, byCategory: nextCounts };
      });
    };

    if (!showForceVectors || parts.length === 0) {
      forceCalloutAnchorsRef.current = [];
      hoveredForceIdRef.current = null;
      updateVectorCountsIfChanged(
        { applied_fea: 0, motor_drive: 0, contact: 0, reaction: 0 },
        0
      );
      if (forceVectorSigRef.current !== 'HIDDEN') {
        while (fGroup.children.length > 0) {
          fGroup.remove(fGroup.children[0]);
        }
        fGroup.visible = false;
        forceVectorSigRef.current = 'HIDDEN';
        if (!isSimulatingPhysics) renderOnceRef.current?.();
      }
      return;
    }

    let minX = Infinity,
      minY = Infinity,
      minZ = Infinity;
    let maxX = -Infinity,
      maxY = -Infinity,
      maxZ = -Infinity;
    for (const p of parts) {
      if (!p.visible) continue;
      const aabb = computePartWorldAabb(p);
      if (aabb.min[0] < minX) minX = aabb.min[0];
      if (aabb.min[1] < minY) minY = aabb.min[1];
      if (aabb.min[2] < minZ) minZ = aabb.min[2];
      if (aabb.max[0] > maxX) maxX = aabb.max[0];
      if (aabb.max[1] > maxY) maxY = aabb.max[1];
      if (aabb.max[2] > maxZ) maxZ = aabb.max[2];
    }
    const sceneDiag =
      Number.isFinite(minX) && Number.isFinite(maxX)
        ? Math.max(0.02, Math.hypot(maxX - minX, maxY - minY, maxZ - minZ))
        : 0.12;

    const allVisuals: ForceVectorVisual[] = [];
    const supports: FixedSupportVisual[] = [];

    if (destructionCache && destructionCache.frames.length > 0) {
      const clampedIdx = Math.max(
        0,
        Math.min(destructionCache.frames.length - 1, destructionFrameIndex)
      );
      const frame = destructionCache.frames[clampedIdx];
      allVisuals.push(
        ...buildDestructionForceVisuals({
          cache: destructionCache,
          frame,
          parts,
          joints,
        })
      );
    } else {
      const feaVisuals = buildFeaForceAndSupportVisuals({
        parts,
        selectedPartId,
        feaResult,
        draftConditions: draftFeaConditions,
        activeWorkbench,
      });
      allVisuals.push(...feaVisuals.forces);
      supports.push(...feaVisuals.supports);

      allVisuals.push(
        ...buildKinematicsForceVisuals({
          parts,
          joints,
          livePhysicsSimulation,
          livePhysicsTimeSec,
          activeWorkbench,
          isSimulatingPhysics,
        })
      );
    }

    const byCategory: Record<ForceVectorCategory, number> = {
      applied_fea: 0,
      motor_drive: 0,
      contact: 0,
      reaction: 0,
    };
    for (const v of allVisuals) {
      byCategory[v.category] += 1;
    }
    updateVectorCountsIfChanged(byCategory, allVisuals.length);

    const visuals = allVisuals.filter((v) => forceCategoryFilter[v.category]);

    if (visuals.length === 0 && supports.length === 0) {
      forceCalloutAnchorsRef.current = [];
      hoveredForceIdRef.current = null;
      if (forceVectorSigRef.current !== 'EMPTY') {
        while (fGroup.children.length > 0) {
          fGroup.remove(fGroup.children[0]);
        }
        fGroup.visible = false;
        forceVectorSigRef.current = 'EMPTY';
        if (!isSimulatingPhysics) renderOnceRef.current?.();
      }
      return;
    }

    // Build a quantized visual signature so steady-state physics frames skip redundant scene-graph churn
    const qMm = (v: number) => Math.round(v * 1000);
    const qDir = (v: number) => Math.round(v * 50);
    const filterKey = `${forceCategoryFilter.applied_fea ? 1 : 0}${forceCategoryFilter.motor_drive ? 1 : 0}${forceCategoryFilter.contact ? 1 : 0}${forceCategoryFilter.reaction ? 1 : 0}`;
    const sigParts: string[] = [`d:${Math.round(sceneDiag * 20)}`, `f:${filterKey}`];
    for (const sup of supports) {
      sigParts.push(
        `s:${sup.id}:${qMm(sup.position[0])},${qMm(sup.position[1])},${qMm(sup.position[2])}:${qDir(sup.normal[0])},${qDir(sup.normal[1])},${qDir(sup.normal[2])}:${qMm(sup.size)}`
      );
    }
    for (const v of visuals) {
      const fLen = Math.hypot(v.force[0], v.force[1], v.force[2]) || 1;
      sigParts.push(
        `v:${v.id}:${v.shape ?? 'arrow'}:${v.colorHex}:${qMm(v.origin[0])},${qMm(v.origin[1])},${qMm(v.origin[2])}:${qDir(v.force[0] / fLen)},${qDir(v.force[1] / fLen)},${qDir(v.force[2] / fLen)}:${Math.round(v.magnitudeN * 10)}:${qMm(v.arcRadius ?? 0)}:${v.label ?? ''}`
      );
    }
    const nextSig = sigParts.join(';');
    if (nextSig === forceVectorSigRef.current) {
      return;
    }
    forceVectorSigRef.current = nextSig;

    while (fGroup.children.length > 0) {
      fGroup.remove(fGroup.children[0]);
    }

    fGroup.visible = true;
    const lengths = computeForceArrowLengths(visuals, sceneDiag);
    const dirVec = new THREE.Vector3();
    const originVec = new THREE.Vector3();
    const tailVec = new THREE.Vector3();
    const basisU = new THREE.Vector3();
    const basisV = new THREE.Vector3();
    const basisMat = new THREE.Matrix4();
    const quat = new THREE.Quaternion();
    const calloutAnchors: ForceCalloutAnchor[] = [];
    const isBusyScene = visuals.length >= 6;

    // 1. Render FEA fixed support constraint pyramids (emerald green)
    for (const sup of supports) {
      const supMat = getForceVectorMaterial(0x10b981, false, 0.92);
      const coneMesh = new THREE.Mesh(FIXED_SUPPORT_GEOM, supMat);
      const h = sup.size * 1.45;
      const r = sup.size * 0.72;
      coneMesh.scale.set(r, h, r);

      const nVec = new THREE.Vector3(
        sup.normal[0],
        sup.normal[1],
        sup.normal[2]
      );
      if (nVec.lengthSq() < 1e-8) nVec.set(0, 1, 0);
      nVec.normalize();
      // Cone points along +Y (tip at +h/2); orient -nVec so tip touches the fixed surface from outside
      dirVec.copy(nVec).negate();
      quat.setFromUnitVectors(FORCE_UP_Y, dirVec);
      coneMesh.quaternion.copy(quat);
      coneMesh.position.set(
        sup.position[0] + nVec.x * (h * 0.5),
        sup.position[1] + nVec.y * (h * 0.5),
        sup.position[2] + nVec.z * (h * 0.5)
      );
      coneMesh.renderOrder = 940;
      fGroup.add(coneMesh);
    }

    // 2. Render 3D Force Arrows & Curved 3D Torque Arcs (labels are drawn cleanly in 2D screen-space overlay)
    for (let i = 0; i < visuals.length; i++) {
      const v = visuals[i];

      dirVec.set(v.force[0], v.force[1], v.force[2]);
      if (dirVec.lengthSq() < 1e-12) continue;
      dirVec.normalize();

      originVec.set(v.origin[0], v.origin[1], v.origin[2]);
      const mat = getForceVectorMaterial(
        v.colorHex,
        v.alwaysOnTop,
        v.alwaysOnTop ? (isBusyScene ? 0.84 : 0.9) : 0.96
      );
      const renderOrder = v.alwaysOnTop ? 955 : 945;

      if (v.shape === 'torque_arc') {
        const arcR = Math.max(0.006, v.arcRadius ?? sceneDiag * 0.09);
        const sweepRad = v.arcSweepRad ?? Math.PI * 1.25;
        const startAngle = -Math.PI * 0.35;
        const endAngle = startAngle + sweepRad;
        const tubeRadius =
          Math.max(0.0008, Math.min(0.0036, arcR * (isBusyScene ? 0.056 : 0.066))) *
          v.radiusScale;
        const tubeRatio = tubeRadius / arcR;
        const headRadius = tubeRadius * 2.35;
        const headLen = Math.min(arcR * 0.42, Math.max(0.0032, tubeRadius * 4.5));

        // Build right-handed orthonormal basis (basisU, basisV, dirVec) so local +Z = signed rotation axis
        const refVec = Math.abs(dirVec.y) < 0.85 ? FORCE_UP_Y : FORCE_AXIS_X;
        basisU.crossVectors(refVec, dirVec).normalize();
        basisV.crossVectors(dirVec, basisU).normalize();
        basisMat.makeBasis(basisU, basisV, dirVec);
        quat.setFromRotationMatrix(basisMat);

        const arcGroup = new THREE.Group();
        arcGroup.position.copy(originVec);
        arcGroup.quaternion.copy(quat);

        const arcGeom = getTorqueArcGeometry(sweepRad, tubeRatio);
        const arcMesh = new THREE.Mesh(arcGeom, mat);
        arcMesh.scale.setScalar(arcR);
        arcMesh.rotation.z = startAngle;
        arcMesh.renderOrder = renderOrder;
        arcGroup.add(arcMesh);

        // Rounded start cap
        const tailCap = new THREE.Mesh(FORCE_ANCHOR_GEOM, mat);
        tailCap.position.set(
          Math.cos(startAngle) * arcR,
          Math.sin(startAngle) * arcR,
          0
        );
        tailCap.scale.setScalar(tubeRadius * 1.15);
        tailCap.renderOrder = renderOrder;
        arcGroup.add(tailCap);

        // Tangent arrowhead cone at endAngle pointing in exact right-hand-rule rotation direction
        const headMesh = new THREE.Mesh(FORCE_HEAD_GEOM, mat);
        const endCos = Math.cos(endAngle);
        const endSin = Math.sin(endAngle);
        const tangX = -endSin;
        const tangY = endCos;
        headMesh.position.set(
          endCos * arcR + tangX * (headLen * 0.38),
          endSin * arcR + tangY * (headLen * 0.38),
          0
        );
        headMesh.rotation.z = endAngle;
        headMesh.scale.set(headRadius, headLen, headRadius);
        headMesh.renderOrder = renderOrder;
        arcGroup.add(headMesh);

        fGroup.add(arcGroup);

        if (v.label) {
          // Attach callout anchor neatly on the outer rim of the arc near the upper-middle sweep
          const anchorAngle = startAngle + sweepRad * 0.58;
          const ac = Math.cos(anchorAngle);
          const as = Math.sin(anchorAngle);
          const outX = basisU.x * ac + basisV.x * as;
          const outY = basisU.y * ac + basisV.y * as;
          const outZ = basisU.z * ac + basisV.z * as;
          calloutAnchors.push({
            id: v.id,
            category: v.category,
            label: v.label,
            colorHex: v.colorHex,
            magnitudeN: v.magnitudeN,
            worldOrigin: [originVec.x, originVec.y, originVec.z],
            worldAnchor: [
              originVec.x + outX * arcR,
              originVec.y + outY * arcR,
              originVec.z + outZ * arcR,
            ],
            worldOutward: [outX, outY, outZ],
            isPrimaryDrive: v.colorHex === 0x10b981 || v.label.startsWith('M ='),
          });
        }
        continue;
      }

      const arrowLen = lengths[i];
      if (!arrowLen || arrowLen <= 1e-6) continue;

      if (v.tipAtOrigin) {
        tailVec.copy(originVec).addScaledVector(dirVec, -arrowLen);
      } else {
        tailVec.copy(originVec);
      }

      const headLen = Math.min(
        arrowLen * 0.34,
        Math.max(0.004, sceneDiag * 0.062)
      );
      const shaftLen = Math.max(0.002, arrowLen - headLen);
      const shaftRadius =
        Math.max(0.00075, Math.min(0.0052, arrowLen * (isBusyScene ? 0.031 : 0.036))) *
        v.radiusScale;
      const headRadius = shaftRadius * 2.45;
      const anchorRadius = shaftRadius * 1.55;

      quat.setFromUnitVectors(FORCE_UP_Y, dirVec);

      const anchorMesh = new THREE.Mesh(FORCE_ANCHOR_GEOM, mat);
      anchorMesh.position.copy(originVec);
      anchorMesh.scale.setScalar(anchorRadius);
      anchorMesh.renderOrder = renderOrder;
      fGroup.add(anchorMesh);

      const shaftMesh = new THREE.Mesh(FORCE_SHAFT_GEOM, mat);
      shaftMesh.position
        .copy(tailVec)
        .addScaledVector(dirVec, shaftLen * 0.5);
      shaftMesh.quaternion.copy(quat);
      shaftMesh.scale.set(shaftRadius, shaftLen, shaftRadius);
      shaftMesh.renderOrder = renderOrder;
      fGroup.add(shaftMesh);

      const headMesh = new THREE.Mesh(FORCE_HEAD_GEOM, mat);
      headMesh.position
        .copy(tailVec)
        .addScaledVector(dirVec, shaftLen + headLen * 0.5);
      headMesh.quaternion.copy(quat);
      headMesh.scale.set(headRadius, headLen, headRadius);
      headMesh.renderOrder = renderOrder;
      fGroup.add(headMesh);

      if (v.label) {
        const anchorPt: [number, number, number] = v.tipAtOrigin
          ? [tailVec.x, tailVec.y, tailVec.z]
          : [
              tailVec.x + dirVec.x * arrowLen,
              tailVec.y + dirVec.y * arrowLen,
              tailVec.z + dirVec.z * arrowLen,
            ];
        const outward: [number, number, number] = v.tipAtOrigin
          ? [-dirVec.x, -dirVec.y, -dirVec.z]
          : [dirVec.x, dirVec.y, dirVec.z];
        calloutAnchors.push({
          id: v.id,
          category: v.category,
          label: v.label,
          colorHex: v.colorHex,
          magnitudeN: v.magnitudeN,
          worldOrigin: [tailVec.x, tailVec.y, tailVec.z],
          worldAnchor: anchorPt,
          worldOutward: outward,
        });
      }
    }

    forceCalloutAnchorsRef.current = calloutAnchors;
    if (
      hoveredForceIdRef.current &&
      !calloutAnchors.some((a) => a.id === hoveredForceIdRef.current)
    ) {
      hoveredForceIdRef.current = null;
    }

    if (!isSimulatingPhysics) {
      renderOnceRef.current?.();
    }
  }, [
    showForceVectors,
    forceCategoryFilter,
    parts,
    joints,
    selectedPartId,
    feaResult,
    draftFeaConditions,
    activeWorkbench,
    destructionCache,
    destructionFrameIndex,
    livePhysicsSimulation,
    livePhysicsTimeSec,
    isSimulatingPhysics,
  ]);

  // Synchronize interactive cross-section clipping plane and stencil cap fill (60 FPS slider scrubbing)
  useEffect(() => {
    const enabled = Boolean(sectionPlane?.enabled);
    if (!enabled && !sectionEnabledRef.current) {
      return;
    }
    sectionEnabledRef.current = enabled;
    const activePlanes = enabled ? [sectionPlaneObjRef.current] : [];

    const bounds = computePartsWorldBounds(parts);
    const activeConfig = sectionPlane ?? DEFAULT_SECTION_PLANE;
    const computed = computeSectionWorldPlane(bounds, activeConfig);

    sectionPlaneObjRef.current.normal.set(
      computed.normal[0],
      computed.normal[1],
      computed.normal[2]
    );
    sectionPlaneObjRef.current.constant = computed.constant;

    const applyClipToMaterial = (mat: THREE.Material | THREE.Material[] | null | undefined) => {
      if (!mat) return;
      const list = Array.isArray(mat) ? mat : [mat];
      for (const m of list) {
        const hadClip = Boolean(m.clippingPlanes && m.clippingPlanes.length > 0);
        m.clippingPlanes = activePlanes;
        m.clipShadows = true;
        if (hadClip !== enabled) {
          m.needsUpdate = true;
        }
      }
    };

    const partCapEntries: Array<{ stencilIdx: number; colorHex: string }> = [];
    if (partGroupRef.current) {
      partGroupRef.current.traverse((obj) => {
        if (obj instanceof THREE.Mesh && obj.userData?.partId) {
          const stencilIdx =
            typeof obj.userData.sectionPartIndex === 'number'
              ? obj.userData.sectionPartIndex
              : partCapEntries.length;
          const rawColorHex =
            typeof obj.userData.sectionCapColorHex === 'string'
              ? obj.userData.sectionCapColorHex
              : typeof obj.userData.baseColorHex === 'string'
                ? obj.userData.baseColorHex
                : '';
          partCapEntries.push({
            stencilIdx,
            colorHex: normalizeOpaqueHexColor(rawColorHex) ?? '',
          });
          applyClipToMaterial(obj.material);
        } else if (obj instanceof THREE.Mesh && obj.userData?.isSectionStencil) {
          obj.visible = enabled;
          applyClipToMaterial(obj.material);
        } else if (
          (obj instanceof THREE.Mesh || obj instanceof THREE.LineSegments) &&
          (obj.userData?.isCadEdgesOverlay ||
            obj.userData?.isWfOverlay ||
            obj.userData?.isC4dLines ||
            obj.userData?.isBackfacesOverlay ||
            obj.userData?.isBoundaryOverlay)
        ) {
          applyClipToMaterial(obj.material);
        }
      });
    }
    partCapEntries.sort((a, b) => a.stencilIdx - b.stencilIdx);

    for (const femEntry of femSurfaceEntriesRef.current.values()) {
      applyClipToMaterial(femEntry.material);
    }
    for (const shardEntry of shardEntriesRef.current) {
      applyClipToMaterial(shardEntry.outerMat);
      applyClipToMaterial(shardEntry.innerMat);
    }

    const capGroup = sectionCapGroupRef.current;
    const capGeom = sectionCapGeomRef.current;
    const capMat = sectionCapMatRef.current;
    if (capGroup && capGeom && capMat) {
      if (enabled && partCapEntries.length > 0) {
        const usePartColors =
          activeConfig.capColorMode !== 'custom' &&
          renderMode !== 'fea_heatmap' &&
          renderMode !== 'normals';
        const fallbackCapHex =
          normalizeOpaqueHexColor(activeConfig.capColorHex) ??
          DEFAULT_SECTION_PLANE.capColorHex;

        while (capGroup.children.length > partCapEntries.length) {
          const removed = capGroup.children[capGroup.children.length - 1];
          capGroup.remove(removed);
          if (
            removed instanceof THREE.Mesh &&
            removed.material instanceof THREE.Material &&
            removed.material !== capMat
          ) {
            removed.material.dispose();
          }
        }
        while (capGroup.children.length < partCapEntries.length) {
          const capMesh = new THREE.Mesh(capGeom, capMat.clone());
          capMesh.castShadow = false;
          capMesh.receiveShadow = false;
          capGroup.add(capMesh);
        }

        const capSize = Math.max((bounds?.diag ?? 0.2) * 8, 4.0);
        const targetX = computed.point[0] - computed.normal[0];
        const targetY = computed.point[1] - computed.normal[1];
        const targetZ = computed.point[2] - computed.normal[2];
        for (let i = 0; i < partCapEntries.length; i++) {
          const entry = partCapEntries[i];
          const ch = capGroup.children[i] as THREE.Mesh;
          ch.renderOrder = entry.stencilIdx * 3 + 3;
          const capHex =
            usePartColors && entry.colorHex ? entry.colorHex : fallbackCapHex;
          const chMat = ch.material as THREE.MeshStandardMaterial;
          chMat.color.set(capHex);
          chMat.emissive.set(capHex);
          chMat.emissiveIntensity =
            usePartColors && entry.colorHex ? 0.25 : 0.35;

          ch.position.set(
            computed.point[0],
            computed.point[1],
            computed.point[2]
          );
          ch.scale.set(capSize, capSize, 1);
          ch.lookAt(targetX, targetY, targetZ);
        }
        capGroup.visible = true;
      } else {
        capGroup.visible = false;
      }
    }

    renderOnceRef.current?.();
  }, [
    sectionPlane,
    parts,
    selectedPartId,
    renderMode,
    showCadEdges,
    materials,
    feaResult,
    deformScale,
    activeWorkbench,
    activeView,
    viewportLayout,
    sculpting?.config.clayMatcap,
    sculpting?.config.wireframeOverlay,
    destructionCache,
  ]);

  useEffect(() => {
    if (activeWorkbench !== 'sculpting') {
      if (sculptPrimaryCursorRef.current) {
        sculptPrimaryCursorRef.current.visible = false;
      }
      if (sculptMirrorCursorRef.current) {
        sculptMirrorCursorRef.current.visible = false;
      }
      renderOnceRef.current?.();
    }
  }, [activeWorkbench]);

  // Build 3D Fracture Shard Meshes & Bench Surface incrementally when a DestructionCache starts or streams new shards
  useEffect(() => {
    const dGroup = destructionGroupRef.current;
    const benchGroup = destructionBenchRef.current;
    if (!dGroup || !benchGroup) return;

    const isSameStreamingCache =
      Boolean(destructionCache) &&
      loadedCacheIdRef.current === destructionCache!.id &&
      destructionCache!.shards.length >= shardEntriesRef.current.length;

    if (!isSameStreamingCache) {
      // Dispose previous shard geometries, FEM surface meshes & materials cleanly
      for (const entry of shardEntriesRef.current) {
        entry.group.traverse((obj) => {
          if (obj instanceof THREE.Mesh) {
            obj.geometry.dispose();
          }
        });
        entry.outerMat.dispose();
        entry.innerMat.dispose();
      }
      shardEntriesRef.current = [];
      for (const femEntry of femSurfaceEntriesRef.current.values()) {
        femEntry.geometry.dispose();
        femEntry.material.dispose();
      }
      femSurfaceEntriesRef.current.clear();
      while (dGroup.children.length > 0) {
        dGroup.remove(dGroup.children[0]);
      }
      while (benchGroup.children.length > 0) {
        const ch = benchGroup.children[0];
        if (ch instanceof THREE.Mesh) {
          ch.geometry.dispose();
          if (Array.isArray(ch.material)) ch.material.forEach((m) => m.dispose());
          else ch.material.dispose();
        }
        benchGroup.remove(ch);
      }

      if (!destructionCache) {
        loadedCacheIdRef.current = null;
        benchGroup.visible = false;
        if (sparksLineRef.current) {
          sparksLineRef.current.geometry.setDrawRange(0, 0);
        }
        // Ensure intact part meshes are visible again
        if (partGroupRef.current) {
          partGroupRef.current.children.forEach((c) => {
            c.visible = true;
          });
        }
        return;
      }

      loadedCacheIdRef.current = destructionCache.id;

      // Build grounded subtle test-bench grid surface at floorY so falling shards have clear contact grounding
      const floorGrid = new THREE.GridHelper(0.32, 16, 0x475569, 0x2c3444);
      floorGrid.position.set(0, destructionCache.floorY + 0.0002, 0);
      benchGroup.add(floorGrid);

      const floorPlaneGeom = new THREE.PlaneGeometry(0.34, 0.34);
      const floorPlaneMat = new THREE.MeshStandardMaterial({
        color: 0x1b2029,
        roughness: 0.88,
        metalness: 0.12,
        transparent: true,
        opacity: 0.65,
        polygonOffset: true,
        polygonOffsetFactor: 2,
        polygonOffsetUnits: 2,
      });
      const floorPlane = new THREE.Mesh(floorPlaneGeom, floorPlaneMat);
      floorPlane.rotation.x = -Math.PI / 2;
      floorPlane.position.set(0, destructionCache.floorY - 0.0001, 0);
      floorPlane.receiveShadow = true;
      benchGroup.add(floorPlane);
      benchGroup.visible = true;
    }

    if (!destructionCache) return;

    const entries = shardEntriesRef.current;
    for (let si = entries.length; si < destructionCache.shards.length; si++) {
      const shard = destructionCache.shards[si];
      const sGroup = new THREE.Group();
      sGroup.visible = false;

      // 1. Machined outer CAD surface (preserves exact involute teeth & alloy appearance)
      const outerGeom = new THREE.BufferGeometry();
      outerGeom.setAttribute(
        'position',
        new THREE.BufferAttribute(shard.vertices, 3)
      );
      outerGeom.setAttribute(
        'normal',
        new THREE.BufferAttribute(shard.normals, 3)
      );
      outerGeom.setIndex(new THREE.BufferAttribute(shard.indices, 1));

      const baseOuterColor = new THREE.Color(shard.colorHex);
      const outerMat = new THREE.MeshStandardMaterial({
        color: baseOuterColor.clone(),
        roughness: shard.roughness,
        metalness: shard.metalness,
        emissive: new THREE.Color(0xff5500),
        emissiveIntensity: 0,
      });
      const outerMesh = new THREE.Mesh(outerGeom, outerMat);
      outerMesh.castShadow = true;
      outerMesh.receiveShadow = true;
      sGroup.add(outerMesh);

      // 2. Newly exposed rough crystalline metallic fracture interior face
      const baseInnerColor = new THREE.Color(shard.colorHex).lerp(
        new THREE.Color(0xdbeafe),
        0.35
      );
      const innerMat = new THREE.MeshStandardMaterial({
        color: baseInnerColor.clone(),
        roughness: Math.min(0.85, shard.roughness + 0.32),
        metalness: Math.max(0.25, shard.metalness * 0.72),
        flatShading: true,
        side: THREE.DoubleSide,
        emissive: new THREE.Color(0xff6b1a),
        emissiveIntensity: 0,
      });

      if (shard.innerIndices.length > 0) {
        const innerGeom = new THREE.BufferGeometry();
        innerGeom.setAttribute(
          'position',
          new THREE.BufferAttribute(shard.innerVertices, 3)
        );
        innerGeom.setAttribute(
          'normal',
          new THREE.BufferAttribute(shard.innerNormals, 3)
        );
        innerGeom.setIndex(new THREE.BufferAttribute(shard.innerIndices, 1));
        const innerMesh = new THREE.Mesh(innerGeom, innerMat);
        innerMesh.castShadow = true;
        innerMesh.receiveShadow = true;
        sGroup.add(innerMesh);
      }

      dGroup.add(sGroup);
      entries.push({
        group: sGroup,
        parentPartId: shard.parentPartId,
        outerMat,
        innerMat,
        baseOuterColor,
        baseInnerColor,
        baseRoughness: shard.roughness,
        baseMetalness: shard.metalness,
      });
    }

    // P5-T15: Pre-create reusable Three.js meshes for any parts carrying active exterior FEM surface meshes
    const femPartIds = new Set<string>();
    for (const f of destructionCache.frames) {
      for (const [pid, ps] of Object.entries(f.partStates)) {
        if (ps.femSurfaceMesh) {
          femPartIds.add(pid);
        }
      }
    }
    const femMap = femSurfaceEntriesRef.current;
    for (const pid of femPartIds) {
      if (femMap.has(pid)) continue;
      const partObj = parts.find((p) => p.id === pid);
      const matSpec = partObj
        ? getMaterialById(partObj.materialId, materials)
        : undefined;
      const baseColorHex = partObj?.colorHex || matSpec?.colorHex || '#94a3b8';
      const baseRoughness = matSpec?.roughness ?? 0.35;
      const baseMetalness = matSpec?.metalness ?? 0.7;

      const geom = new THREE.BufferGeometry();
      const mat = new THREE.MeshStandardMaterial({
        color: new THREE.Color(baseColorHex),
        roughness: baseRoughness,
        metalness: baseMetalness,
        side: THREE.FrontSide,
      });
      const mesh = new THREE.Mesh(geom, mat);
      mesh.visible = false;
      mesh.castShadow = true;
      mesh.receiveShadow = true;
      mesh.userData = { partId: pid, isFemSurface: true };
      dGroup.add(mesh);
      femMap.set(pid, {
        mesh,
        geometry: geom,
        material: mat,
        baseColorHex,
        baseRoughness,
        baseMetalness,
        lastIndicesRef: null,
        sourceVertexMap: null,
        scaledPositionsScratch: null,
        rawColorsScratch: null,
      });
    }
  }, [destructionCache]);

  // Zero-GC Instant Frame Scrubbing: Deform surface meshes in-place, apply per-vertex colormaps, shards & sparks
  useEffect(() => {
    const pGroup = partGroupRef.current;
    const sparksLine = sparksLineRef.current;

    if (!destructionCache || destructionCache.frames.length === 0) {
      if (!destructionActiveRef.current) {
        return;
      }
      destructionActiveRef.current = false;
      for (const femEntry of femSurfaceEntriesRef.current.values()) {
        femEntry.mesh.visible = false;
      }
      if (pGroup) {
        const visibleById = new Map(parts.map((p) => [p.id, p.visible]));
        for (const child of pGroup.children) {
          const pid = child.userData?.partId as string | undefined;
          child.visible = pid !== undefined ? (visibleById.get(pid) ?? true) : true;
          if (child instanceof THREE.Mesh && child.userData?.basePositions) {
            const geom = child.geometry as THREE.BufferGeometry;
            const posAttr = geom.getAttribute('position') as THREE.BufferAttribute | undefined;
            const normAttr = geom.getAttribute('normal') as THREE.BufferAttribute | undefined;
            if (child.userData.isDeformed && posAttr && normAttr) {
              (posAttr.array as Float32Array).set(child.userData.basePositions);
              (normAttr.array as Float32Array).set(child.userData.baseNormals);
              posAttr.needsUpdate = true;
              normAttr.needsUpdate = true;
              geom.computeBoundingSphere();
              child.userData.isDeformed = false;
              for (const sub of child.children) {
                if (sub.userData?.isCadEdgesOverlay || sub.userData?.isWfOverlay) {
                  sub.visible = true;
                } else if (sub.userData?.isC4dLines) {
                  sub.visible = renderMode === 'wireframe' || activeView !== 'perspective';
                }
              }
            }
            if (
              child.material instanceof THREE.MeshStandardMaterial &&
              renderMode !== 'fea_heatmap' &&
              child.material.vertexColors
            ) {
              child.material.vertexColors = false;
              child.material.color.set(child.userData.baseColorHex || '#94a3b8');
              child.material.roughness = child.userData.baseRoughness ?? 0.35;
              child.material.metalness = child.userData.baseMetalness ?? 0.7;
              child.material.needsUpdate = true;
            }
          }
        }
      }
      if (sparksLine) {
        sparksLine.geometry.setDrawRange(0, 0);
      }
      renderOnceRef.current?.();
      return;
    }
    destructionActiveRef.current = true;

    const clampedIdx = Math.max(
      0,
      Math.min(destructionCache.frames.length - 1, destructionFrameIndex)
    );
    const frame = destructionCache.frames[clampedIdx];
    const stressScaleMax = Math.max(
      destructionCache.yieldStrengthRefMPa * 1.15,
      destructionCache.maxStressOverallMPa,
      50
    );
    const plasticScaleMax = Math.max(
      0.01,
      destructionCache.maxPlasticStrainOverallPct / 100
    );

    // 0. P5-T15: Update active exterior FEM surface meshes in world meters (reflecting erosion/detachment cavities)
    const femRenderedPartIds = new Set<string>();
    for (const [pid, femEntry] of femSurfaceEntriesRef.current.entries()) {
      const pState = frame.partStates[pid];
      const surf = pState?.femSurfaceMesh;
      if (!pState || !pState.intact || !surf || surf.triangleCount === 0) {
        femEntry.mesh.visible = false;
        continue;
      }

      femRenderedPartIds.add(pid);
      femEntry.mesh.visible = true;
      femEntry.mesh.position.set(0, 0, 0);
      femEntry.mesh.rotation.set(0, 0, 0);
      femEntry.mesh.scale.set(1, 1, 1);

      const geom = femEntry.geometry;
      const origVertCount = surf.vertexCount;
      if (femEntry.lastIndicesRef !== surf.indices) {
        const creased = buildCreasedSurfaceTopology(
          surf.referenceVertices,
          surf.indices,
          38
        );
        femEntry.sourceVertexMap = creased.sourceVertexMap;
        femEntry.lastIndicesRef = surf.indices;
        geom.setIndex(new THREE.BufferAttribute(creased.creasedIndices, 1));
      }

      const srcMap = femEntry.sourceVertexMap;
      const vCount = srcMap ? srcMap.length : origVertCount;
      let posAttr = geom.getAttribute('position') as
        | THREE.BufferAttribute
        | undefined;
      if (!posAttr || posAttr.count !== vCount) {
        posAttr = new THREE.BufferAttribute(new Float32Array(vCount * 3), 3);
        geom.setAttribute('position', posAttr);
      }
      const outPos = posAttr.array as Float32Array;
      let srcPos: Float32Array;
      if (destructionDeformScale === 1) {
        srcPos = surf.deformedVertices;
      } else {
        if (
          !femEntry.scaledPositionsScratch ||
          femEntry.scaledPositionsScratch.length !== origVertCount * 3
        ) {
          femEntry.scaledPositionsScratch = new Float32Array(origVertCount * 3);
        }
        applyRigidAwareScaledDeformation(
          surf.referenceVertices,
          surf.displacements,
          destructionDeformScale,
          femEntry.scaledPositionsScratch
        );
        srcPos = femEntry.scaledPositionsScratch;
      }

      if (srcMap) {
        for (let vi = 0; vi < vCount; vi++) {
          const si = srcMap[vi] * 3;
          const di = vi * 3;
          outPos[di] = srcPos[si];
          outPos[di + 1] = srcPos[si + 1];
          outPos[di + 2] = srcPos[si + 2];
        }
      } else {
        outPos.set(srcPos.subarray(0, vCount * 3));
      }
      posAttr.needsUpdate = true;

      geom.computeVertexNormals();
      geom.computeBoundingSphere();

      const hasFieldData = Boolean(
        surf.nodalStressMPa || surf.nodalPlasticStrain || surf.nodalDamage
      );
      if (destructionFieldMode !== 'shaded' && hasFieldData) {
        let colAttr = geom.getAttribute('color') as
          | THREE.BufferAttribute
          | undefined;
        if (!colAttr || colAttr.count !== vCount) {
          colAttr = new THREE.BufferAttribute(new Float32Array(vCount * 3), 3);
          geom.setAttribute('color', colAttr);
        }
        const colBuf = colAttr.array as Float32Array;
        if (srcMap) {
          if (
            !femEntry.rawColorsScratch ||
            femEntry.rawColorsScratch.length !== origVertCount * 3
          ) {
            femEntry.rawColorsScratch = new Float32Array(origVertCount * 3);
          }
          const rawCol = femEntry.rawColorsScratch;
          fillVertexFieldColors(
            destructionFieldMode,
            origVertCount,
            surf.nodalStressMPa,
            surf.nodalPlasticStrain,
            surf.nodalDamage,
            stressScaleMax,
            plasticScaleMax,
            rawCol
          );
          for (let ci = 0; ci < origVertCount * 3; ci++) {
            const c = rawCol[ci];
            rawCol[ci] =
              c <= 0.04045 ? c / 12.92 : Math.pow((c + 0.055) / 1.055, 2.4);
          }
          for (let vi = 0; vi < vCount; vi++) {
            const si = srcMap[vi] * 3;
            const di = vi * 3;
            colBuf[di] = rawCol[si];
            colBuf[di + 1] = rawCol[si + 1];
            colBuf[di + 2] = rawCol[si + 2];
          }
        } else {
          fillVertexFieldColors(
            destructionFieldMode,
            vCount,
            surf.nodalStressMPa,
            surf.nodalPlasticStrain,
            surf.nodalDamage,
            stressScaleMax,
            plasticScaleMax,
            colBuf
          );
          for (let ci = 0; ci < vCount * 3; ci++) {
            const c = colBuf[ci];
            colBuf[ci] =
              c <= 0.04045 ? c / 12.92 : Math.pow((c + 0.055) / 1.055, 2.4);
          }
        }
        colAttr.needsUpdate = true;
        if (!femEntry.material.vertexColors) {
          femEntry.material.vertexColors = true;
          femEntry.material.needsUpdate = true;
        }
        femEntry.material.color.setHex(0xffffff);
        femEntry.material.roughness = 0.62;
        femEntry.material.metalness = 0.05;
        femEntry.material.emissive.setHex(0x000000);
        femEntry.material.emissiveIntensity = 0;
      } else {
        if (femEntry.material.vertexColors) {
          femEntry.material.vertexColors = false;
          femEntry.material.needsUpdate = true;
        }
        femEntry.material.color.set(femEntry.baseColorHex);
        femEntry.material.roughness = femEntry.baseRoughness;
        femEntry.material.metalness = femEntry.baseMetalness;
        if (showDestructionStressGlow && pState.stressRatio > 0.35) {
          const glow = Math.min(1, (pState.stressRatio - 0.35) * 1.15);
          femEntry.material.emissive.setHex(
            pState.stressRatio > 0.85 ? 0xef4444 : 0xf97316
          );
          femEntry.material.emissiveIntensity = glow * 0.45;
        } else {
          femEntry.material.emissive.setHex(
            pid === selectedPartId ? 0x1e293b : 0x000000
          );
          femEntry.material.emissiveIntensity = pid === selectedPartId ? 0.22 : 0;
        }
      }
    }

    // 1. Update parent intact CAD meshes: apply scaled nodal deformation + per-vertex field colormap
    if (pGroup) {
      for (const child of pGroup.children) {
        const partId = child.userData?.partId as string | undefined;
        if (!partId) continue;
        if (femRenderedPartIds.has(partId)) {
          // Active exterior FEM surface mesh renders this body directly (P5-T15)
          child.visible = false;
          continue;
        }
        const pState = frame.partStates[partId];
        if (!pState) {
          child.visible = true;
          continue;
        }
        child.visible = pState.intact;
        if (pState.intact) {
          child.position.set(
            pState.position[0],
            pState.position[1],
            pState.position[2]
          );
          if (pState.quaternion) {
            child.quaternion.set(
              pState.quaternion[0],
              pState.quaternion[1],
              pState.quaternion[2],
              pState.quaternion[3]
            );
          } else {
            child.rotation.set(
              pState.rotation[0],
              pState.rotation[1],
              pState.rotation[2]
            );
          }

          if (child instanceof THREE.Mesh && child.userData?.basePositions) {
            const geom = child.geometry as THREE.BufferGeometry;
            const posAttr = geom.getAttribute('position') as THREE.BufferAttribute | undefined;
            const normAttr = geom.getAttribute('normal') as THREE.BufferAttribute | undefined;
            const basePos = child.userData.basePositions as Float32Array;
            const baseNorm = child.userData.baseNormals as Float32Array;

            if (posAttr && normAttr) {
              const outPos = posAttr.array as Float32Array;
              const moved = applyRigidAwareScaledDeformation(
                basePos,
                pState.deformedDisplacements,
                destructionDeformScale,
                outPos
              );
              if (moved) {
                posAttr.needsUpdate = true;
                geom.computeVertexNormals();
                geom.computeBoundingSphere();
                if (!child.userData.isDeformed) {
                  child.userData.isDeformed = true;
                  for (const sub of child.children) {
                    if (
                      sub.userData?.isCadEdgesOverlay ||
                      sub.userData?.isWfOverlay ||
                      sub.userData?.isC4dLines
                    ) {
                      sub.visible = false;
                    }
                  }
                }
              } else if (child.userData.isDeformed) {
                outPos.set(basePos);
                (normAttr.array as Float32Array).set(baseNorm);
                posAttr.needsUpdate = true;
                normAttr.needsUpdate = true;
                geom.computeBoundingSphere();
                child.userData.isDeformed = false;
                for (const sub of child.children) {
                  if (sub.userData?.isCadEdgesOverlay || sub.userData?.isWfOverlay) {
                    sub.visible = true;
                  } else if (sub.userData?.isC4dLines) {
                    sub.visible = renderMode === 'wireframe' || activeView !== 'perspective';
                  }
                }
              }
            }

            if (child.material instanceof THREE.MeshStandardMaterial) {
              const hasFieldData = Boolean(
                pState.nodalStressMPa ||
                  pState.nodalPlasticStrain ||
                  pState.nodalDamage
              );
              if (destructionFieldMode !== 'shaded' && hasFieldData) {
                const vCount =
                  (child.userData.vertexCount as number) ||
                  Math.floor(basePos.length / 3);
                let colAttr = geom.getAttribute('color') as
                  | THREE.BufferAttribute
                  | undefined;
                if (!colAttr || colAttr.count !== vCount) {
                  colAttr = new THREE.BufferAttribute(
                    new Float32Array(vCount * 3),
                    3
                  );
                  geom.setAttribute('color', colAttr);
                }
                const colBuf = colAttr.array as Float32Array;
                fillVertexFieldColors(
                  destructionFieldMode,
                  vCount,
                  pState.nodalStressMPa,
                  pState.nodalPlasticStrain,
                  pState.nodalDamage,
                  stressScaleMax,
                  plasticScaleMax,
                  colBuf
                );
                // Convert sRGB colormap output to Three.js linear working color space so dark blue/slate/crimson stay rich & match legend 1:1
                for (let ci = 0; ci < vCount * 3; ci++) {
                  const c = colBuf[ci];
                  colBuf[ci] =
                    c <= 0.04045 ? c / 12.92 : Math.pow((c + 0.055) / 1.055, 2.4);
                }
                colAttr.needsUpdate = true;
                if (!child.material.vertexColors) {
                  child.material.vertexColors = true;
                  child.material.needsUpdate = true;
                }
                child.material.color.setHex(0xffffff);
                child.material.roughness = 0.62;
                child.material.metalness = 0.05;
                child.material.emissive.setHex(0x000000);
                child.material.emissiveIntensity = 0;
              } else if (destructionFieldMode !== 'shaded' && !hasFieldData) {
                // Keep non-deforming fixed support benches muted dark steel so active field parts stand out
                if (child.material.vertexColors) {
                  child.material.vertexColors = false;
                  child.material.needsUpdate = true;
                }
                child.material.color.setHex(0x333c4a);
                child.material.roughness = 0.78;
                child.material.metalness = 0.25;
                child.material.emissive.setHex(0x000000);
                child.material.emissiveIntensity = 0;
              } else {
                if (child.material.vertexColors) {
                  child.material.vertexColors = false;
                  child.material.needsUpdate = true;
                }
                child.material.color.set(
                  child.userData.baseColorHex || '#94a3b8'
                );
                child.material.roughness = child.userData.baseRoughness ?? 0.35;
                child.material.metalness = child.userData.baseMetalness ?? 0.7;

                if (showDestructionStressGlow && pState.stressRatio > 0.35) {
                  const glow = Math.min(1, (pState.stressRatio - 0.35) * 1.15);
                  child.material.emissive.setHex(
                    pState.stressRatio > 0.85 ? 0xef4444 : 0xf97316
                  );
                  child.material.emissiveIntensity = glow * 0.45;
                } else {
                  child.material.emissive.setHex(
                    partId === selectedPartId ? 0x1e293b : 0x000000
                  );
                  child.material.emissiveIntensity =
                    partId === selectedPartId ? 0.22 : 0;
                }
              }
            }
          }
        }
      }
    }

    // 2. Update 3D shards in place (zero allocations) + apply active field colormap
    const entries = shardEntriesRef.current;
    const posArr = frame.shardPos;
    const quatArr = frame.shardQuat;
    const stressArr = frame.shardStress;
    const shardStressMPa = frame.shardStressMPa;
    const shardPlastic = frame.shardPlasticStrain;
    const shardDamage = frame.shardDamage;

    for (let i = 0; i < entries.length; i++) {
      const entry = entries[i];
      if (i >= frame.shardActive.length) {
        entry.group.visible = false;
        continue;
      }
      const pState = frame.partStates[entry.parentPartId];
      // For Rust FEM f64, detached fragments fly off while the parent FEM body still has active elements (intact === true).
      const showShard =
        destructionCache.solverBackend === 'rust_fem_f64'
          ? frame.shardActive[i] === 1
          : pState
            ? !pState.intact
            : frame.shardActive[i] === 1;
      entry.group.visible = showShard;
      if (!showShard) continue;

      entry.group.position.set(
        posArr[i * 3],
        posArr[i * 3 + 1],
        posArr[i * 3 + 2]
      );
      entry.group.quaternion.set(
        quatArr[i * 4],
        quatArr[i * 4 + 1],
        quatArr[i * 4 + 2],
        quatArr[i * 4 + 3]
      );

      if (destructionFieldMode !== 'shaded') {
        let rgb: [number, number, number];
        if (destructionFieldMode === 'von_mises') {
          const sMPa = shardStressMPa ? shardStressMPa[i] : stressArr[i] * stressScaleMax;
          rgb = evalVonMisesColormap(sMPa, stressScaleMax);
        } else if (destructionFieldMode === 'plastic_strain') {
          const ep = shardPlastic ? shardPlastic[i] : 0;
          rgb = evalPlasticStrainColormap(ep, plasticScaleMax);
        } else {
          const dmg = shardDamage
            ? shardDamage[i]
            : frame.shardActive[i] === 1
              ? 1.0
              : 0.0;
          rgb = evalDamageColormap(dmg);
        }
        entry.outerMat.color.setRGB(
          rgb[0],
          rgb[1],
          rgb[2],
          THREE.SRGBColorSpace
        );
        entry.outerMat.roughness = 0.62;
        entry.outerMat.metalness = 0.05;
        entry.outerMat.emissiveIntensity = 0;

        entry.innerMat.color.setRGB(
          Math.min(1, rgb[0] * 0.92),
          Math.min(1, rgb[1] * 0.92),
          Math.min(1, rgb[2] * 0.92),
          THREE.SRGBColorSpace
        );
        entry.innerMat.roughness = 0.72;
        entry.innerMat.metalness = 0.05;
        entry.innerMat.emissiveIntensity = 0;
      } else {
        entry.outerMat.color.copy(entry.baseOuterColor);
        entry.outerMat.roughness = entry.baseRoughness;
        entry.outerMat.metalness = entry.baseMetalness;
        entry.innerMat.color.copy(entry.baseInnerColor);
        const glowVal = showDestructionStressGlow ? stressArr[i] : 0;
        entry.outerMat.emissiveIntensity = glowVal * 0.22;
        entry.innerMat.emissiveIntensity = glowVal * 0.95;
      }
    }

    // 3. Update metallic impact sparks streak buffer
    if (sparksLine) {
      if (!showDestructionSparks || frame.sparks.length === 0) {
        sparksLine.geometry.setDrawRange(0, 0);
      } else {
        const sparkCount = Math.min(160, Math.floor(frame.sparks.length / 7));
        const posAttr = sparksLine.geometry.getAttribute(
          'position'
        ) as THREE.BufferAttribute;
        const colAttr = sparksLine.geometry.getAttribute(
          'color'
        ) as THREE.BufferAttribute;
        const pBuf = posAttr.array as Float32Array;
        const cBuf = colAttr.array as Float32Array;

        for (let i = 0; i < sparkCount; i++) {
          const o = i * 7;
          const x = frame.sparks[o];
          const y = frame.sparks[o + 1];
          const z = frame.sparks[o + 2];
          const vx = frame.sparks[o + 3];
          const vy = frame.sparks[o + 4];
          const vz = frame.sparks[o + 5];
          const life = frame.sparks[o + 6];

          const tailScale = 0.014;
          const vBase = i * 6;
          pBuf[vBase] = x;
          pBuf[vBase + 1] = y;
          pBuf[vBase + 2] = z;
          pBuf[vBase + 3] = x - vx * tailScale;
          pBuf[vBase + 4] = y - vy * tailScale;
          pBuf[vBase + 5] = z - vz * tailScale;

          // Bright white-yellow spark head -> deep orange tail
          cBuf[vBase] = 1.0;
          cBuf[vBase + 1] = 0.72 + 0.28 * life;
          cBuf[vBase + 2] = 0.25 + 0.55 * life;
          cBuf[vBase + 3] = 0.95 * life;
          cBuf[vBase + 4] = 0.32 * life;
          cBuf[vBase + 5] = 0.05 * life;
        }
        posAttr.needsUpdate = true;
        colAttr.needsUpdate = true;
        sparksLine.geometry.setDrawRange(0, sparkCount * 2);
      }
    }
    renderOnceRef.current?.();
  }, [
    destructionCache,
    destructionFrameIndex,
    destructionFieldMode,
    destructionDeformScale,
    showDestructionStressGlow,
    showDestructionSparks,
    selectedPartId,
    parts,
    renderMode,
  ]);

  const getViewportAtCoords = (clientX: number, clientY: number): CadViewportId => {
    if (layoutRef.current === 'single') {
      return activeViewRef.current;
    }
    if (!containerRef.current) return 'perspective';
    const rect = containerRef.current.getBoundingClientRect();
    const relX = clientX - rect.left;
    const relY = clientY - rect.top;
    const halfW = rect.width / 2;
    const halfH = rect.height / 2;

    if (relX < halfW && relY < halfH) {
      // Top-Left: 3D Perspective View (Cinema 4D)
      return 'perspective';
    } else if (relX >= halfW && relY < halfH) {
      // Top-Right: TOP View (XZ Ortho)
      return 'top';
    } else if (relX < halfW && relY >= halfH) {
      // Bottom-Left: RIGHT View (YZ Ortho)
      return 'right';
    } else {
      // Bottom-Right: FRONT View (XY Ortho)
      return 'front';
    }
  };

  const handleMiddleClickToggle = (clientX: number, clientY: number) => {
    if (!containerRef.current) {
      if (onChangeViewportLayout) {
        onChangeViewportLayout(layoutRef.current === 'single' ? 'quad' : 'single');
      } else {
        onToggleViewportLayout?.();
      }
      return;
    }

    if (layoutRef.current === 'single') {
      // Switch from single view to 4-view quad split
      if (onChangeViewportLayout) {
        onChangeViewportLayout('quad');
      } else {
        onToggleViewportLayout?.();
      }
    } else {
      // In 4-view quad split:
      // Clicking mouse wheel in a quadrant maximizes that viewport!
      const clickedVp = getViewportAtCoords(clientX, clientY);
      setActiveView(clickedVp);

      if (onChangeViewportLayout) {
        onChangeViewportLayout('single');
      } else {
        onToggleViewportLayout?.();
      }
    }
  };

  const raycastSculptPointerHit = (clientX: number, clientY: number) => {
    if (!containerRef.current || !partGroupRef.current) return null;
    const rect = containerRef.current.getBoundingClientRect();
    if (rect.width <= 0 || rect.height <= 0) return null;

    const s = sculptScratchRef.current;
    s.ndc.set(
      ((clientX - rect.left) / rect.width) * 2 - 1,
      -((clientY - rect.top) / rect.height) * 2 + 1
    );

    const rayCam =
      layoutRef.current === 'single' && projRef.current === 'orthographic'
        ? orthoCameraRef.current
        : perspCameraRef.current;
    if (!rayCam) return null;

    rayCam.updateMatrixWorld(true);
    const raycaster = sculptRaycasterRef.current;
    raycaster.setFromCamera(s.ndc, rayCam);

    const candidateMeshes: THREE.Mesh[] = [];
    for (const child of partGroupRef.current.children) {
      if (
        child instanceof THREE.Mesh &&
        child.visible &&
        child.userData?.partId
      ) {
        child.updateWorldMatrix(true, false);
        candidateMeshes.push(child);
      }
    }
    if (candidateMeshes.length === 0) return null;

    // Prefer selected part if hit, otherwise closest visible part
    const hits = raycaster.intersectObjects(candidateMeshes, false);
    if (hits.length === 0) return null;

    const hit =
      hits.find((h) => h.object.userData?.partId === selectedPartId) || hits[0];
    const meshObj = hit.object as THREE.Mesh;
    const partId = String(meshObj.userData?.partId || selectedPartId);

    s.invMat4.copy(meshObj.matrixWorld).invert();
    s.localPt.copy(hit.point).applyMatrix4(s.invMat4);

    // Smooth barycentric-interpolated surface normal so brush strokes & cursor never jitter
    if (hit.face) {
      s.faceNormal.copy(hit.face.normal);
    } else {
      s.faceNormal.set(0, 1, 0);
    }
    const geom = meshObj.geometry as THREE.BufferGeometry;
    const posAttr = geom.getAttribute('position') as THREE.BufferAttribute | undefined;
    const normAttr = geom.getAttribute('normal') as THREE.BufferAttribute | undefined;
    if (hit.face && posAttr && normAttr) {
      const { a, b, c } = hit.face;
      s.vA.fromBufferAttribute(posAttr, a);
      s.vB.fromBufferAttribute(posAttr, b);
      s.vC.fromBufferAttribute(posAttr, c);
      if (THREE.Triangle.getBarycoord(s.localPt, s.vA, s.vB, s.vC, s.bary)) {
        s.nA.fromBufferAttribute(normAttr, a);
        s.nB.fromBufferAttribute(normAttr, b);
        s.nC.fromBufferAttribute(normAttr, c);
        s.interp
          .set(0, 0, 0)
          .addScaledVector(s.nA, s.bary.x)
          .addScaledVector(s.nB, s.bary.y)
          .addScaledVector(s.nC, s.bary.z);
        if (s.interp.lengthSq() > 1e-8) {
          s.faceNormal.copy(s.interp.normalize());
        }
      }
    }

    s.normMat3.getNormalMatrix(meshObj.matrixWorld);
    s.worldNormal.copy(s.faceNormal).applyMatrix3(s.normMat3).normalize();

    return {
      partId,
      meshObj,
      worldPoint: hit.point.clone(),
      worldNormal: s.worldNormal.clone(),
      localPosition: [s.localPt.x, s.localPt.y, s.localPt.z] as [
        number,
        number,
        number,
      ],
      localNormal: [s.faceNormal.x, s.faceNormal.y, s.faceNormal.z] as [
        number,
        number,
        number,
      ],
    };
  };

  const raycastDragPlaneLocal = (
    clientX: number,
    clientY: number,
    worldPlane: THREE.Plane,
    meshObj: THREE.Mesh
  ) => {
    if (!containerRef.current) return null;
    const rect = containerRef.current.getBoundingClientRect();
    if (rect.width <= 0 || rect.height <= 0) return null;

    const s = sculptScratchRef.current;
    s.ndc.set(
      ((clientX - rect.left) / rect.width) * 2 - 1,
      -((clientY - rect.top) / rect.height) * 2 + 1
    );

    const rayCam =
      layoutRef.current === 'single' && projRef.current === 'orthographic'
        ? orthoCameraRef.current
        : perspCameraRef.current;
    if (!rayCam) return null;

    rayCam.updateMatrixWorld(true);
    const raycaster = sculptRaycasterRef.current;
    raycaster.setFromCamera(s.ndc, rayCam);

    if (!raycaster.ray.intersectPlane(worldPlane, s.worldHit)) return null;

    meshObj.updateWorldMatrix(true, false);
    s.invMat4.copy(meshObj.matrixWorld).invert();
    s.localPt.copy(s.worldHit).applyMatrix4(s.invMat4);
    return {
      worldPoint: s.worldHit,
      localPosition: [s.localPt.x, s.localPt.y, s.localPt.z] as [
        number,
        number,
        number,
      ],
    };
  };

  const updateSculptCursor3D = (
    hit: {
      worldPoint: THREE.Vector3;
      worldNormal: THREE.Vector3;
    } | null
  ) => {
    const primary = sculptPrimaryCursorRef.current;
    const mirror = sculptMirrorCursorRef.current;
    if (!primary || !mirror) return;

    if (!hit || activeWorkbench !== 'sculpting' || !sculpting) {
      primary.visible = false;
      mirror.visible = false;
      return;
    }

    const s = sculptScratchRef.current;
    const radiusM = Math.max(0.001, sculpting.config.radiusMm * 0.001);
    s.quat.setFromUnitVectors(s.zAxis, hit.worldNormal);

    primary.position.copy(hit.worldPoint);
    primary.quaternion.copy(s.quat);
    primary.scale.setScalar(radiusM);
    primary.visible = true;

    if (
      sculpting.config.symmetry.x &&
      Math.abs(hit.worldPoint.x) > 1e-4
    ) {
      s.mirrorPos.set(-hit.worldPoint.x, hit.worldPoint.y, hit.worldPoint.z);
      s.mirrorNorm.set(-hit.worldNormal.x, hit.worldNormal.y, hit.worldNormal.z).normalize();
      s.mirrorQuat.setFromUnitVectors(s.zAxis, s.mirrorNorm);
      mirror.position.copy(s.mirrorPos);
      mirror.quaternion.copy(s.mirrorQuat);
      mirror.scale.setScalar(radiusM);
      mirror.visible = true;
    } else {
      mirror.visible = false;
    }
  };

  const handleMouseDown = (e: React.MouseEvent<HTMLDivElement>) => {
    if (
      (e.target as HTMLElement | null)?.closest(
        'button, input, select, textarea, a'
      )
    ) {
      return;
    }

    if (isVectorPopoverOpen) {
      setIsVectorPopoverOpen(false);
    }

    const vp = getViewportAtCoords(e.clientX, e.clientY);
    activeInteractionViewportRef.current = vp;

    if (e.button === 1) {
      e.preventDefault();
      middleDownRef.current = {
        x: e.clientX,
        y: e.clientY,
        time: performance.now(),
      };
    }

    // ZBrush-style 3D Surface Sculpting on Left Click when cursor hits the mesh
    if (
      activeWorkbench === 'sculpting' &&
      sculpting &&
      e.button === 0 &&
      !destructionCache
    ) {
      const hit = raycastSculptPointerHit(e.clientX, e.clientY);
      if (hit) {
        updateSculptCursor3D(hit);
        if (hit.partId !== selectedPartId) {
          onSelectPart(hit.partId);
        }
        const geom = hit.meshObj.geometry as THREE.BufferGeometry;
        const posAttr = geom.getAttribute('position') as THREE.BufferAttribute;
        const normAttr = geom.getAttribute('normal') as THREE.BufferAttribute;
        const indexAttr = geom.getIndex();
        if (posAttr && normAttr && indexAttr) {
          const effectiveConfig: SculptBrushConfig = {
            ...sculpting.config,
            dyntopo: resolveSculptDyntopoConfig(sculpting.config),
            brush: e.shiftKey ? 'smooth' : sculpting.config.brush,
            invert: e.altKey
              ? !sculpting.config.invert
              : sculpting.config.invert,
          };
          const firstPoint: SculptStrokePoint = {
            position: hit.localPosition,
            normal: hit.localNormal,
          };

          const rayCam =
            layoutRef.current === 'single' && projRef.current === 'orthographic'
              ? orthoCameraRef.current
              : perspCameraRef.current;
          const sc = sculptScratchRef.current;
          if (rayCam) {
            rayCam.getWorldDirection(sc.camForward);
          } else {
            sc.camForward.set(0, 0, -1);
          }
          const dragPlaneWorld = new THREE.Plane().setFromNormalAndCoplanarPoint(
            sc.camForward.clone().negate(),
            hit.worldPoint
          );

          sculptSessionRef.current = {
            partId: hit.partId,
            meshObj: hit.meshObj,
            effectiveConfig,
            points: [firstPoint],
            lastLocalPos: hit.localPosition,
            lastLocalNormal: hit.localNormal,
            dragPlaneWorld,
          };
          setIsSculptingStroke(true);
          if (sculptTriCountElRef.current) {
            const triCount = Math.floor(indexAttr.count / 3);
            sculptTriCountElRef.current.textContent = `· ${triCount.toLocaleString('ru-RU')} тр.`;
          }
          return;
        }
      }
    }

    orbitRef.current.isDragging = true;
    orbitRef.current.isPanning = e.button === 2 || e.button === 1 || e.shiftKey;
    orbitRef.current.lastX = e.clientX;
    orbitRef.current.lastY = e.clientY;
    orbitRef.current.dragAnchor = null;
  };

  const applyPendingSculptMoveSample = (clientX: number, clientY: number) => {
    const session = sculptSessionRef.current;
    if (!session || !sculpting) return;

    const brushRadiusM = Math.max(0.0005, session.effectiveConfig.radiusMm * 0.001);
    const isPlaneDragBrush =
      session.effectiveConfig.brush === 'move' ||
      session.effectiveConfig.brush === 'snake_hook';

    if (isPlaneDragBrush) {
      const planeHit = raycastDragPlaneLocal(
        clientX,
        clientY,
        session.dragPlaneWorld,
        session.meshObj
      );
      if (planeHit) {
        const sc = sculptScratchRef.current;
        sc.normMat3.getNormalMatrix(session.meshObj.matrixWorld);
        sc.worldNormal
          .set(
            session.lastLocalNormal[0],
            session.lastLocalNormal[1],
            session.lastLocalNormal[2]
          )
          .applyMatrix3(sc.normMat3)
          .normalize();
        updateSculptCursor3D({
          worldPoint: planeHit.worldPoint,
          worldNormal: sc.worldNormal,
        });

        const [lx, ly, lz] = session.lastLocalPos;
        const [nx, ny, nz] = planeHit.localPosition;
        const dist = Math.hypot(nx - lx, ny - ly, nz - lz);
        const minSpacing = Math.max(0.0004, brushRadiusM * 0.16);
        if (dist >= minSpacing) {
          const substeps =
            session.effectiveConfig.brush === 'snake_hook' && dist > brushRadiusM * 0.7
              ? 2
              : 1;
          const stepDx = (nx - lx) / substeps;
          const stepDy = (ny - ly) / substeps;
          const stepDz = (nz - lz) / substeps;
          for (let k = 1; k <= substeps; k++) {
            const ptPos: [number, number, number] = [
              lx + stepDx * k,
              ly + stepDy * k,
              lz + stepDz * k,
            ];
            const strokePt: SculptStrokePoint = {
              position: ptPos,
              normal: session.lastLocalNormal,
              delta: [stepDx, stepDy, stepDz],
            };
            session.points.push(strokePt);
          }
          session.lastLocalPos = planeHit.localPosition;
        }
      }
      return;
    }

    const hit = raycastSculptPointerHit(clientX, clientY);
    if (hit && hit.partId === session.partId) {
      updateSculptCursor3D(hit);
      const [lx, ly, lz] = session.lastLocalPos;
      const [nx, ny, nz] = hit.localPosition;
      const dist = Math.hypot(nx - lx, ny - ly, nz - lz);
      const minSpacing = Math.max(0.0004, brushRadiusM * 0.16);
      if (dist >= minSpacing) {
        const strokePt: SculptStrokePoint = {
          position: hit.localPosition,
          normal: hit.localNormal,
          delta: [nx - lx, ny - ly, nz - lz],
        };
        session.points.push(strokePt);
        session.lastLocalPos = hit.localPosition;
        session.lastLocalNormal = hit.localNormal;
      }
    }
  };

  const handleMouseMove = (e: React.MouseEvent<HTMLDivElement>) => {
    // Active 3D sculpting stroke: coalesce rapid mouse events to 1 batch per animation frame
    if (sculptSessionRef.current && sculpting) {
      pendingSculptMoveRef.current = { x: e.clientX, y: e.clientY };
      if (!sculptDragRafRef.current) {
        sculptDragRafRef.current = requestAnimationFrame(() => {
          sculptDragRafRef.current = 0;
          const sample = pendingSculptMoveRef.current;
          pendingSculptMoveRef.current = null;
          if (sample) {
            applyPendingSculptMoveSample(sample.x, sample.y);
          }
        });
      }
      return;
    }

    // Hovering in Sculpting mode: coalesce cursor raycast to at most 1 per animation frame
    if (
      activeWorkbench === 'sculpting' &&
      !orbitRef.current.isDragging &&
      !destructionCache
    ) {
      pendingSculptHoverRef.current = { x: e.clientX, y: e.clientY };
      if (!sculptHoverRafRef.current) {
        sculptHoverRafRef.current = requestAnimationFrame(() => {
          sculptHoverRafRef.current = 0;
          const sample = pendingSculptHoverRef.current;
          pendingSculptHoverRef.current = null;
          if (
            sample &&
            !sculptSessionRef.current &&
            !orbitRef.current.isDragging
          ) {
            const hit = raycastSculptPointerHit(sample.x, sample.y);
            updateSculptCursor3D(hit);
          }
        });
      }
    }

    if (!orbitRef.current.isDragging) {
      if (
        showForceVectorsRef.current &&
        activeWorkbench !== 'sculpting' &&
        containerRef.current &&
        forceProjectedTargetsRef.current.length > 0
      ) {
        const rect = containerRef.current.getBoundingClientRect();
        const mx = e.clientX - rect.left;
        const my = e.clientY - rect.top;
        const nextHoverId = hitTestForceCallouts(
          mx,
          my,
          forcePlacedCalloutsRef.current,
          forceProjectedTargetsRef.current
        );
        if (nextHoverId !== hoveredForceIdRef.current) {
          hoveredForceIdRef.current = nextHoverId;
          renderOnceRef.current?.();
        }
      }
      return;
    }
    const dx = e.clientX - orbitRef.current.lastX;
    const dy = e.clientY - orbitRef.current.lastY;
    orbitRef.current.lastX = e.clientX;
    orbitRef.current.lastY = e.clientY;

    const vp = activeInteractionViewportRef.current;
    const cam = viewsCameraRef.current[vp];
    const isPan = orbitRef.current.isPanning || vp !== 'perspective';

    if (vp === 'perspective') {
      if (isPan) {
        const theta = cam.theta ?? WGPU_ISO_THETA;
        const phi = cam.phi ?? WGPU_ISO_PHI;
        const [panX, panY, panZ] = computeOrbitPanDelta(
          theta,
          phi,
          cam.radius,
          dx,
          dy
        );
        cam.target.x += panX;
        cam.target.y += panY;
        cam.target.z += panZ;
        orbitRef.current.target.copy(cam.target);
        orbitRef.current.dragAnchor = null;
      } else {
        if (dx === 0 && dy === 0) return;

        if (!orbitRef.current.dragAnchor) {
          syncCamerasFromOrbit();
          const hitPoint = raycastCenterObjectHit();
          const isOrtho3D =
            layoutRef.current === 'single' &&
            projRef.current === 'orthographic';
          const startPose = {
            target: [cam.target.x, cam.target.y, cam.target.z] as Vec3Tuple,
            radius: cam.radius,
            theta: cam.theta ?? WGPU_ISO_THETA,
            phi: cam.phi ?? WGPU_ISO_PHI,
          };
          const { anchor, pose: anchoredPose } = createOrbitDragAnchor(
            startPose,
            hitPoint,
            { reanchorOnHit: !isOrtho3D }
          );
          orbitRef.current.dragAnchor = anchor;
          orbitRef.current.pivot = anchor.pivot;
          orbitRef.current.pivotSource = anchor.source;
          setIsOrbiting(true);
          cam.target.set(
            anchoredPose.target[0],
            anchoredPose.target[1],
            anchoredPose.target[2]
          );
          cam.radius = anchoredPose.radius;
          orbitRef.current.target.copy(cam.target);
          orbitRef.current.radius = cam.radius;
        }

        const { theta: nextTheta, phi: nextPhi } = stepOrbitAngles(
          cam.theta ?? WGPU_ISO_THETA,
          cam.phi ?? WGPU_ISO_PHI,
          dx,
          dy
        );
        const rotated = applyOrbitRotationFromAnchor(
          orbitRef.current.dragAnchor,
          nextTheta,
          nextPhi
        );
        cam.theta = rotated.theta;
        cam.phi = rotated.phi;
        cam.radius = rotated.radius;
        cam.target.set(
          rotated.target[0],
          rotated.target[1],
          rotated.target[2]
        );
        orbitRef.current.theta = cam.theta;
        orbitRef.current.phi = cam.phi;
        orbitRef.current.radius = cam.radius;
        orbitRef.current.target.copy(cam.target);
      }
      syncCamerasFromOrbit();
    } else if (vp === 'top') {
      const panSpeed = cam.radius * 0.0018;
      cam.target.x -= dx * panSpeed;
      cam.target.z -= dy * panSpeed;
    } else if (vp === 'right') {
      const panSpeed = cam.radius * 0.0018;
      cam.target.z += dx * panSpeed;
      cam.target.y += dy * panSpeed;
    } else if (vp === 'front') {
      const panSpeed = cam.radius * 0.0018;
      cam.target.x -= dx * panSpeed;
      cam.target.y += dy * panSpeed;
    }
  };

  const commitActiveSculptSession = () => {
    if (sculptDragRafRef.current) {
      cancelAnimationFrame(sculptDragRafRef.current);
      sculptDragRafRef.current = 0;
    }
    const pendingSample = pendingSculptMoveRef.current;
    pendingSculptMoveRef.current = null;
    if (pendingSample && sculptSessionRef.current) {
      applyPendingSculptMoveSample(pendingSample.x, pendingSample.y);
    }

    const session = sculptSessionRef.current;
    if (!session) return;
    sculptSessionRef.current = null;
    session.meshObj.frustumCulled = true;
    const geom = session.meshObj.geometry as THREE.BufferGeometry;
    geom.computeBoundingBox();
    geom.computeBoundingSphere();

    setIsSculptingStroke(false);
    if (sculpting && session.points.length > 0) {
      sculpting.onCommitStroke(session.points, session.effectiveConfig);
    }
  };

  const commitActiveSculptSessionRef = useRef(commitActiveSculptSession);
  commitActiveSculptSessionRef.current = commitActiveSculptSession;

  useEffect(() => {
    if (!isSculptingStroke) return;
    const onWindowMouseUp = () => {
      if (sculptSessionRef.current) {
        commitActiveSculptSessionRef.current();
      }
    };
    window.addEventListener('mouseup', onWindowMouseUp);
    return () => window.removeEventListener('mouseup', onWindowMouseUp);
  }, [isSculptingStroke]);

  const handleMouseUp = (e: React.MouseEvent<HTMLDivElement>) => {
    if (sculptSessionRef.current) {
      commitActiveSculptSession();
      return;
    }
    if (e.button === 1) {
      e.preventDefault();
      if (middleDownRef.current) {
        const dx = e.clientX - middleDownRef.current.x;
        const dy = e.clientY - middleDownRef.current.y;
        const dist = Math.hypot(dx, dy);
        if (dist < 8) {
          handleMiddleClickToggle(e.clientX, e.clientY);
        }
        middleDownRef.current = null;
      }
    }
    orbitRef.current.isDragging = false;
    orbitRef.current.dragAnchor = null;
    setIsOrbiting(false);
  };

  const handleMouseLeave = () => {
    if (sculptHoverRafRef.current) {
      cancelAnimationFrame(sculptHoverRafRef.current);
      sculptHoverRafRef.current = 0;
    }
    pendingSculptHoverRef.current = null;
    if (sculptSessionRef.current) {
      commitActiveSculptSession();
    }
    if (sculptPrimaryCursorRef.current) {
      sculptPrimaryCursorRef.current.visible = false;
    }
    if (sculptMirrorCursorRef.current) {
      sculptMirrorCursorRef.current.visible = false;
    }
    orbitRef.current.isDragging = false;
    orbitRef.current.dragAnchor = null;
    middleDownRef.current = null;
    setIsOrbiting(false);
    if (hoveredForceIdRef.current !== null) {
      hoveredForceIdRef.current = null;
      renderOnceRef.current?.();
    }
  };

  const handleAuxClick = (e: React.MouseEvent<HTMLDivElement>) => {
    if (e.button === 1) {
      e.preventDefault();
    }
  };

  const handleWheel = (e: React.WheelEvent<HTMLDivElement>) => {
    // Zoom only the specific hovered quadrant
    if (isVectorPopoverOpen) {
      setIsVectorPopoverOpen(false);
    }

    const vp = getViewportAtCoords(e.clientX, e.clientY);
    const factor = e.deltaY > 0 ? 1.1 : 0.9;
    const cam = viewsCameraRef.current[vp];
    cam.radius = Math.max(0.015, Math.min(8.0, cam.radius * factor));

    if (vp === 'perspective') {
      orbitRef.current.radius = cam.radius;
      syncCamerasFromOrbit();
    }
  };

  const snapCameraView = (theta: number, phi: number) => {
    const persp = viewsCameraRef.current.perspective;
    persp.theta = theta;
    persp.phi = phi;
    orbitRef.current.theta = theta;
    orbitRef.current.phi = phi;
    orbitRef.current.dragAnchor = null;

    // If perspective target/radius drifted off-model or became non-finite (e.g. accidental Shift-pan while sculpting),
    // re-center onto the visible parts so clicking "Изо" reliably recovers the isometric view.
    const bounds = computePartsFitBounds(parts);
    const hasFinitePose =
      Number.isFinite(persp.target.x) &&
      Number.isFinite(persp.target.y) &&
      Number.isFinite(persp.target.z) &&
      Number.isFinite(persp.radius);
    if (bounds) {
      const targetOffset = Math.hypot(
        persp.target.x - bounds.cx,
        persp.target.y - bounds.cy,
        persp.target.z - bounds.cz
      );
      const outOfFrame =
        !hasFinitePose ||
        targetOffset > Math.max(bounds.diag * 0.75, 0.05) ||
        persp.radius < Math.max(0.015, bounds.diag * 0.15) ||
        persp.radius > Math.max(0.5, bounds.diag * 6);
      if (outOfFrame) {
        persp.target.set(bounds.cx, bounds.cy, bounds.cz);
        persp.radius = bounds.r;
        orbitRef.current.target.set(bounds.cx, bounds.cy, bounds.cz);
        orbitRef.current.radius = bounds.r;
      }
    } else if (!hasFinitePose) {
      persp.target.set(0, 0, 0);
      persp.radius = 0.12;
      orbitRef.current.target.set(0, 0, 0);
      orbitRef.current.radius = 0.12;
    }

    syncCamerasFromOrbit();
  };

  const activePart = parts.find((p) => p.id === selectedPartId) || parts[0];

  useLayoutEffect(() => {
    if (
      activeWorkbench === 'sculpting' &&
      !sculptSessionRef.current &&
      sculptTriCountElRef.current &&
      activePart
    ) {
      sculptTriCountElRef.current.textContent = `· ${activePart.mesh.triangleCount.toLocaleString('ru-RU')} тр.`;
    }
  }, [activeWorkbench, activePart?.mesh.triangleCount, isSculptingStroke]);

  const activeDestructionFrame =
    destructionCache && destructionCache.frames.length > 0
      ? destructionCache.frames[
          Math.max(
            0,
            Math.min(destructionCache.frames.length - 1, destructionFrameIndex)
          )
        ]
      : null;

  const destructionLegend = destructionCache
    ? buildFieldLegend(
        destructionFieldMode,
        destructionCache.maxStressOverallMPa,
        destructionCache.yieldStrengthRefMPa,
        destructionCache.maxPlasticStrainOverallPct,
        destructionCache.maxDamageOverall
      )
    : null;

  const isPerspectiveViewportActive =
    viewportLayout === 'quad' || activeView === 'perspective';
  const pivotIndicator = computeOrbitPivotIndicatorState(
    isOrbiting && isPerspectiveViewportActive,
    cameraHud.pivotSource,
    viewportLayout
  );

  const loadedRefCount = referenceViews
    ? countLoadedReferenceImages(referenceViews.state)
    : 0;
  const activeMatchedRef = referenceViews
    ? selectReferenceForCapture(referenceViews.state, {
        activeViewportView: activeView,
      })
    : null;

  const handleViewportFilesDrop = async (
    fileList: FileList | File[] | null,
    targetSlot: ReferenceViewSlot | 'single' | 'auto' = 'auto'
  ) => {
    setIsViewportFileDragOver(false);
    setViewportDropSlotHover(null);
    if (!referenceViews || !fileList || fileList.length === 0) return;
    const incoming = await readImageFilesToIncomingReferences(fileList);
    if (incoming.length === 0) return;

    referenceViews.onChangeState((prev) =>
      assignDroppedImagesToReferenceState(prev, incoming, {
        targetSlot,
        activeViewportView: activeView,
      })
    );

    const slotDesc =
      targetSlot === 'single'
        ? 'Универсальный референс'
        : targetSlot !== 'auto'
        ? `Вид: ${getReferenceSlotLabelRu(targetSlot)}`
        : incoming.length > 1
        ? `${incoming.length} видов объекта`
        : incoming[0].name;
    referenceViews.onNotifyPhotoDropped?.(
      `Загружен референс (${slotDesc}) — приклеится слева при запросе кадра CAD`
    );
  };

  const computedSectionInfo = sectionPlane?.enabled
    ? computeSectionWorldPlane(computePartsWorldBounds(parts), sectionPlane)
    : null;

  return (
    <div
      data-testid="cad-viewport"
      data-section-enabled={sectionPlane?.enabled ? 'true' : 'false'}
      data-section-axis={sectionPlane?.axis ?? 'x'}
      data-camera-az={cameraHud.azDeg}
      data-camera-el={cameraHud.elDeg}
      data-camera-target={`${cameraHud.targetX},${cameraHud.targetY},${cameraHud.targetZ}`}
      data-camera-eye={`${cameraHud.eyeX},${cameraHud.eyeY},${cameraHud.eyeZ}`}
      data-orbit-pivot={`${cameraHud.pivotX},${cameraHud.pivotY},${cameraHud.pivotZ}`}
      data-orbit-pivot-source={cameraHud.pivotSource}
      data-destruction-cached={destructionCache ? 'true' : 'false'}
      data-destruction-frame={destructionCache ? destructionFrameIndex : -1}
      data-field-mode={destructionFieldMode}
      data-deform-scale={destructionDeformScale}
      data-solver-backend={destructionCache?.solverBackend ?? 'none'}
      data-active-shards={
        activeDestructionFrame
          ? activeDestructionFrame.metrics.activeShardsCount
          : 0
      }
      data-reference-count={loadedRefCount}
      data-active-reference-slot={activeMatchedRef?.matchedSlot ?? 'none'}
      className="relative flex-1 h-full bg-[#1a1d23] overflow-hidden select-none"
      onMouseDown={handleMouseDown}
      onMouseMove={handleMouseMove}
      onMouseUp={handleMouseUp}
      onMouseLeave={handleMouseLeave}
      onAuxClick={handleAuxClick}
      onWheel={handleWheel}
      onContextMenu={(e) => e.preventDefault()}
      onDragOver={(e) => {
        if (
          referenceViews &&
          e.dataTransfer?.types &&
          Array.from(e.dataTransfer.types).includes('Files')
        ) {
          e.preventDefault();
          setIsViewportFileDragOver(true);
        }
      }}
      onDragLeave={(e) => {
        if (e.currentTarget === e.target) {
          setIsViewportFileDragOver(false);
          setViewportDropSlotHover(null);
        }
      }}
      onDrop={(e) => {
        if (referenceViews && e.dataTransfer?.files?.length) {
          e.preventDefault();
          void handleViewportFilesDrop(
            e.dataTransfer.files,
            viewportDropSlotHover ?? 'auto'
          );
        }
      }}
    >
      {/* WebGL Canvas Container */}
      <div
        ref={containerRef}
        className={`w-full h-full ${
          activeWorkbench === 'sculpting'
            ? 'cursor-crosshair'
            : 'cursor-grab active:cursor-grabbing'
        }`}
      />

      {/* Crisp 2D Screen-Space Force Callout Labels Overlay (zero-overlap with leader lines) */}
      <canvas
        ref={forceLabelCanvasRef}
        data-testid="viewport-force-callouts-canvas"
        className="absolute inset-0 w-full h-full pointer-events-none z-10"
      />

      {/* Full-Viewport Drag-and-Drop Overlay for Reference Photos ("перетянуть фото в программу") */}
      {isViewportFileDragOver && referenceViews && (
        <div
          data-testid="viewport-reference-drop-overlay"
          onDragOver={(e) => {
            e.preventDefault();
            e.stopPropagation();
          }}
          onDrop={(e) => {
            e.preventDefault();
            e.stopPropagation();
            void handleViewportFilesDrop(
              e.dataTransfer?.files ?? null,
              viewportDropSlotHover ?? 'auto'
            );
          }}
          className="absolute inset-0 z-40 bg-[#0d1016]/85 backdrop-blur-md flex flex-col items-center justify-center p-6 gap-4 border-2 border-dashed border-[#38bdf8]"
        >
          <div className="flex flex-col items-center gap-1.5 text-center max-w-md">
            <div className="w-11 h-11 rounded-2xl bg-[#38bdf8]/20 border border-[#38bdf8]/40 flex items-center justify-center text-[#7dd3fc]">
              <Upload className="w-5 h-5" />
            </div>
            <div className="text-sm font-semibold text-zinc-100">
              Перетащите фото референса в программу
            </div>
            <div className="text-xs text-zinc-400">
              Отпустите в центре для автоопределения (1 картинка или несколько видов по имени файла) либо наведите на конкретный ракурс ниже:
            </div>
          </div>

          <div className="grid grid-cols-3 sm:grid-cols-4 gap-2 max-w-xl w-full">
            <div
              onDragOver={(e) => {
                e.preventDefault();
                e.stopPropagation();
                setViewportDropSlotHover('single');
              }}
              onDrop={(e) => {
                e.preventDefault();
                e.stopPropagation();
                void handleViewportFilesDrop(e.dataTransfer?.files ?? null, 'single');
              }}
              className={`p-3 rounded-xl border text-center transition-colors ${
                viewportDropSlotHover === 'single'
                  ? 'border-[#38bdf8] bg-[#38bdf8]/25 text-white'
                  : 'border-white/[0.14] bg-[#161a22]/90 text-zinc-200'
              }`}
            >
              <div className="text-xs font-semibold">Одна картинка</div>
              <div className="text-[10px] text-zinc-400 mt-0.5">Универсальный вид</div>
            </div>

            {REFERENCE_VIEW_SLOTS.map((slotMeta) => (
              <div
                key={slotMeta.slot}
                onDragOver={(e) => {
                  e.preventDefault();
                  e.stopPropagation();
                  setViewportDropSlotHover(slotMeta.slot);
                }}
                onDrop={(e) => {
                  e.preventDefault();
                  e.stopPropagation();
                  void handleViewportFilesDrop(
                    e.dataTransfer?.files ?? null,
                    slotMeta.slot
                  );
                }}
                className={`p-3 rounded-xl border text-center transition-colors ${
                  viewportDropSlotHover === slotMeta.slot
                    ? 'border-[#38bdf8] bg-[#38bdf8]/25 text-white'
                    : 'border-white/[0.14] bg-[#161a22]/90 text-zinc-200'
                }`}
              >
                <div className="text-xs font-semibold">Вид: {slotMeta.shortRu}</div>
                <div className="text-[10px] text-zinc-400 mt-0.5">{slotMeta.labelEn}</div>
              </div>
            ))}
          </div>

          <button
            type="button"
            onClick={() => {
              setIsViewportFileDragOver(false);
              setViewportDropSlotHover(null);
            }}
            className="px-3 py-1 rounded-lg bg-white/[0.06] hover:bg-white/[0.12] text-xs text-zinc-300 cursor-pointer"
          >
            Отмена
          </button>
        </div>
      )}

      {/* Live Left-Side Reference Dock (Stitched on the LEFT of the 3D Sculpture inside Viewport) */}
      {referenceViews &&
        referenceViews.state.showOverlayInViewport &&
        activeMatchedRef && (
          <div
            data-testid="viewport-left-reference-dock"
            onMouseDown={(e) => e.stopPropagation()}
            className="absolute top-14 bottom-14 left-3 z-20 w-[260px] sm:w-[300px] rounded-xl bg-[#121418]/92 backdrop-blur-md border border-[#38bdf8]/40 shadow-2xl flex flex-col overflow-hidden"
          >
            <div className="px-3 py-2 border-b border-white/[0.08] flex items-center justify-between gap-2 bg-[#161922]">
              <div className="flex items-center gap-1.5 min-w-0">
                <ImageIcon className="w-3.5 h-3.5 text-[#38bdf8] shrink-0" />
                <span className="text-xs font-semibold text-zinc-100 truncate">
                  Референс · {getReferenceSlotLabelRu(activeMatchedRef.matchedSlot)}
                </span>
              </div>
              <button
                type="button"
                onClick={() =>
                  referenceViews.onChangeState((prev) => ({
                    ...prev,
                    showOverlayInViewport: false,
                  }))
                }
                aria-label="Скрыть панель референса слева"
                className="p-1 rounded text-zinc-400 hover:text-white hover:bg-white/[0.08] cursor-pointer"
              >
                <X className="w-3.5 h-3.5" />
              </button>
            </div>
            <div className="flex-1 min-h-0 p-2 flex items-center justify-center bg-[#0d0f14]">
              <img
                src={activeMatchedRef.entry.dataUrl}
                alt={activeMatchedRef.entry.name}
                className="max-h-full max-w-full object-contain rounded"
              />
            </div>
            <div className="px-3 py-1.5 border-t border-white/[0.07] bg-[#161922] flex items-center justify-between text-[10px] text-zinc-400">
              <span className="truncate">{activeMatchedRef.entry.name}</span>
              {referenceViews.onRequestCaptureView && (
                <button
                  type="button"
                  onClick={() =>
                    referenceViews.onRequestCaptureView?.(
                      activeMatchedRef.requestedSlot
                    )
                  }
                  className="flex items-center gap-1 px-2 py-0.5 rounded bg-[#38bdf8]/20 hover:bg-[#38bdf8]/30 text-[#7dd3fc] font-medium cursor-pointer shrink-0"
                >
                  <Camera className="w-3 h-3" />
                  <span>Склеить кадр</span>
                </button>
              )}
            </div>
          </div>
        )}

      {/* Top-Left ZBrush Sculpting Status HUD */}
      {activeWorkbench === 'sculpting' && sculpting && activePart && (
        <div
          data-testid="sculpt-viewport-hud"
          className="absolute top-3 left-3 pointer-events-none z-10 flex items-center gap-2 px-3 py-1.5 rounded-xl bg-[#121418]/92 border border-fuchsia-400/30 text-xs text-zinc-100 shadow-lg"
        >
          <Brush className="w-3.5 h-3.5 text-fuchsia-400 shrink-0" />
          <span className="font-semibold text-fuchsia-200">
            {
              (
                SCULPT_BRUSH_CATALOG.find(
                  (b) => b.id === sculpting.config.brush
                ) || SCULPT_BRUSH_CATALOG[0]
              ).nameRu.split(' (')[0]
            }
          </span>
          <span
            className={`px-1.5 py-0.2 rounded text-[10px] font-mono font-bold ${
              sculpting.config.invert
                ? 'bg-amber-400/20 text-amber-300'
                : 'bg-fuchsia-500/25 text-fuchsia-200'
            }`}
          >
            {sculpting.config.invert ? 'ZSub' : 'ZAdd'}
          </span>
          <span className="text-[11px] font-mono text-zinc-300 tabular-nums">
            R={sculpting.config.radiusMm}мм ·{' '}
            {Math.round(sculpting.config.strength * 100)}%
          </span>
          <span
            data-testid="sculpt-dyntopo-status"
            className={`text-[11px] font-medium ${
              resolveSculptDyntopoConfig(sculpting.config).enabled
                ? 'text-fuchsia-300'
                : 'text-zinc-500'
            }`}
          >
            · {resolveSculptDyntopoConfig(sculpting.config).enabled ? 'Dyntopo' : 'Фикс. сетка'}
          </span>
          <span
            ref={sculptTriCountElRef}
            data-testid="sculpt-tri-count"
            className="text-[11px] font-mono text-emerald-400 tabular-nums"
          />
          {isSculptingStroke && (
            <span className="text-[10px] font-mono text-fuchsia-300">
              Лепка
            </span>
          )}
        </div>
      )}

      {/* Subtle Orbit Pivot Reticle (shown only while rotating around a point on an object) */}
      <div
        data-testid="orbit-pivot-indicator"
        data-visible={pivotIndicator.visible ? 'true' : 'false'}
        aria-hidden="true"
        className={`pointer-events-none select-none absolute -translate-x-1/2 -translate-y-1/2 z-10 transition-opacity duration-150 ${
          pivotIndicator.xPct === 25 ? 'left-1/4 top-1/4' : 'left-1/2 top-1/2'
        } ${pivotIndicator.visible ? 'opacity-100' : 'opacity-0'}`}
      >
        <svg
          width="24"
          height="24"
          viewBox="0 0 24 24"
          fill="none"
          className="block"
        >
          {/* Subtle dark contrast halo so lines stay legible on bright metallic highlights */}
          <g
            stroke="rgba(15, 23, 42, 0.55)"
            strokeWidth="2.2"
            strokeLinecap="round"
          >
            <line x1="12" y1="3.5" x2="12" y2="8" />
            <line x1="12" y1="16" x2="12" y2="20.5" />
            <line x1="3.5" y1="12" x2="8" y2="12" />
            <line x1="16" y1="12" x2="20.5" y2="12" />
          </g>
          {/* Crisp understated CAD crosshair lines */}
          <g
            stroke="rgba(226, 232, 240, 0.85)"
            strokeWidth="1.15"
            strokeLinecap="round"
          >
            <line x1="12" y1="3.5" x2="12" y2="8" />
            <line x1="12" y1="16" x2="12" y2="20.5" />
            <line x1="3.5" y1="12" x2="8" y2="12" />
            <line x1="16" y1="12" x2="20.5" y2="12" />
          </g>
        </svg>
      </div>

      {/* Windows WGPU Golden PNG Reference Overlay */}
      {compareOverlayActive && windowsWgpuArtifactUrl && (
        <div
          className="absolute inset-0 pointer-events-none flex items-center justify-center"
          style={{ opacity: compareOpacity / 100 }}
        >
          <img
            src={windowsWgpuArtifactUrl}
            alt="Эталонный рендер WGPU"
            className="w-full h-full object-contain"
          />
          <div className="absolute top-14 left-1/2 -translate-x-1/2 px-3 py-1.5 rounded-lg bg-[#121418]/90 backdrop-blur-md border border-amber-400/40 text-[11px] font-mono text-amber-300 shadow-lg">
            Эталон WGPU ({compareOpacity}%)
          </div>
        </div>
      )}

      {/* Top-Left Diagnostic Banner (only shown in diagnostic boundary/backface shader modes) */}
      {(renderMode === 'boundary_edges' || renderMode === 'backfaces') &&
        activePart && (
          <div className="absolute top-3 left-3 pointer-events-none">
            <div className="px-3 py-1.5 rounded-lg bg-[#121418]/85 backdrop-blur-md border border-emerald-500/30 text-[11px] font-mono text-emerald-400 flex items-center gap-2 shadow-lg">
              <ShieldCheck className="w-3.5 h-3.5 shrink-0" />
              {renderMode === 'boundary_edges' ? (
                <span>
                  Открытые края: {activePart.mesh.boundaryEdgesCount} ·{' '}
                  {activePart.mesh.isWatertight ? 'Замкнутое тело' : 'Открытая сетка'}
                </span>
              ) : (
                <span>
                  Инвертированные грани:{' '}
                  {activePart.mesh.isOutwardOriented
                    ? 0
                    : activePart.mesh.triangleCount}
                </span>
              )}
            </div>
          </div>
        )}

      {/* Top-Right Floating Camera Orientation Dock & Reference Views Manager */}
      <div
        onMouseDown={(e) => e.stopPropagation()}
        className="absolute top-3 right-3 flex items-center gap-2 z-20"
      >
        {showForceVectors && forceVectorCounts.total > 0 && (
          <div className="relative">
            <button
              type="button"
              data-testid="viewport-force-labels-btn"
              onClick={() => {
                setIsVectorPopoverOpen((v) => !v);
                setIsRefPopoverOpen(false);
              }}
              aria-expanded={isVectorPopoverOpen}
              title="Настройка подписей и категорий векторов сил"
              className={`px-2.5 py-1.5 rounded-xl text-[11px] font-medium flex items-center gap-1.5 border backdrop-blur-md shadow-lg cursor-pointer transition-colors ${
                isVectorPopoverOpen
                  ? 'bg-orange-500/20 border-orange-400/50 text-orange-200'
                  : 'bg-[#121418]/80 border-white/[0.08] text-zinc-300 hover:text-white hover:bg-white/[0.08]'
              }`}
            >
              <SlidersHorizontal className="w-3.5 h-3.5 shrink-0 text-orange-400" />
              <span>
                {forceLabelMode === 'auto'
                  ? 'Подписи: Авто'
                  : forceLabelMode === 'hover'
                    ? 'Подписи: Наведение'
                    : forceLabelMode === 'all'
                      ? 'Подписи: Все'
                      : 'Без подписей'}
              </span>
            </button>

            {isVectorPopoverOpen && (
              <div
                data-testid="viewport-force-labels-popover"
                className="absolute right-0 mt-2 w-[252px] rounded-2xl bg-[#12141a]/95 backdrop-blur-xl border border-white/[0.12] p-3 shadow-2xl z-30 space-y-3 text-zinc-200"
              >
                <div className="flex items-center justify-between">
                  <span className="text-[11px] font-semibold text-zinc-100">
                    Подписи векторов
                  </span>
                  <button
                    type="button"
                    onClick={() => setIsVectorPopoverOpen(false)}
                    aria-label="Закрыть настройки векторов"
                    className="p-0.5 rounded-md text-zinc-400 hover:text-white hover:bg-white/[0.08] cursor-pointer"
                  >
                    <X className="w-3.5 h-3.5" />
                  </button>
                </div>

                <div className="grid grid-cols-2 gap-1 bg-white/[0.04] p-1 rounded-xl border border-white/[0.06]">
                  {(
                    [
                      {
                        id: 'auto',
                        label: 'Авто',
                        hint: 'Ключевые значения без шума и дубликатов',
                      },
                      {
                        id: 'hover',
                        label: 'Наведение',
                        hint: 'Показывать только при наведении на вектор',
                      },
                      {
                        id: 'all',
                        label: 'Все',
                        hint: 'Все подписи с выносками без наложений',
                      },
                      {
                        id: 'off',
                        label: 'Скрыть',
                        hint: 'Только 3D-стрелки без текста',
                      },
                    ] as const
                  ).map((opt) => (
                    <button
                      key={opt.id}
                      type="button"
                      data-testid={`viewport-force-mode-${opt.id}`}
                      title={opt.hint}
                      onClick={() => setForceLabelMode(opt.id)}
                      className={`px-2 py-1.5 rounded-lg text-[11px] font-medium transition-colors cursor-pointer ${
                        forceLabelMode === opt.id
                          ? 'bg-orange-500/25 text-orange-200 border border-orange-400/40'
                          : 'text-zinc-400 hover:text-zinc-100 hover:bg-white/[0.05] border border-transparent'
                      }`}
                    >
                      {opt.label}
                    </button>
                  ))}
                </div>

                <div className="pt-2 border-t border-white/[0.07] space-y-1">
                  <div className="text-[10px] uppercase tracking-wider text-zinc-500 px-1 mb-1">
                    Слои векторов
                  </div>
                  {(
                    [
                      {
                        key: 'applied_fea',
                        label: 'Нагрузки F',
                        dotClass: 'bg-red-500',
                      },
                      {
                        key: 'motor_drive',
                        label: 'Момент / ω',
                        dotClass: 'bg-emerald-400',
                      },
                      {
                        key: 'contact',
                        label: 'Контакт Fₜ',
                        dotClass: 'bg-orange-400',
                      },
                      {
                        key: 'reaction',
                        label: 'Реакции R',
                        dotClass: 'bg-cyan-400',
                      },
                    ] as const
                  )
                    .filter((cat) => forceVectorCounts.byCategory[cat.key] > 0)
                    .map((cat) => {
                      const active = forceCategoryFilter[cat.key];
                      return (
                        <button
                          key={cat.key}
                          type="button"
                          data-testid={`viewport-force-cat-${cat.key}`}
                          onClick={() =>
                            setForceCategoryFilter((prev) => ({
                              ...prev,
                              [cat.key]: !prev[cat.key],
                            }))
                          }
                          className={`w-full flex items-center justify-between px-2 py-1.5 rounded-lg text-[11px] transition-colors cursor-pointer ${
                            active
                              ? 'bg-white/[0.05] text-zinc-100 hover:bg-white/[0.09]'
                              : 'text-zinc-500 hover:text-zinc-300 hover:bg-white/[0.03]'
                          }`}
                        >
                          <span className="flex items-center gap-2">
                            <span
                              className={`w-2 h-2 rounded-full ${cat.dotClass} ${
                                active ? 'opacity-100' : 'opacity-30'
                              }`}
                            />
                            <span>{cat.label}</span>
                          </span>
                          <span className="font-mono text-[10px] text-zinc-400">
                            {forceVectorCounts.byCategory[cat.key]}
                          </span>
                        </button>
                      );
                    })}
                </div>

                <div className="text-[10px] text-zinc-500 leading-snug px-1">
                  Наведите курсор на любую стрелку, чтобы подсветить её точное значение.
                </div>
              </div>
            )}
          </div>
        )}

        {referenceViews && (
          <div className="relative">
            <button
              type="button"
              data-testid="viewport-reference-toggle-btn"
              onClick={() => {
                setIsRefPopoverOpen((v) => !v);
                setIsVectorPopoverOpen(false);
              }}
              aria-expanded={isRefPopoverOpen}
              title="Загрузить одну картинку или несколько видов объекта (референсы для склейки слева от CAD)"
              className={`px-2.5 py-1.5 rounded-xl text-[11px] font-medium flex items-center gap-1.5 border backdrop-blur-md shadow-lg cursor-pointer transition-colors ${
                isRefPopoverOpen || loadedRefCount > 0
                  ? 'bg-[#38bdf8]/20 border-[#38bdf8]/50 text-[#7dd3fc]'
                  : 'bg-[#121418]/80 border-white/[0.08] text-zinc-300 hover:text-white hover:bg-white/[0.08]'
              }`}
            >
              <ImageIcon className="w-3.5 h-3.5 shrink-0" />
              <span>Референсы</span>
              {loadedRefCount > 0 && (
                <span className="px-1.5 py-0.2 rounded bg-[#38bdf8]/30 text-white font-mono text-[10px]">
                  {loadedRefCount}
                </span>
              )}
            </button>

            {isRefPopoverOpen && (
              <div
                data-testid="viewport-reference-popover"
                className="absolute right-0 mt-2 w-[360px] max-h-[82vh] overflow-y-auto rounded-2xl bg-[#12141a]/95 backdrop-blur-xl border border-white/[0.12] p-3.5 shadow-2xl z-30"
              >
                <CadReferenceViewsPanel
                  referenceState={referenceViews.state}
                  onChangeReferenceState={referenceViews.onChangeState}
                  activeViewportView={activeView}
                  onRequestCaptureView={(preset) => {
                    if (preset === 'front' || preset === 'right' || preset === 'top') {
                      setActiveView(preset);
                    } else if (preset === 'isometric') {
                      setActiveView('perspective');
                      snapCameraView(WGPU_ISO_THETA, WGPU_ISO_PHI);
                    }
                    referenceViews.onRequestCaptureView?.(preset);
                  }}
                  lastCapturedFrame={referenceViews.lastCapturedFrame}
                  compact
                />
              </div>
            )}
          </div>
        )}

        {windowsWgpuArtifactUrl && (!minimalistWindow || compareOverlayActive) && (
          <div className="flex items-center gap-1.5 bg-[#121418]/80 backdrop-blur-md px-2 py-1 rounded-xl border border-white/[0.08] shadow-lg">
            <button
              type="button"
              onClick={() => {
                const next = !compareOverlayActive;
                setCompareOverlayActive(next);
                if (next) {
                  fitCameraToParts(parts);
                }
              }}
              title="Сравнить с эталонным рендером WGPU"
              className={`px-2 py-0.5 rounded-lg text-[11px] font-medium flex items-center gap-1.5 cursor-pointer transition-colors ${
                compareOverlayActive
                  ? 'bg-amber-400 text-[#0b0d12]'
                  : 'text-zinc-300 hover:text-white hover:bg-white/[0.07]'
              }`}
            >
              <Layers className="w-3.5 h-3.5" />
              <span>Эталон</span>
            </button>
            {compareOverlayActive && (
              <div className="flex items-center gap-1.5 pl-1.5 border-l border-white/[0.08]">
                <Eye className="w-3 h-3 text-amber-400" />
                <input
                  type="range"
                  aria-label="Прозрачность эталона"
                  min={0}
                  max={100}
                  step={5}
                  value={compareOpacity}
                  onChange={(e) => setCompareOpacity(Number(e.target.value))}
                  className="w-16 accent-amber-400 h-1 bg-white/10 rounded cursor-pointer"
                />
                <span className="text-[10px] font-mono text-amber-300 w-7">
                  {compareOpacity}%
                </span>
              </div>
            )}
          </div>
        )}

        <div
          role="group"
          aria-label="Ориентация камеры"
          className="flex items-center gap-0.5 bg-[#121418]/80 backdrop-blur-md p-1 rounded-xl border border-white/[0.08] shadow-lg"
        >
          {(
            [
              {
                id: 'perspective',
                label: 'Изо',
                action: () => {
                  setActiveView('perspective');
                  snapCameraView(WGPU_ISO_THETA, WGPU_ISO_PHI);
                },
              },
              {
                id: 'front',
                label: 'Спереди',
                action: () => setActiveView('front'),
              },
              {
                id: 'right',
                label: 'Справа',
                action: () => setActiveView('right'),
              },
              {
                id: 'top',
                label: 'Сверху',
                action: () => setActiveView('top'),
              },
            ] as const
          ).map((btn) => (
            <button
              key={btn.id}
              type="button"
              onClick={btn.action}
              className={`px-2 py-1 text-[11px] font-medium rounded-lg cursor-pointer transition-colors whitespace-nowrap ${
                activeView === btn.id
                  ? 'bg-white/[0.12] text-white'
                  : 'text-zinc-400 hover:text-zinc-100 hover:bg-white/[0.05]'
              }`}
            >
              {btn.label}
            </button>
          ))}
          <div className="w-px h-3.5 bg-white/[0.08] mx-0.5" />
          <button
            type="button"
            onClick={() => fitCameraToParts(parts)}
            aria-label="Поместить модель в кадр"
            title="Поместить модель в кадр (F)"
            className="p-1.5 rounded-lg text-zinc-400 hover:text-white hover:bg-white/[0.06] cursor-pointer transition-colors"
          >
            <Maximize2 className="w-3.5 h-3.5" />
          </button>
        </div>
      </div>

      {/* Quad Viewport Labels Overlay */}
      {viewportLayout === 'quad' && (
        <div className="absolute inset-0 pointer-events-none">
          <div className="absolute inset-x-0 top-1/2 h-px bg-white/[0.12]" />
          <div className="absolute inset-y-0 left-1/2 w-px bg-white/[0.12]" />
          <span className="absolute top-3 left-3 px-2 py-0.5 bg-[#121418]/80 backdrop-blur-sm text-[11px] font-medium text-zinc-200 rounded-md border border-white/[0.08]">
            Перспектива
          </span>
          <span className="absolute top-14 right-3 px-2 py-0.5 bg-[#121418]/80 backdrop-blur-sm text-[11px] font-medium text-zinc-300 rounded-md border border-white/[0.08]">
            Сверху (XZ)
          </span>
          <span className="absolute bottom-3 left-3 px-2 py-0.5 bg-[#121418]/80 backdrop-blur-sm text-[11px] font-medium text-zinc-300 rounded-md border border-white/[0.08]">
            Справа (YZ)
          </span>
          <span className="absolute bottom-3 right-3 px-2 py-0.5 bg-[#121418]/80 backdrop-blur-sm text-[11px] font-medium text-zinc-300 rounded-md border border-white/[0.08]">
            Спереди (XY)
          </span>
        </div>
      )}

      {/* Single Orthographic View Subtle Indicator */}
      {viewportLayout === 'single' && activeView !== 'perspective' && (
        <div className="absolute top-3 left-3 px-3 py-1 bg-[#121418]/80 backdrop-blur-md text-[11px] text-zinc-300 rounded-lg border border-white/[0.08] pointer-events-none flex items-center gap-2">
          <span className="font-medium text-zinc-100">
            {activeView === 'front'
              ? 'Вид спереди'
              : activeView === 'right'
                ? 'Вид справа'
                : 'Вид сверху'}
          </span>
          <span className="text-zinc-500">· СКМ: 4 вида</span>
        </div>
      )}

      {/* Destruction / Coupled FEM Field Colormap Legend HUD */}
      {destructionCache && activeDestructionFrame && destructionLegend && (
        <div
          data-testid="destruction-field-legend"
          onMouseDown={(e) => e.stopPropagation()}
          className="absolute top-14 right-3 z-20 w-[236px] rounded-xl bg-[#121418]/88 backdrop-blur-md border border-white/[0.10] p-3 shadow-2xl text-zinc-100 space-y-2.5"
        >
          <div className="flex items-center justify-between gap-1.5">
            <span className="text-xs font-medium text-zinc-200 truncate">
              Поле деформаций
            </span>
            <span
              data-testid="viewport-solver-badge"
              className={`text-[10px] font-mono font-medium shrink-0 ${
                destructionCache.solverBackend === 'rust_fem_f64'
                  ? 'text-emerald-400'
                  : 'text-amber-400'
              }`}
            >
              {destructionCache.solverLabel}
            </span>
          </div>

          <div className="grid grid-cols-4 gap-0.5 bg-white/[0.04] p-0.5 rounded-lg border border-white/[0.06]">
            {(
              [
                { id: 'shaded', label: 'Shaded' },
                { id: 'von_mises', label: 'σ_vM' },
                { id: 'plastic_strain', label: 'ε_p' },
                { id: 'damage', label: 'D' },
              ] as { id: DestructionFieldMode; label: string }[]
            ).map((opt) => (
              <button
                key={opt.id}
                type="button"
                data-testid={`viewport-field-${opt.id}`}
                onClick={() => onChangeDestructionFieldMode?.(opt.id)}
                className={`py-1 rounded-md text-[10px] font-mono transition-colors cursor-pointer ${
                  destructionFieldMode === opt.id
                    ? 'bg-white/[0.14] text-white font-semibold'
                    : 'text-zinc-400 hover:text-zinc-100'
                }`}
              >
                {opt.label}
              </button>
            ))}
          </div>

          <div className="flex items-center justify-between gap-2 text-[11px]">
            <span className="text-zinc-400">Масштаб u(t)</span>
            <div className="flex items-center gap-0.5 bg-white/[0.04] p-0.5 rounded-lg border border-white/[0.06]">
              {DEFORMATION_SCALE_PRESETS.map((sc) => (
                <button
                  key={sc}
                  type="button"
                  data-testid={`viewport-scale-${sc}x`}
                  onClick={() => onChangeDestructionDeformScale?.(sc)}
                  className={`px-1.5 py-0.5 rounded-md text-[10px] font-mono tabular-nums cursor-pointer ${
                    destructionDeformScale === sc
                      ? 'bg-white/[0.14] text-white font-semibold'
                      : 'text-zinc-400 hover:text-zinc-100'
                  }`}
                >
                  {sc}×
                </button>
              ))}
            </div>
          </div>

          {destructionFieldMode !== 'shaded' && (
            <div className="space-y-1 pt-2 border-t border-white/[0.07]">
              <div className="flex items-center justify-between text-[10px]">
                <span className="text-zinc-300 truncate">
                  {destructionLegend.titleRu}
                </span>
                <span className="font-mono text-amber-300 shrink-0">
                  {destructionLegend.unit}
                </span>
              </div>

              <div className="relative pt-3 pb-0.5">
                {destructionLegend.yieldMarkerPct !== null && (
                  <div
                    data-testid="yield-marker-indicator"
                    style={{ left: `${destructionLegend.yieldMarkerPct}%` }}
                    className="absolute top-0 -translate-x-1/2 flex flex-col items-center pointer-events-none"
                  >
                    <span className="text-[9px] font-mono font-semibold text-amber-200 leading-none whitespace-nowrap">
                      {destructionLegend.yieldLabel}
                    </span>
                    <div className="w-0.5 h-3.5 bg-amber-200 mt-0.5" />
                  </div>
                )}
                <div
                  className="h-2.5 w-full rounded-sm border border-white/[0.10]"
                  style={{ background: destructionLegend.cssGradient }}
                />
              </div>

              <div className="flex justify-between text-[10px] font-mono tabular-nums text-zinc-400">
                <span>0</span>
                <span>
                  {destructionFieldMode === 'damage'
                    ? '0.50'
                    : destructionFieldMode === 'plastic_strain'
                      ? `${destructionLegend.midValue.toFixed(1)}%`
                      : destructionLegend.midValue.toFixed(0)}
                </span>
                <span className="text-rose-400 font-semibold">
                  {destructionFieldMode === 'damage'
                    ? destructionLegend.maxValue.toFixed(2)
                    : destructionFieldMode === 'plastic_strain'
                      ? `${destructionLegend.maxValue.toFixed(1)}%`
                      : destructionLegend.maxValue.toFixed(0)}
                </span>
              </div>
            </div>
          )}

          <div className="grid grid-cols-2 gap-1.5 pt-2 border-t border-white/[0.07] text-[10px] font-mono tabular-nums">
            <div className="flex justify-between bg-white/[0.03] px-2 py-1 rounded-md">
              <span className="text-zinc-500">σ_vM</span>
              <span className="text-orange-400 font-semibold">
                {activeDestructionFrame.metrics.peakStressMPa.toFixed(0)}
              </span>
            </div>
            <div className="flex justify-between bg-white/[0.03] px-2 py-1 rounded-md">
              <span className="text-zinc-500">u_max</span>
              <span className="text-[#38bdf8] font-semibold">
                {activeDestructionFrame.metrics.maxDisplacementMm.toFixed(2)} мм
              </span>
            </div>
            <div className="flex justify-between bg-white/[0.03] px-2 py-1 rounded-md">
              <span className="text-zinc-500">ε_p</span>
              <span className="text-fuchsia-400 font-semibold">
                {activeDestructionFrame.metrics.maxPlasticStrainPct.toFixed(1)}%
              </span>
            </div>
            <div className="flex justify-between bg-white/[0.03] px-2 py-1 rounded-md">
              <span className="text-zinc-500">D</span>
              <span className="text-rose-400 font-semibold">
                {activeDestructionFrame.metrics.maxDamage.toFixed(2)}
              </span>
            </div>
          </div>
        </div>
      )}

      {/* FEA Von Mises Stress Legend */}
      {renderMode === 'fea_heatmap' && feaResult && !destructionCache && (
        <div className="absolute bottom-4 right-4 bg-[#121418]/88 backdrop-blur-md border border-white/[0.10] rounded-xl p-3 w-56 shadow-2xl">
          <div className="text-[11px] font-medium text-zinc-200 mb-1.5 flex items-center justify-between">
            <span>Напряжения Мизеса</span>
            <span className="font-mono text-amber-300">МПа</span>
          </div>
          <div
            className="h-2.5 w-full rounded-sm mb-1.5"
            style={{
              background:
                'linear-gradient(to right, #0d25f2, #0dd9f2, #10b981, #eab308, #ef4444)',
            }}
          />
          <div className="flex justify-between text-[10px] font-mono text-zinc-400 tabular-nums">
            <span>{feaResult.minVonMisesMPa.toFixed(1)}</span>
            <span>{(feaResult.maxVonMisesMPa * 0.5).toFixed(1)}</span>
            <span className="text-rose-400 font-semibold">
              {feaResult.maxVonMisesMPa.toFixed(1)}
            </span>
          </div>

          <div className="mt-2.5 pt-2 border-t border-white/[0.07]">
            <div className="flex justify-between text-[11px] text-zinc-400 mb-1">
              <span>Масштаб деформаций</span>
              <span className="font-mono text-[#38bdf8]">
                {deformScale.toFixed(0)}×
              </span>
            </div>
            <input
              type="range"
              min={1}
              max={50}
              step={1}
              value={deformScale}
              onChange={(e) => onChangeDeformScale(Number(e.target.value))}
              className="w-full accent-[#38bdf8] h-1 bg-white/10 rounded cursor-pointer"
            />
          </div>

          <div className="mt-2 pt-2 border-t border-white/[0.07] flex flex-col gap-1 text-[11px] font-mono tabular-nums">
            <div className="flex justify-between">
              <span className="text-zinc-500 font-sans">Прогиб</span>
              <span className="text-[#38bdf8]">
                {feaResult.maxDisplacementMm.toFixed(3)} мм
              </span>
            </div>
            <div className="flex justify-between">
              <span className="text-zinc-500 font-sans">Предел σy</span>
              <span className="text-zinc-200">
                {feaResult.yieldStrengthMPa.toFixed(0)} МПа
              </span>
            </div>
            <div className="flex justify-between">
              <span className="text-zinc-500 font-sans">Запас (FoS)</span>
              <span
                className={
                  feaResult.safetyFactor >= 1.5
                    ? 'text-emerald-400 font-semibold'
                    : feaResult.safetyFactor >= 1.0
                      ? 'text-amber-400 font-semibold'
                      : 'text-rose-400 font-semibold'
                }
              >
                {feaResult.safetyFactor.toFixed(2)}
              </span>
            </div>
          </div>
        </div>
      )}

      {/* Interactive Cross-Section Slice Control Bar */}
      {sectionPlane?.enabled && computedSectionInfo && onChangeSectionPlane && (
        <CadSectionControlHud
          config={sectionPlane}
          coordMm={computedSectionInfo.coordMm}
          minMm={computedSectionInfo.minMm}
          maxMm={computedSectionInfo.maxMm}
          hasBottomTimeline={Boolean(destructionCache)}
          onChange={onChangeSectionPlane}
        />
      )}

      {/* Bottom-Left Assembly Part Switcher */}
      {parts.length > 1 && !destructionCache && !hideAssemblyBar && (
        <div
          onMouseDown={(e) => e.stopPropagation()}
          className="absolute bottom-3 left-3 flex items-center gap-1 bg-[#121418]/85 backdrop-blur-md p-1 rounded-xl border border-white/[0.08] shadow-lg"
        >
          {parts.map((p) => (
            <button
              key={p.id}
              type="button"
              onClick={() => onSelectPart(p.id)}
              className={`px-2.5 py-1 rounded-lg text-[11px] font-medium transition-colors cursor-pointer ${
                p.id === selectedPartId
                  ? 'bg-white/[0.14] text-white'
                  : 'text-zinc-400 hover:text-zinc-100 hover:bg-white/[0.06]'
              }`}
            >
              {p.name}
            </button>
          ))}
        </div>
      )}
    </div>
  );
};
