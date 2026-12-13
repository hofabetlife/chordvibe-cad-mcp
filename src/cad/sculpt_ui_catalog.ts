export type SculptBrushType =
  | 'standard'
  | 'clay_buildup'
  | 'inflate'
  | 'smooth'
  | 'flatten'
  | 'crease'
  | 'move'
  | 'snake_hook';

export type SculptFalloffType = 'smooth' | 'linear' | 'sharp' | 'plateau';

export type SculptMatcapId =
  | 'zbrush_red_wax'
  | 'terracotta_clay'
  | 'plastiline_grey'
  | 'bronze_patina'
  | 'skin_ceramic'
  | 'cad_pbr';

export interface SculptSymmetryConfig {
  x: boolean;
  y: boolean;
  z: boolean;
  radialCount: number; // 1 = off, 2..16 = radial symmetry around Z axis
}

export interface SculptDyntopoConfig {
  /** Enable local adaptive dynamic topology remeshing during sculpting */
  enabled: boolean;
  /** 'relative' scales detail with brush radius; 'constant' uses fixed edge length in mm */
  mode: 'relative' | 'constant';
  /** Target edge length as fraction of brush radius (e.g. 0.22 => ~2.2mm at R=10mm) */
  detailRatio: number;
  /** Fixed target edge length in mm when mode === 'constant' */
  constantDetailMm: number;
  /** Hysteresis upper multiplier (split edges longer than target * splitFactor) */
  splitFactor: number;
  /** Hysteresis lower multiplier (collapse edges shorter than target * collapseFactor) */
  collapseFactor: number;
}

export interface SculptBrushConfig {
  brush: SculptBrushType;
  /** Brush radius in millimeters (UI units). Converted to meters (radiusMm * 0.001) in Rust engine */
  radiusMm: number;
  /** Z Intensity in [0.01 .. 1.0] */
  strength: number;
  /** False = ZAdd (push out / build), True = ZSub (carve in / dig) */
  invert: boolean;
  /** Radial falloff curve profile */
  falloff: SculptFalloffType;
  /** Mirror & radial symmetry settings */
  symmetry: SculptSymmetryConfig;
  /** Legacy flag kept for DAG/MCP compatibility; triggers initial coarse CAD subdivision */
  autoSubdivide: boolean;
  /** Dynamic Topology (Dyntopo) adaptive split/collapse/flip configuration */
  dyntopo?: SculptDyntopoConfig;
  /** Active ZBrush MatCap / clay shading preset */
  clayMatcap: SculptMatcapId;
  /** Overlay wireframe (Polyframe Shift+F in ZBrush) */
  wireframeOverlay: boolean;
}

export interface SculptStrokePoint {
  /** Hit position in part-local SI meters [x, y, z] */
  position: [number, number, number];
  /** Outward surface normal at hit point [nx, ny, nz] */
  normal: [number, number, number];
  /** Drag delta vector in part-local SI meters [dx, dy, dz] (used by Move, Snake Hook, Crease) */
  delta?: [number, number, number];
}

export interface SculptBrushMetadata {
  id: SculptBrushType;
  nameRu: string;
  zbrushName: string;
  hotkey: string;
  descriptionRu: string;
}

export const SCULPT_BRUSH_CATALOG: SculptBrushMetadata[] = [
  {
    id: 'standard',
    nameRu: 'Стандарт (Standard)',
    zbrushName: 'B-S-T',
    hotkey: '1',
    descriptionRu:
      'Классическая кисть: плавное наращивание (ZAdd) или вдавливание (ZSub) вдоль усреднённой нормали с адаптивной сеткой.',
  },
  {
    id: 'clay_buildup',
    nameRu: 'Наращивание глины (Clay Buildup)',
    zbrushName: 'B-C-B',
    hotkey: '2',
    descriptionRu:
      'Наложение плоских слоёв скульптурной глины с выраженным плато для быстрого набора объёма.',
  },
  {
    id: 'inflate',
    nameRu: 'Раздувание (Inflate)',
    zbrushName: 'B-I-N',
    hotkey: '3',
    descriptionRu:
      'Расширение или сжатие объёма вдоль собственных нормалей каждой вершины без потери плотности сетки.',
  },
  {
    id: 'smooth',
    nameRu: 'Сглаживание (Smooth)',
    zbrushName: 'Shift',
    hotkey: '4',
    descriptionRu:
      'Сохраняющее объём сглаживание Таубина и перестройка треугольников (Delaunay) без разрыва швов.',
  },
  {
    id: 'flatten',
    nameRu: 'Выравнивание (Trim Dynamic / Flatten)',
    zbrushName: 'B-T-D',
    hotkey: '5',
    descriptionRu:
      'Срезание и полировка поверхности к локальной усреднённой плоскости под курсором (фаски, грани).',
  },
  {
    id: 'crease',
    nameRu: 'Складка / Шов (DamStandard)',
    zbrushName: 'B-D-S',
    hotkey: '6',
    descriptionRu:
      'Прорезание острых канавок и складок со стягиванием краёв и авто-уточнением топологии вдоль шва.',
  },
  {
    id: 'move',
    nameRu: 'Перемещение (Move Topological)',
    zbrushName: 'B-M-V',
    hotkey: '7',
    descriptionRu:
      'Свободный захват и перетягивание участка формы в пространстве с авто-добавлением полигонов на растяжении.',
  },
  {
    id: 'snake_hook',
    nameRu: 'Вытягивание (Snake Hook)',
    zbrushName: 'B-S-H',
    hotkey: '8',
    descriptionRu:
      'Бесконечное вытягивание рогов, отростков и деталей в пустое пространство с динамической тесселяцией Dyntopo.',
  },
];

export const SCULPT_MATCAP_CATALOG: {
  id: SculptMatcapId;
  nameRu: string;
  colorHex: string;
  roughness: number;
  metalness: number;
  emissiveHex: string;
  sheenHex: string;
}[] = [
  {
    id: 'zbrush_red_wax',
    nameRu: 'Red Wax (Красный воск ZBrush)',
    colorHex: '#a8342a',
    roughness: 0.34,
    metalness: 0.06,
    emissiveHex: '#280705',
    sheenHex: '#ff8a73',
  },
  {
    id: 'terracotta_clay',
    nameRu: 'Terracotta (Терракотовая глина)',
    colorHex: '#bc6240',
    roughness: 0.56,
    metalness: 0.04,
    emissiveHex: '#1c0b05',
    sheenHex: '#f0a686',
  },
  {
    id: 'plastiline_grey',
    nameRu: 'Sculpt Grey (Серый пластилин)',
    colorHex: '#7d8691',
    roughness: 0.42,
    metalness: 0.08,
    emissiveHex: '#0d1014',
    sheenHex: '#cbd5e1',
  },
  {
    id: 'bronze_patina',
    nameRu: 'Bronze Patina (Литая бронза)',
    colorHex: '#947043',
    roughness: 0.28,
    metalness: 0.65,
    emissiveHex: '#140e06',
    sheenHex: '#ffd8a8',
  },
  {
    id: 'skin_ceramic',
    nameRu: 'Ivory Ceramic (Слоновая кость)',
    colorHex: '#dccab9',
    roughness: 0.32,
    metalness: 0.03,
    emissiveHex: '#1f1712',
    sheenHex: '#fff5ec',
  },
  {
    id: 'cad_pbr',
    nameRu: 'CAD PBR (Инженерный материал)',
    colorHex: '#64748b',
    roughness: 0.35,
    metalness: 0.75,
    emissiveHex: '#000000',
    sheenHex: '#94a3b8',
  },
];

export const DEFAULT_SCULPT_DYNTOPO_CONFIG: SculptDyntopoConfig = {
  enabled: true,
  mode: 'relative',
  detailRatio: 0.22,
  constantDetailMm: 1.8,
  splitFactor: 1.48,
  collapseFactor: 0.48,
};

export const DEFAULT_SCULPT_BRUSH_CONFIG: SculptBrushConfig = {
  brush: 'standard',
  radiusMm: 10,
  strength: 0.5,
  invert: false,
  falloff: 'smooth',
  symmetry: {
    x: true,
    y: false,
    z: false,
    radialCount: 1,
  },
  autoSubdivide: true,
  dyntopo: { ...DEFAULT_SCULPT_DYNTOPO_CONFIG },
  clayMatcap: 'zbrush_red_wax',
  wireframeOverlay: false,
};

/**
 * Resolves effective Dyntopo configuration (applying UI slider bounds & defaults).
 */
export function resolveSculptDyntopoConfig(
  config: SculptBrushConfig
): SculptDyntopoConfig {
  const base = DEFAULT_SCULPT_DYNTOPO_CONFIG;
  const d = config.dyntopo;
  if (!d) return { ...base };
  const splitFactor = Math.max(1.25, Math.min(2.4, d.splitFactor ?? base.splitFactor));
  const maxAllowedCollapse = splitFactor / 2.2;
  const collapseFactor = Math.max(
    0.2,
    Math.min(maxAllowedCollapse, d.collapseFactor ?? base.collapseFactor)
  );
  return {
    enabled: d.enabled ?? base.enabled,
    mode: d.mode ?? base.mode,
    detailRatio: Math.max(0.08, Math.min(0.6, d.detailRatio ?? base.detailRatio)),
    constantDetailMm: Math.max(
      0.35,
      Math.min(12, d.constantDetailMm ?? base.constantDetailMm)
    ),
    splitFactor,
    collapseFactor,
  };
}

/**
 * Computes UI display thresholds (L_min, L_max in meters) for Dyntopo edge indicators.
 */
export function computeDyntopoEdgeThresholds(config: SculptBrushConfig): {
  targetEdgeM: number;
  lMinM: number;
  lMaxM: number;
  dyntopo: SculptDyntopoConfig;
} {
  const dyntopo = resolveSculptDyntopoConfig(config);
  const radiusM = Math.max(0.001, config.radiusMm * 0.001);
  const rawTargetM =
    dyntopo.mode === 'constant'
      ? dyntopo.constantDetailMm * 0.001
      : radiusM * dyntopo.detailRatio;
  const targetEdgeM = Math.max(0.00035, Math.min(0.015, rawTargetM));
  return {
    targetEdgeM,
    lMinM: targetEdgeM * dyntopo.collapseFactor,
    lMaxM: targetEdgeM * dyntopo.splitFactor,
    dyntopo,
  };
}
