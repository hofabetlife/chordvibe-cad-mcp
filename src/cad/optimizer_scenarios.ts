import type { DagNode } from '../types/cad';

export type CadRewriteRuleId =
  | 'R1_TRANSFORM_FUSION'
  | 'R2_AABB_DEAD_OP_CULLING'
  | 'R3_DEMORGAN_CSG_BATCH'
  | 'R4_COAXIAL_REVOLVE_REDUCTION'
  | 'R5_ANALYTICAL_PRISM_THREAD_FUSION';

export interface AppliedRewriteRule {
  ruleId: string;
  title: string;
  sqlAnalogy: string;
  description: string;
  nodesRemoved: number;
  costSaved: number;
}

export interface CadPlanCostBreakdown {
  estimatedTimeMs: number;
  estimatedTriangles: number;
  sliverRiskScore: number;
  bspSplitDepth: number;
  fullMeshPasses: number;
  totalCostScore: number;
}

export interface CadExecutionPlan {
  planId: string;
  strategyName: string;
  sqlEquivalent: string;
  isSelectedBest: boolean;
  dag: DagNode[];
  appliedRules: AppliedRewriteRule[];
  costBreakdown: CadPlanCostBreakdown;
  explainTree: string[];
}

export interface CadQueryOptimizationReport {
  partId: string;
  partName: string;
  originalNodeCount: number;
  optimalNodeCount: number;
  originalCost: number;
  optimalCost: number;
  costReductionPct: number;
  sliverRiskReductionPct: number;
  speedupFactor: number;
  invariantCheck: {
    volumeBeforeM3: number;
    volumeAfterM3: number;
    volumeDeltaPct: number;
    genusBefore: number;
    genusAfter: number;
    watertightBefore: boolean;
    watertightAfter: boolean;
    equivalenceVerified: boolean;
  };
  candidatePlans: CadExecutionPlan[];
  bestPlan: CadExecutionPlan;
  explainAnalyzeText?: string;
}

export interface AiUnoptimizedScenario {
  id: string;
  title: string;
  shortTag: string;
  description: string;
  materialId: string;
  density: number;
  position: [number, number, number];
  dag: DagNode[];
}

/**
 * Declarative unoptimized benchmark scenarios executed on the Rust server via `optimize_feature_tree`.
 */
export const AI_UNOPTIMIZED_SCENARIOS: AiUnoptimizedScenario[] = [
  {
    id: 'ai_unopt_bushing',
    title: 'AI Coaxial Sleeve Bushing (5-Step 3D CSG + Inverse Transforms)',
    shortTag: '3D CSG → 2D Revolve',
    description:
      'ИИ строит втулку Ø56×60мм через 3D цилиндр, булево вычитание, сверление сквозного отверстия Ø28мм и две взаимно обратные трансформации. Оптимизатор сворачивает всю цепочку в один аналитический 2D-профиль вращения (Revolve) со сквозным каналом.',
    materialId: 'steel_1045',
    density: 7850,
    position: [0, 0.032, 0],
    dag: [
      {
        id: 'node_cyl_outer',
        name: 'Outer Cylinder Ø56×60mm',
        type: 'cylinder',
        params: { radius: 0.028, height: 0.06 },
        enabled: true,
      },
      {
        id: 'node_bore_cut',
        name: 'Through-Bore Cut Ø28mm',
        type: 'cut_hole',
        params: {
          position: [0, 0, 0],
          normal: [0, 0, -1],
          radius: 0.014,
          depth: 0.06,
          through: true,
        },
        enabled: true,
      },
      {
        id: 'node_tr_up',
        name: 'Transform Shift +12mm Y',
        type: 'transform',
        params: {
          translation: [0, 0.012, 0],
          rotation_deg: [0, 15, 0],
          scale: [1, 1, 1],
        },
        enabled: true,
      },
      {
        id: 'node_tr_down',
        name: 'Transform Shift -12mm Y (Re-center)',
        type: 'transform',
        params: {
          translation: [0, -0.012, 0],
          rotation_deg: [0, -15, 0],
          scale: [1, 1, 1],
        },
        enabled: true,
      },
    ],
  },
  {
    id: 'ai_unopt_flange_plate',
    title: 'AI Perforated Plate (8-Step Chained CSG + Duplicate + Out-of-AABB Cut)',
    shortTag: 'De Morgan Batch + AABB Cull',
    description:
      'ИИ последовательно вычитает отверстия по одному, случайно дублирует левое отверстие дважды, добавляет фантомное сверление за пределами габаритов плиты (X=220мм) и цепочку сдвигов. Оптимизатор применяет закон Де Моргана A \\ (B1 U B2), отсекает промах по AABB и дедуплицирует узлы.',
    materialId: 'alu_6061',
    density: 2700,
    position: [0, 0.022, 0],
    dag: [
      {
        id: 'node_plate_base',
        name: 'Base Plate 100×40×24mm',
        type: 'box',
        params: { width: 0.1, height: 0.04, depth: 0.024 },
        enabled: true,
      },
      {
        id: 'node_hole_left_1',
        name: 'Left Bore Ø16mm (Pass 1)',
        type: 'cut_hole',
        params: {
          position: [-0.025, 0, 0],
          normal: [0, 0, -1],
          radius: 0.008,
          depth: 0.025,
          through: true,
        },
        enabled: true,
      },
      {
        id: 'node_hole_left_dup',
        name: 'Duplicate Left Bore Ø16mm (AI Retry)',
        type: 'cut_hole',
        params: {
          position: [-0.025, 0, 0],
          normal: [0, 0, -1],
          radius: 0.008,
          depth: 0.025,
          through: true,
        },
        enabled: true,
      },
      {
        id: 'node_hole_right',
        name: 'Right Bore Ø16mm',
        type: 'cut_hole',
        params: {
          position: [0.025, 0, 0],
          normal: [0, 0, -1],
          radius: 0.008,
          depth: 0.025,
          through: true,
        },
        enabled: true,
      },
      {
        id: 'node_hole_missed_aabb',
        name: 'Ghost Bore at X=+220mm (Outside AABB)',
        type: 'cut_hole',
        params: {
          position: [0.22, 0, 0],
          normal: [0, 0, -1],
          radius: 0.006,
          depth: 0.025,
        },
        enabled: true,
      },
      {
        id: 'node_tr_identity',
        name: 'Transform Identity [0, 0, 0]',
        type: 'transform',
        params: {
          translation: [0, 0, 0],
          rotation_deg: [0, 0, 0],
          scale: [1, 1, 1],
        },
        enabled: true,
      },
    ],
  },
  {
    id: 'ai_unopt_hex_nut',
    title: 'AI M10 Hex Nut Chain (Unfused Prism + CSG Bore + Thread)',
    shortTag: 'Kernel Pushdown',
    description:
      'ИИ строит гайку М10 DIN 934 отдельными шагами: шестигранник, сверление отверстия Ø8.5мм, нарезка резьбы М10×1.5 и единичная трансформация. Оптимизатор проталкивает параметры отверстия и резьбы напрямую в аналитическое ядро призмы.',
    materialId: 'steel_4140',
    density: 7850,
    position: [0, 0.006, 0],
    dag: [
      {
        id: 'node_hex_raw',
        name: 'Hex Prism (DIN 934, S=17mm)',
        type: 'polygon_prism',
        params: {
          sides: 6,
          outer_radius: 0.0098,
          height: 0.008,
          chamfer_radius: 0.0012,
        },
        enabled: true,
      },
      {
        id: 'node_bore_m85',
        name: 'Center Bore Ø8.5mm',
        type: 'cut_hole',
        params: {
          position: [0, 0, 0],
          normal: [0, 0, -1],
          radius: 0.00425,
          depth: 0.008,
          through: true,
        },
        enabled: true,
      },
      {
        id: 'node_thread_m10',
        name: 'ISO 68-1 Thread (M10×1.5)',
        type: 'cut_helical_groove',
        params: {
          helix_radius: 0.005,
          groove_radius: 0.0008,
          pitch: 0.0015,
          height: 0.008,
          starts: 1,
          profile_type: 'metric_60',
        },
        enabled: true,
      },
      {
        id: 'node_noop_transform',
        name: 'Transform Zero Offset',
        type: 'transform',
        params: {
          translation: [0, 0, 0],
          rotation_deg: [0, 0, 0],
          scale: [1, 1, 1],
        },
        enabled: true,
      },
    ],
  },
];

function mapRustFeatureOpToDagType(op: unknown): {
  type: DagNode['type'];
  params: Record<string, any>;
} {
  if (!op || typeof op !== 'object') {
    return { type: 'box', params: {} };
  }
  const entries = Object.entries(op as Record<string, unknown>);
  if (entries.length === 0) {
    return { type: 'box', params: {} };
  }
  const [variant, body] = entries[0];
  const params =
    body && typeof body === 'object' && !Array.isArray(body)
      ? (body as Record<string, any>)
      : {};
  const map: Record<string, DagNode['type']> = {
    AddBox: 'box',
    AddCylinder: 'cylinder',
    AddSphere: 'sphere',
    AddCone: 'cone',
    AddPolygonPrism: 'polygon_prism',
    AddSpurGear: 'spur_gear',
    AddRevolve: 'revolve',
    AddWheelRim: 'wheel_rim',
    AddHelix: 'helix',
    CutHole: 'cut_hole',
    CutHelicalGroove: 'cut_helical_groove',
    BooleanUnion: 'boolean_union',
    BooleanDifference: 'boolean_difference',
    BooleanIntersection: 'boolean_intersection',
    Transform: 'transform',
    ImportedMesh: 'stl_import',
    AddSculptClaySphere: 'sculpt_clay_sphere',
    AddSculptBustBlank: 'sculpt_bust_blank',
    SubdivideMesh: 'subdivide_mesh',
    SculptStroke: 'sculpt_stroke',
  };
  return { type: map[variant] ?? 'box', params };
}

function mapRustPlan(raw: any): CadExecutionPlan {
  const rawDag = Array.isArray(raw?.dag) ? raw.dag : [];
  const dag: DagNode[] = rawDag.map((n: any, idx: number) => {
    const mapped = mapRustFeatureOpToDagType(n?.op);
    return {
      id: String(n?.id || `plan_node_${idx}`),
      name: String(n?.name || mapped.type),
      type: mapped.type,
      params: mapped.params,
      enabled: n?.enabled !== false,
    };
  });

  const rawRules = Array.isArray(raw?.applied_rules) ? raw.applied_rules : [];
  const appliedRules: AppliedRewriteRule[] = rawRules.map((r: any) => ({
    ruleId: String(r?.rule_id || 'RULE'),
    title: String(r?.rule_name || r?.rule_id || 'Rewrite Rule'),
    sqlAnalogy: String(r?.algebra_expr || ''),
    description: String(r?.description || ''),
    nodesRemoved: Math.max(
      0,
      Number(r?.nodes_before ?? 0) - Number(r?.nodes_after ?? 0)
    ),
    costSaved: Math.round(Number(r?.cost_delta ?? 0) * 10) / 10,
  }));

  const cost = raw?.cost || {};
  return {
    planId: String(raw?.plan_id || 'plan'),
    strategyName: String(raw?.plan_name || raw?.plan_id || 'Plan'),
    sqlEquivalent: '',
    isSelectedBest: Boolean(raw?.is_selected),
    dag,
    appliedRules,
    costBreakdown: {
      estimatedTimeMs: Math.round(Number(cost.estimated_time_ms ?? 0) * 10) / 10,
      estimatedTriangles: Number(cost.estimated_triangles ?? 0),
      sliverRiskScore: Math.round(Number(cost.sliver_risk_score ?? 0)),
      bspSplitDepth: Number(cost.bsp_split_depth ?? 0),
      fullMeshPasses: Number(cost.full_mesh_passes ?? 0),
      totalCostScore: Math.round(Number(cost.total_cost_score ?? 0) * 10) / 10,
    },
    explainTree: Array.isArray(raw?.explain_tree)
      ? raw.explain_tree.map((s: unknown) => String(s))
      : [],
  };
}

/**
 * Maps a raw Rust `optimize_feature_tree` MCP JSON payload into UI display state.
 */
export function mapRustOptimizationReport(
  raw: Record<string, any>
): CadQueryOptimizationReport {
  const candidatesRaw = Array.isArray(raw.candidate_plans)
    ? raw.candidate_plans
    : [];
  const candidatePlans = candidatesRaw.map(mapRustPlan);
  const bestPlan = raw.physical_plan
    ? mapRustPlan(raw.physical_plan)
    : candidatePlans.find((p) => p.isSelectedBest) ||
      candidatePlans[candidatePlans.length - 1] ||
      mapRustPlan({});
  const eq = raw.equivalence_verification || {};

  return {
    partId: String(raw.part_id || ''),
    partName: String(raw.part_name || raw.part_id || ''),
    originalNodeCount: Number(raw.logical_nodes_count ?? 0),
    optimalNodeCount: Number(raw.physical_nodes_count ?? bestPlan.dag.length),
    originalCost: Math.round(Number(raw.logical_cost ?? 0) * 10) / 10,
    optimalCost: Math.round(Number(raw.physical_cost ?? 0) * 10) / 10,
    costReductionPct: Math.round(Number(raw.cost_reduction_pct ?? 0) * 10) / 10,
    sliverRiskReductionPct:
      Math.round(Number(raw.sliver_risk_reduction_pct ?? 0) * 10) / 10,
    speedupFactor:
      Math.round(Number(raw.speedup_factor ?? raw.estimated_speedup_x ?? 1) * 100) /
      100,
    invariantCheck: {
      volumeBeforeM3: Number(eq.volume_before_m3 ?? 0),
      volumeAfterM3: Number(eq.volume_after_m3 ?? 0),
      volumeDeltaPct: Number(eq.volume_delta_pct ?? 0),
      genusBefore: Number(eq.genus_before ?? 0),
      genusAfter: Number(eq.genus_after ?? 0),
      watertightBefore: Boolean(eq.watertight_before ?? true),
      watertightAfter: Boolean(eq.watertight_after ?? true),
      equivalenceVerified: Boolean(eq.passed ?? true),
    },
    candidatePlans: candidatePlans.length > 0 ? candidatePlans : [bestPlan],
    bestPlan,
    explainAnalyzeText:
      typeof raw.explain_analyze_text === 'string'
        ? raw.explain_analyze_text
        : undefined,
  };
}
