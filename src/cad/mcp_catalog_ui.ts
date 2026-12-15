import { resolveRustEndpoint } from './rust_scene_sync';

export type McpToolCategory =
  | 'Lifecycle'
  | 'Features & CSG'
  | 'Geometry & Mesh'
  | 'Physics & Kinematics'
  | 'FEA Structural'
  | 'Viewport & IO';

export interface McpToolUiMeta {
  name: string;
  category: McpToolCategory;
  description: string;
  defaultParams: Record<string, any>;
  inputSchema?: Record<string, any>;
}

export const DEFAULT_MCP_TOOLS_CATALOG: McpToolUiMeta[] = [
  {
    name: 'create_part',
    category: 'Lifecycle',
    description: 'Initialize a new empty parametric B-Rep / CSG part container',
    defaultParams: {
      part_id: 'bracket_v2',
      name: 'Mounting Bracket V2',
      material: 'steel_1045',
    },
  },
  {
    name: 'list_parts',
    category: 'Lifecycle',
    description: 'List all active parts in the workspace with mass & topology metrics',
    defaultParams: {},
  },
  {
    name: 'delete_part',
    category: 'Lifecycle',
    description: 'Remove a part and its associated kinematic joints from workspace',
    defaultParams: { part_id: 'bracket_v2' },
  },
  {
    name: 'clear_scene',
    category: 'Lifecycle',
    description: 'Clear all parts, joints, FEA results, and coupled simulations',
    defaultParams: {},
  },
  {
    name: 'add_feature_primitive',
    category: 'Features & CSG',
    description:
      'Add a parametric solid primitive (box, cylinder, sphere, cone, spur_gear, polygon_prism, revolve, wheel_rim, helix)',
    defaultParams: {
      part_id: 'gear_pinion',
      primitive_type: 'spur_gear',
      params: {
        teeth: 24,
        module: 2.0,
        pressure_angle_deg: 20,
        face_width: 0.015,
        bore_diameter: 0.012,
        hub_diameter: 0.024,
        hub_length: 0.008,
        keyway_width: 0.004,
        keyway_depth: 0.002,
      },
    },
  },
  {
    name: 'cut_hole',
    category: 'Features & CSG',
    description:
      'Drill a cylindrical through/blind bore with optional DIN 6885 keyway slot',
    defaultParams: {
      part_id: 'active',
      position: [0, 0, 0],
      normal: [0, 0, -1],
      radius: 0.006,
      through: true,
      keyway_width: 0.003,
      keyway_depth: 0.0015,
    },
  },
  {
    name: 'cut_helical_groove',
    category: 'Features & CSG',
    description:
      'Sweep a circular flute or ISO 68-1 60° metric thread along a helical path',
    defaultParams: {
      part_id: 'active',
      helix_radius: 0.005,
      groove_radius: 0.0008,
      pitch: 0.0015,
      height: 0.01,
      starts: 1,
      profile_type: 'metric_60',
    },
  },
  {
    name: 'modify_feature',
    category: 'Features & CSG',
    description:
      'Update parameters of an existing node in the Solid DAG and re-evaluate',
    defaultParams: {
      part_id: 'active',
      feature_id: 'node_root',
      params: { teeth: 28, face_width: 0.018 },
    },
  },
  {
    name: 'manage_feature',
    category: 'Features & CSG',
    description: 'Delete, suppress, or unsuppress a feature node in the DAG',
    defaultParams: {
      part_id: 'active',
      feature_id: 'node_root',
      action: 'suppress',
    },
  },
  {
    name: 'get_feature_tree',
    category: 'Features & CSG',
    description: 'Inspect the complete parametric Solid DAG hierarchy of a part',
    defaultParams: { part_id: 'active' },
  },
  {
    name: 'boolean_difference',
    category: 'Features & CSG',
    description: 'Perform exact CSG Boolean subtraction (A \\ B)',
    defaultParams: {
      part_a: 'active',
      part_b: 'tool_body',
      new_part_id: 'csg_diff_result',
    },
  },
  {
    name: 'boolean_union',
    category: 'Features & CSG',
    description: 'Perform exact CSG Boolean union (A U B) into a manifold solid',
    defaultParams: {
      part_a: 'active',
      part_b: 'boss_body',
      new_part_id: 'csg_union_result',
    },
  },
  {
    name: 'boolean_intersection',
    category: 'Features & CSG',
    description: 'Perform exact CSG Boolean intersection (A ∩ B)',
    defaultParams: {
      part_a: 'active',
      part_b: 'envelope_body',
      new_part_id: 'csg_intersect_result',
    },
  },
  {
    name: 'transform_part',
    category: 'Features & CSG',
    description:
      'Apply 3D translation, Euler rotation (deg), and scale to a part',
    defaultParams: {
      part_id: 'active',
      translation: [0.0, 0.005, 0.0],
      rotation_deg: [0, 15, 0],
      scale: [1, 1, 1],
    },
  },
  {
    name: 'optimize_feature_tree',
    category: 'Features & CSG',
    description:
      'Cost-Based CAD Query Optimizer (EXPLAIN ANALYZE) with algebraic rewrite rules',
    defaultParams: {
      part_id: 'active',
      apply_best_plan: true,
    },
  },
  {
    name: 'tessellate_part',
    category: 'Geometry & Mesh',
    description: 'Re-tessellate B-Rep surfaces to watertight indexed triangle mesh',
    defaultParams: { part_id: 'active', quality: 'high' },
  },
  {
    name: 'query_part_geometry',
    category: 'Geometry & Mesh',
    description:
      'Compute Divergence-theorem volume, CoM, inertia tensor, Euler genus, and named faces',
    defaultParams: { part_id: 'active' },
  },
  {
    name: 'validate_mesh',
    category: 'Geometry & Mesh',
    description:
      'Run full half-edge topological audit (welded vertices, boundary/non-manifold edges, Euler genus)',
    defaultParams: { part_id: 'active' },
  },
  {
    name: 'define_material',
    category: 'Geometry & Mesh',
    description:
      'Register custom isotropic structural & nonlinear material properties',
    defaultParams: {
      id: 'ti_6al_4v_custom',
      name: 'Titanium Ti-6Al-4V Custom',
      density_kg_m3: 4430,
      young_modulus_gpa: 114,
      poisson_ratio: 0.34,
      yield_strength_mpa: 880,
    },
  },
  {
    name: 'update_part',
    category: 'Geometry & Mesh',
    description: "Update a part's name, material, fixed physics state, or display color",
    defaultParams: {
      part_id: 'active',
      material: 'steel_1045',
      color: '#38BDF8',
      is_fixed: false,
    },
  },
  {
    name: 'batch_cad_operations',
    category: 'Geometry & Mesh',
    description:
      'Execute an atomic sequence of CAD operations in a single transactional step',
    defaultParams: {
      operations: [
        { tool: 'query_part_geometry', params: { part_id: 'active' } },
        { tool: 'validate_mesh', params: { part_id: 'active' } },
      ],
    },
  },
  {
    name: 'sculpt_stroke',
    category: 'Geometry & Mesh',
    description:
      'ZBrush-style digital sculpting brush stroke with Dyntopo & symmetry',
    defaultParams: {
      part_id: 'active',
      brush: 'clay_buildup',
      radius_mm: 12,
      strength: 0.55,
      invert: false,
      falloff: 'smooth',
      symmetry_x: true,
      points: [{ position: [0.015, 0.025, 0.02], normal: [0.4, 0.7, 0.58] }],
    },
  },
  {
    name: 'subdivide_mesh',
    category: 'Geometry & Mesh',
    description:
      'Watertight 1-to-4 midpoint triangle subdivision with Taubin smoothing',
    defaultParams: {
      part_id: 'active',
      iterations: 1,
      smooth_factor: 0.15,
    },
  },
  {
    name: 'create_joint',
    category: 'Physics & Kinematics',
    description:
      'Create a kinematic joint (revolute, prismatic, fixed, spherical, gear) in f64 DAE solver',
    defaultParams: {
      joint_id: 'joint_drive',
      joint_type: 'revolute',
      part_a: 'world',
      part_b: 'active',
      anchor_a: [0, 0, 0],
      axis: [0, 0, 1],
    },
  },
  {
    name: 'set_joint_motor',
    category: 'Physics & Kinematics',
    description:
      'Configure angular/linear velocity target and max torque on a kinematic joint',
    defaultParams: {
      joint_id: 'joint_drive',
      target_velocity: 6.283,
      max_force: 45.0,
    },
  },
  {
    name: 'manage_joint',
    category: 'Physics & Kinematics',
    description: 'Delete or modify an existing kinematic joint',
    defaultParams: {
      joint_id: 'joint_drive',
      action: 'delete',
    },
  },
  {
    name: 'run_physics_simulation',
    category: 'Physics & Kinematics',
    description:
      'Step rigid-body assembly dynamics over time and record f64 DAE trajectories',
    defaultParams: {
      duration_seconds: 1.5,
      step_size_ms: 16.6667,
      gravity: [0, -9.81, 0],
    },
  },
  {
    name: 'reset_physics_state',
    category: 'Physics & Kinematics',
    description: 'Reset physics poses, velocities, and clock to t=0',
    defaultParams: {},
  },
  {
    name: 'analyze_mechanism',
    category: 'Physics & Kinematics',
    description:
      'Analyze mechanism degrees of freedom (DOF), mobility, and redundant constraints',
    defaultParams: {},
  },
  {
    name: 'check_interference',
    category: 'Physics & Kinematics',
    description: 'Check pairwise geometric interference and minimum clearance',
    defaultParams: { ignore_adjacent: false, length_unit: 'mm' },
  },
  {
    name: 'sweep_joint',
    category: 'Physics & Kinematics',
    description:
      'Sweep a revolute or prismatic joint across [start_angle, end_angle] checking collisions',
    defaultParams: {
      joint_id: 'joint_drive',
      start_angle: 0,
      end_angle: 90,
      steps: 18,
    },
  },
  {
    name: 'run_fea_analysis',
    category: 'FEA Structural',
    description:
      'Assemble TET4/TET10 global stiffness matrix K*u=f and solve von Mises stresses',
    defaultParams: {
      part_id: 'active',
      fixed_faces: ['min_x'],
      applied_forces: [{ face_id: 'max_x', force_vector: [0, -1200, 0] }],
    },
  },
  {
    name: 'get_fea_heatmap_image',
    category: 'FEA Structural',
    description:
      'Render deformed structural mesh with von Mises stress colormap to Base64 PNG',
    defaultParams: {
      part_id: 'active',
      width: 1280,
      height: 720,
      deform_scale: 15.0,
    },
  },
  {
    name: 'capture_viewport',
    category: 'Viewport & IO',
    description: 'Render offscreen WGPU viewport snapshot to Base64 PNG',
    defaultParams: {
      width: 1280,
      height: 720,
      camera_preset: 'isometric',
      debug_mode: 'shaded',
    },
  },
  {
    name: 'open_preview_window',
    category: 'Viewport & IO',
    description: 'Focus interactive 3D inspection window on target part',
    defaultParams: { part_id: 'active', title: 'MCP-CAD 3D Interactive Viewer' },
  },
  {
    name: 'import_stl',
    category: 'Viewport & IO',
    description: 'Import external ASCII or binary STL mesh into a solid body',
    defaultParams: { part_id: 'imported_mesh', file_path: 'output/spur_gear.stl' },
  },
  {
    name: 'export_stl',
    category: 'Viewport & IO',
    description: 'Export watertight tessellated part mesh to binary or ASCII STL file',
    defaultParams: {
      part_id: 'active',
      filepath: 'output/part_export.stl',
      binary: true,
    },
  },
  {
    name: 'get_simulation_metrics_json',
    category: 'Viewport & IO',
    description:
      'Export full JSON telemetry report (geometry, topology, kinematics, FEA safety factor)',
    defaultParams: { include_planar_faces: true },
  },
];

function inferToolCategory(name: string): McpToolCategory {
  const existing = DEFAULT_MCP_TOOLS_CATALOG.find((t) => t.name === name);
  if (existing) return existing.category;
  if (
    name.includes('fea') ||
    name.includes('gear_strength') ||
    name.includes('load_cases')
  ) {
    return 'FEA Structural';
  }
  if (
    name.includes('joint') ||
    name.includes('physics') ||
    name.includes('mechanism') ||
    name.includes('interference') ||
    name.includes('coupled_simulation') ||
    name.includes('simulation_frame')
  ) {
    return 'Physics & Kinematics';
  }
  if (
    name.includes('part') &&
    (name.startsWith('create') ||
      name.startsWith('list') ||
      name.startsWith('delete') ||
      name.startsWith('clone') ||
      name.startsWith('update') ||
      name.includes('scene') ||
      name.includes('project') ||
      name.includes('units') ||
      name.includes('requirements'))
  ) {
    return 'Lifecycle';
  }
  if (
    name.includes('mesh') ||
    name.includes('geometry') ||
    name.includes('material') ||
    name.includes('sculpt') ||
    name.includes('subdivide') ||
    name.includes('tessellate')
  ) {
    return 'Geometry & Mesh';
  }
  if (
    name.includes('viewport') ||
    name.includes('preview') ||
    name.includes('stl') ||
    name.includes('metrics')
  ) {
    return 'Viewport & IO';
  }
  return 'Features & CSG';
}

function buildDefaultParamsFromSchema(
  schema: Record<string, any> | undefined
): Record<string, any> {
  if (!schema || typeof schema.properties !== 'object') return {};
  const required = Array.isArray(schema.required) ? schema.required : [];
  const out: Record<string, any> = {};
  for (const key of required) {
    const prop = schema.properties[key];
    if (!prop) continue;
    if (key === 'part_id' || key === 'part_a') out[key] = 'active';
    else if (prop.type === 'number' || prop.type === 'integer') out[key] = 1;
    else if (prop.type === 'boolean') out[key] = false;
    else if (prop.type === 'array') out[key] = [];
    else if (prop.type === 'object') out[key] = {};
    else if (Array.isArray(prop.enum) && prop.enum.length > 0)
      out[key] = prop.enum[0];
    else out[key] = '';
  }
  return out;
}

/**
 * Fetches the authoritative tool list (`tools/list`) from the Rust MCP server and merges
 * it with UI categories and default JSON templates.
 */
export async function fetchRustMcpToolsCatalog(
  endpointUrl: string = '',
  signal?: AbortSignal
): Promise<McpToolUiMeta[]> {
  const resolved = resolveRustEndpoint(endpointUrl);
  if (!resolved.ok) {
    return DEFAULT_MCP_TOOLS_CATALOG;
  }

  const res = await fetch(resolved.mcpUrl, {
    method: 'POST',
    headers: { 'Content-Type': 'application/json' },
    body: JSON.stringify({
      jsonrpc: '2.0',
      id: Date.now(),
      method: 'tools/list',
      params: {},
    }),
    signal,
  });

  if (!res.ok) {
    return DEFAULT_MCP_TOOLS_CATALOG;
  }

  const rpc = await res.json();
  const tools = rpc?.result?.tools;
  if (!Array.isArray(tools) || tools.length === 0) {
    return DEFAULT_MCP_TOOLS_CATALOG;
  }

  const metaByName = new Map(
    DEFAULT_MCP_TOOLS_CATALOG.map((item) => [item.name, item])
  );

  return tools.map((t: any): McpToolUiMeta => {
    const name = String(t?.name || '');
    const existing = metaByName.get(name);
    return {
      name,
      category: existing?.category ?? inferToolCategory(name),
      description: String(t?.description || existing?.description || ''),
      defaultParams:
        existing?.defaultParams ?? buildDefaultParamsFromSchema(t?.inputSchema),
      inputSchema: t?.inputSchema,
    };
  });
}
