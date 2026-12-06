import {
  CadPart,
  DestructionSimConfig,
  FeaBoundaryCondition,
  FeaSimulationResult,
  KinematicJoint,
  MaterialSpec,
  QualityPreset,
  RenderMode,
  SimulationSubMode,
} from '../types/cad';
import { getMaterialById } from './materials';
import {
  createBoxMesh,
  createLightbulbRevolveMesh,
  createRevolveMesh,
  createSculptBustBlankMesh,
  createSculptClaySphereMesh,
  evaluateFeatureTree,
} from './primitives';
import { runLinearFeaSolver } from './fea_solver';
import { getPresetDestructionConfig } from './destruction_engine';
import { AI_UNOPTIMIZED_SCENARIOS } from './query_optimizer';

export const NATIVE_STL_MATERIAL_BY_URL: Record<string, string> = {
  '/output/v8_racing_piston.stl': 'alu_6061',
  '/output/spur_gear.stl': 'steel_1045',
  '/output/nut_m10.stl': 'steel_4140',
  '/output/drill_bit.stl': 'ti_6al_4v',
  '/output/car_rim.stl': 'alu_6061',
  '/output/lightbulb_e27.stl': 'borosilicate_glass',
};

export interface ScenePresetBuildResult {
  parts: CadPart[];
  selectedPartId: string;
  joints: KinematicJoint[];
  feaResult: FeaSimulationResult | null;
  renderModeOverride?: RenderMode;
  destructionConfigOverride?: DestructionSimConfig;
  simulationSubModeOverride?: SimulationSubMode;
  clearSculptStacks?: boolean;
}

/**
 * Builds the pure scene geometry, DAG, joints, and optional FEA/destruction configuration
 * for a named Web Studio / QA preset with Windows WGPU Z-axis parity.
 */
export function buildScenePresetData(
  presetId: string,
  q: QualityPreset,
  materials: MaterialSpec[]
): ScenePresetBuildResult | null {
  if (presetId === 'spur_gear') {
    // Exact match to qa_wide_scan.rs line 1134 (spur_gear_hub_keyway)
    const dag = [
      {
        id: 'node_1',
        name: 'Spur Gear (Z=20, m=2.0, Hub+Keyway)',
        type: 'spur_gear' as const,
        params: {
          teeth: 20,
          module: 2.0,
          pressure_angle_deg: 20,
          face_width: 0.015,
          bore_diameter: 0.012,
          hub_diameter: 0.025,
          hub_length: 0.01,
          keyway_width: 0.004,
          keyway_depth: 0.0018,
        },
        enabled: true,
      },
    ];
    const gearMesh = evaluateFeatureTree(dag, q, 7850);
    const gearPart: CadPart = {
      id: 'spur_gear_1',
      name: 'Involute Spur Gear Z20',
      materialId: 'steel_1045',
      dag,
      mesh: gearMesh,
      visible: true,
      position: [0, 0, 0],
      rotation: [0, 0, 0],
      scale: [1, 1, 1],
    };
    return {
      parts: [gearPart],
      selectedPartId: gearPart.id,
      joints: [
        {
          id: 'joint_shaft',
          name: 'Main Drive Shaft',
          type: 'revolute',
          partA: 'world',
          partB: gearPart.id,
          anchor: [0, 0, 0],
          axis: [0, 0, 1],
          motorSpeedRpm: 35,
          motorTorqueNm: 45,
          motorEnabled: true,
          currentAngleRad: 0,
        },
      ],
      feaResult: null,
    };
  }

  if (presetId === 'hex_nut_m10') {
    const dag = [
      {
        id: 'node_1',
        name: 'Hex Prism (DIN 934, S=17mm)',
        type: 'polygon_prism' as const,
        params: {
          sides: 6,
          outer_radius: 0.0098,
          height: 0.008,
          chamfer_radius: 0.0012,
        },
        enabled: true,
      },
      {
        id: 'node_2',
        name: 'Center Bore Ø8.5mm',
        type: 'cut_hole' as const,
        params: {
          position: [0, 0, 0],
          normal: [0, 0, -1],
          radius: 0.00425,
          depth: 0.008,
        },
        enabled: true,
      },
      {
        id: 'node_3',
        name: 'ISO 68-1 Thread (M10×1.5)',
        type: 'cut_helical_groove' as const,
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
    ];
    const nutMesh = evaluateFeatureTree(dag, q, 7850);
    const nutPart: CadPart = {
      id: 'nut_m10',
      name: 'M10 Hex Nut (DIN 934)',
      materialId: 'steel_4140',
      dag,
      mesh: nutMesh,
      visible: true,
      position: [0, 0, 0],
      rotation: [0, 0, 0],
      scale: [1, 1, 1],
    };
    return {
      parts: [nutPart],
      selectedPartId: nutPart.id,
      joints: [
        {
          id: 'joint_nut_spin',
          name: 'Thread Axis Spin',
          type: 'revolute',
          partA: 'world',
          partB: nutPart.id,
          anchor: [0, 0, 0],
          axis: [0, 0, 1],
          motorSpeedRpm: 25,
          motorTorqueNm: 15,
          motorEnabled: true,
          currentAngleRad: 0,
        },
      ],
      feaResult: null,
    };
  }

  if (presetId === 'qa_hex_chamfer') {
    // Exact match to qa_wide_scan.rs line 1081 (polygon_prism_hex_chamfer)
    const dag = [
      {
        id: 'node_hex_chamfer',
        name: 'Hex Prism Chamfered (WAF=40mm, H=30mm)',
        type: 'polygon_prism' as const,
        params: {
          sides: 6,
          width_across_flats: 0.04,
          outer_radius: 0.04 / Math.sqrt(3),
          height: 0.03,
          chamfer_radius: 0.004,
        },
        enabled: true,
      },
    ];
    const prismMesh = evaluateFeatureTree(dag, q, 7850);
    const prismPart: CadPart = {
      id: 'polygon_prism_hex_chamfer',
      name: 'Hex Prism Chamfer (BUG-005)',
      materialId: 'steel_1045',
      dag,
      mesh: prismMesh,
      visible: true,
      position: [0, 0, 0],
      rotation: [0, 0, 0],
      scale: [1, 1, 1],
    };
    return {
      parts: [prismPart],
      selectedPartId: prismPart.id,
      joints: [],
      feaResult: null,
    };
  }

  if (presetId === 'v8_piston') {
    const dag = [
      {
        id: 'node_1',
        name: 'Piston Revolve Body',
        type: 'revolve' as const,
        params: {
          angle_deg: 360,
          segments: 64,
          profile: [
            [0.0425, 0.0],
            [0.0425, 0.038],
            [0.039, 0.038],
            [0.039, 0.041],
            [0.0425, 0.041],
            [0.0425, 0.045],
            [0.039, 0.045],
            [0.039, 0.0475],
            [0.0425, 0.0475],
            [0.0425, 0.052],
            [0.039, 0.052],
            [0.039, 0.0545],
            [0.042, 0.0545],
            [0.042, 0.065],
            [0.03, 0.065],
            [0.024, 0.061],
            [0.0, 0.061],
            [0.0, 0.052],
            [0.032, 0.052],
            [0.036, 0.04],
            [0.036, 0.0],
          ],
        },
        enabled: true,
      },
      {
        id: 'node_2',
        name: 'Piston Pin Bore Ø22mm',
        type: 'cut_hole' as const,
        params: {
          center: [-0.05, 0, 0.025],
          normal: [1, 0, 0],
          radius: 0.011,
          depth: 0.1,
        },
        enabled: true,
      },
    ];
    const pistonMesh = evaluateFeatureTree(dag, q, 2700);
    const pistonPart: CadPart = {
      id: 'piston_01',
      name: 'V8 Racing Piston (Al 6061-T6)',
      materialId: 'al_6061',
      dag,
      mesh: pistonMesh,
      visible: true,
      position: [0, 0, 0],
      rotation: [0, 0, 0],
      scale: [1, 1, 1],
    };
    return {
      parts: [pistonPart],
      selectedPartId: pistonPart.id,
      joints: [],
      feaResult: null,
    };
  }

  if (presetId === 'twist_drill') {
    const dag = [
      {
        id: 'node_1',
        name: 'Cylinder Shank Ø10×90mm',
        type: 'cylinder' as const,
        params: { radius: 0.005, height: 0.09 },
        enabled: true,
      },
      {
        id: 'node_2',
        name: 'Twin Helical Flutes (2-Start)',
        type: 'cut_helical_groove' as const,
        params: {
          helix_radius: 0.005,
          groove_radius: 0.0022,
          pitch: 0.032,
          height: 0.09,
          starts: 2,
          profile_type: 'circular',
        },
        enabled: true,
      },
    ];
    const drillMesh = evaluateFeatureTree(dag, q, 4430);
    const drillPart: CadPart = {
      id: 'drill_10mm',
      name: 'HSS Twist Drill Ø10mm',
      materialId: 'ti_6al_4v',
      dag,
      mesh: drillMesh,
      visible: true,
      position: [0, 0, 0],
      rotation: [0, 0, 0],
      scale: [1, 1, 1],
    };
    return {
      parts: [drillPart],
      selectedPartId: drillPart.id,
      joints: [
        {
          id: 'joint_spindle',
          name: 'CNC Spindle Motor',
          type: 'revolute',
          partA: 'world',
          partB: drillPart.id,
          anchor: [0, 0, 0],
          axis: [0, 1, 0],
          motorSpeedRpm: 90,
          motorTorqueNm: 30,
          motorEnabled: true,
          currentAngleRad: 0,
        },
      ],
      feaResult: null,
    };
  }

  if (presetId === 'wheel_rim') {
    // Exact match to qa_wide_scan.rs line 1214 (wheel_rim_5spoke)
    const dag = [
      {
        id: 'node_1',
        name: 'Wheel Rim (5-Spoke 18×8.0J)',
        type: 'wheel_rim' as const,
        params: {
          rim_diameter: 0.4572,
          rim_width: 0.2032,
          flange_diameter: 0.49,
          hub_diameter: 0.16,
          hub_bore_diameter: 0.066,
          bolt_circle_diameter: 0.1143,
          bolt_holes_count: 5,
          bolt_hole_diameter: 0.014,
          spoke_count: 5,
          spoke_width: 0.028,
          spoke_thickness: 0.018,
          offset: 0.035,
        },
        enabled: true,
      },
    ];
    const rimMesh = evaluateFeatureTree(dag, q, 2700);
    const rimPart: CadPart = {
      id: 'wheel_rim_18',
      name: '5-Spoke Alloy Rim 18"',
      materialId: 'steel_1045',
      dag,
      mesh: rimMesh,
      visible: true,
      position: [0, 0, 0],
      rotation: [0, 0, 0],
      scale: [1, 1, 1],
    };
    return {
      parts: [rimPart],
      selectedPartId: rimPart.id,
      joints: [
        {
          id: 'joint_axle',
          name: 'Wheel Hub Axle',
          type: 'revolute',
          partA: 'world',
          partB: rimPart.id,
          anchor: [0, 0, 0],
          axis: [0, 0, 1],
          motorSpeedRpm: 45,
          motorTorqueNm: 120,
          motorEnabled: true,
          currentAngleRad: 0,
        },
      ],
      feaResult: null,
    };
  }

  if (presetId === 'coil_spring') {
    const dag = [
      {
        id: 'node_1',
        name: 'Helical Coil Spring (R=17.5, r=2.5, P=12, 5 витков)',
        type: 'helix' as const,
        params: {
          helix_radius: 0.0175,
          wire_radius: 0.0025,
          pitch: 0.012,
          height: 0.06,
          turns: 5,
          starts: 1,
          is_right_hand: true,
        },
        enabled: true,
      },
    ];
    const springMesh = evaluateFeatureTree(dag, q, 7850);
    const yOffset = Math.max(0, -springMesh.boundingBox.min[1]);
    const springPart: CadPart = {
      id: 'coil_spring_1',
      name: 'Винтовая пружина (R=17.5, r=2.5, P=12)',
      materialId: 'steel_1045',
      dag,
      mesh: springMesh,
      visible: true,
      position: [0, yOffset, 0],
      rotation: [0, 0, 0],
      scale: [1, 1, 1],
    };
    return {
      parts: [springPart],
      selectedPartId: springPart.id,
      joints: [],
      feaResult: null,
    };
  }

  if (presetId === 'lightbulb_e27') {
    const dag = [
      {
        id: 'node_1',
        name: 'Revolve Envelope A60 (360°)',
        type: 'revolve' as const,
        params: { bulb_diameter: 0.06, total_height: 0.11, angle_deg: 360 },
        enabled: true,
      },
    ];
    const bulbMesh = createLightbulbRevolveMesh(0.06, 0.11, 2500);
    const bulbPart: CadPart = {
      id: 'bulb_e27',
      name: 'E27 A60 Lightbulb + Base',
      materialId: 'borosilicate_glass',
      dag,
      mesh: bulbMesh,
      visible: true,
      position: [0, 0, 0],
      rotation: [0, 0, 0],
      scale: [1, 1, 1],
    };
    return {
      parts: [bulbPart],
      selectedPartId: bulbPart.id,
      joints: [
        {
          id: 'joint_bulb_rot',
          name: 'Turntable Inspection',
          type: 'revolute',
          partA: 'world',
          partB: bulbPart.id,
          anchor: [0, 0, 0],
          axis: [0, 0, 1],
          motorSpeedRpm: 25,
          motorTorqueNm: 5,
          motorEnabled: true,
          currentAngleRad: 0,
        },
      ],
      feaResult: null,
    };
  }

  if (presetId === 'gear_transmission') {
    // Matches examples/gear_transmission.json: Z1=20, Z2=40, m=2mm, center distance a=60mm (0.06m)
    const pinionDag = [
      {
        id: 'node_p1',
        name: 'Pinion Spur Gear Z=20',
        type: 'spur_gear' as const,
        params: {
          teeth: 20,
          module: 2.0,
          pressure_angle_deg: 20,
          face_width: 0.015,
          bore_diameter: 0.01,
          hub_diameter: 0.02,
          hub_length: 0.005,
          keyway_width: 0.003,
          keyway_depth: 0.0015,
        },
        enabled: true,
      },
    ];
    const drivenDag = [
      {
        id: 'node_g2',
        name: 'Driven Spur Gear Z=40',
        type: 'spur_gear' as const,
        params: {
          teeth: 40,
          module: 2.0,
          pressure_angle_deg: 20,
          face_width: 0.015,
          bore_diameter: 0.014,
          hub_diameter: 0.03,
          hub_length: 0.005,
          keyway_width: 0.004,
          keyway_depth: 0.002,
        },
        enabled: true,
      },
    ];
    const baseDag = [
      {
        id: 'node_b1',
        name: 'Mounting Frame Plate',
        type: 'box' as const,
        params: { width: 0.16, height: 0.09, depth: 0.012 },
        enabled: true,
      },
    ];

    const pinionPart: CadPart = {
      id: 'gear_pinion',
      name: 'Driving Pinion (Z1=20)',
      materialId: 'steel_4140',
      dag: pinionDag,
      mesh: evaluateFeatureTree(pinionDag, q, 7850),
      visible: true,
      position: [-0.03, 0, 0],
      rotation: [0, 0, 0],
      scale: [1, 1, 1],
    };
    const drivenPart: CadPart = {
      id: 'gear_driven',
      name: 'Driven Gear (Z2=40)',
      materialId: 'brass_c360',
      dag: drivenDag,
      mesh: evaluateFeatureTree(drivenDag, q, 8500),
      visible: true,
      position: [0.03, 0, 0],
      rotation: [0, 0, Math.PI / 40], // 4.5 deg tooth valley alignment
      scale: [1, 1, 1],
    };
    const basePart: CadPart = {
      id: 'gearbox_base',
      name: 'Gearbox Backplate',
      materialId: 'alu_6061',
      dag: baseDag,
      mesh: evaluateFeatureTree(baseDag, q, 2700),
      visible: true,
      position: [0, 0, -0.016],
      rotation: [0, 0, 0],
      scale: [1, 1, 1],
    };

    return {
      parts: [pinionPart, drivenPart, basePart],
      selectedPartId: pinionPart.id,
      joints: [
        {
          id: 'joint_input_motor',
          name: 'Input Shaft Motor (ω1)',
          type: 'revolute',
          partA: 'gearbox_base',
          partB: 'gear_pinion',
          anchor: [-0.03, 0, 0],
          axis: [0, 0, 1],
          motorSpeedRpm: 45,
          motorTorqueNm: 50,
          motorEnabled: true,
          currentAngleRad: 0,
        },
        {
          id: 'joint_gear_mesh',
          name: 'Gear Mesh Ratio (i = -0.5)',
          type: 'gear',
          partA: 'gear_pinion',
          partB: 'gear_driven',
          anchor: [-0.01, 0, 0],
          axis: [0, 0, 1],
          motorSpeedRpm: 0,
          motorTorqueNm: 0,
          motorEnabled: true,
          currentAngleRad: 0,
          gearRatio: 0.5,
        },
      ],
      feaResult: null,
    };
  }

  if (presetId === 'bracket_fea') {
    const dag = [
      {
        id: 'node_1',
        name: 'Cantilever Beam (200×20×20mm)',
        type: 'box' as const,
        params: { width: 0.2, height: 0.02, depth: 0.02 },
        enabled: true,
      },
      {
        id: 'node_2',
        name: 'Lightening Bore Ø8mm',
        type: 'cut_hole' as const,
        params: {
          position: [0.0, 0, 0],
          normal: [0, 0, -1],
          radius: 0.004,
          depth: 0.02,
        },
        enabled: true,
      },
    ];
    const bracketMesh = evaluateFeatureTree(dag, q, 2700);
    const bracketPart: CadPart = {
      id: 'cantilever_bracket',
      name: 'Aerospace Cantilever Beam',
      materialId: 'alu_6061',
      dag,
      mesh: bracketMesh,
      visible: true,
      position: [0, 0, 0],
      rotation: [0, 0, 0],
      scale: [1, 1, 1],
    };

    const mat = getMaterialById('alu_6061', materials);
    const conds: FeaBoundaryCondition[] = [
      { region: 'min_x', type: 'fixed' },
      { region: 'max_x', type: 'force', forceVector: [0, -1000, 0] },
    ];
    const { result, stressMPa, displacements } = runLinearFeaSolver(
      bracketPart,
      mat,
      conds
    );
    bracketPart.mesh.feaStressMPa = stressMPa;
    bracketPart.mesh.feaDisplacements = displacements;

    return {
      parts: [bracketPart],
      selectedPartId: bracketPart.id,
      joints: [],
      feaResult: result,
      renderModeOverride: 'fea_heatmap',
    };
  }

  if (presetId === 'crank_mechanism') {
    const basePart: CadPart = {
      id: 'mechanism_base',
      name: 'Mechanism Base Bed',
      materialId: 'alu_6061',
      dag: [
        {
          id: 'node_mb',
          name: 'Bed Plate 240×30×12mm',
          type: 'box',
          params: { width: 0.24, height: 0.03, depth: 0.012 },
          enabled: true,
        },
      ],
      mesh: createBoxMesh(0.24, 0.03, 0.012, 2700),
      visible: true,
      position: [0, 0, -0.016],
      rotation: [0, 0, 0],
      scale: [1, 1, 1],
    };
    const crankPart: CadPart = {
      id: 'crank_arm',
      name: 'Crank Arm (r=30mm)',
      materialId: 'steel_4140',
      dag: [
        {
          id: 'node_ca',
          name: 'Crank Throw Bar',
          type: 'box',
          params: { width: 0.05, height: 0.016, depth: 0.01 },
          enabled: true,
        },
      ],
      mesh: createBoxMesh(0.05, 0.016, 0.01, 7850),
      visible: true,
      position: [-0.045, 0, 0],
      rotation: [0, 0, 0],
      scale: [1, 1, 1],
    };
    const rodPart: CadPart = {
      id: 'connecting_rod',
      name: 'Connecting Rod (L=95mm)',
      materialId: 'ti_6al_4v',
      dag: [
        {
          id: 'node_cr',
          name: 'Connecting Link',
          type: 'box',
          params: { width: 0.095, height: 0.012, depth: 0.008 },
          enabled: true,
        },
      ],
      mesh: createBoxMesh(0.095, 0.012, 0.008, 4430),
      visible: true,
      position: [0.0175, 0, 0.008],
      rotation: [0, 0, 0],
      scale: [1, 1, 1],
    };
    const sliderPart: CadPart = {
      id: 'linear_slider',
      name: 'Piston Slider Block',
      materialId: 'brass_c360',
      dag: [
        {
          id: 'node_ls',
          name: 'Slider Piston 32×24×20mm',
          type: 'box',
          params: { width: 0.032, height: 0.024, depth: 0.02 },
          enabled: true,
        },
      ],
      mesh: createBoxMesh(0.032, 0.024, 0.02, 8500),
      visible: true,
      position: [0.065, 0, 0],
      rotation: [0, 0, 0],
      scale: [1, 1, 1],
    };

    return {
      parts: [basePart, crankPart, rodPart, sliderPart],
      selectedPartId: crankPart.id,
      joints: [
        {
          id: 'joint_crank',
          name: 'Crankshaft Drive Motor',
          type: 'revolute',
          partA: 'mechanism_base',
          partB: 'crank_arm',
          anchor: [-0.06, 0, 0],
          axis: [0, 0, 1],
          motorSpeedRpm: 50,
          motorTorqueNm: 40,
          motorEnabled: true,
          currentAngleRad: 0,
        },
        {
          id: 'joint_slider',
          name: 'Prismatic Slider Guide',
          type: 'prismatic',
          partA: 'mechanism_base',
          partB: 'linear_slider',
          anchor: [0.065, 0, 0],
          axis: [1, 0, 0],
          motorSpeedRpm: 0,
          motorTorqueNm: 0,
          motorEnabled: false,
          currentAngleRad: 0,
        },
      ],
      feaResult: null,
    };
  }

  if (presetId === 'qa_revolve_180') {
    // Exact match to qa_wide_scan.rs line 943 (revolve_partial_180, BUG-003)
    const profile: [number, number][] = [
      [0.01, -0.02],
      [0.03, -0.02],
      [0.03, 0.02],
      [0.01, 0.02],
    ];
    const dag = [
      {
        id: 'node_rev180',
        name: 'Partial Revolve 180° (BUG-003)',
        type: 'revolve' as const,
        params: {
          profile,
          angle_deg: 180,
        },
        enabled: true,
      },
    ];
    const revMesh = createRevolveMesh(profile, 180, q, 7850);
    const revPart: CadPart = {
      id: 'revolve_partial_180',
      name: 'Partial Revolve 180° Solid',
      materialId: 'steel_1045',
      dag,
      mesh: revMesh,
      visible: true,
      position: [0, 0, 0],
      rotation: [0, 0, 0],
      scale: [1, 1, 1],
    };
    return {
      parts: [revPart],
      selectedPartId: revPart.id,
      joints: [],
      feaResult: null,
    };
  }

  if (presetId === 'qa_csg_two_holes') {
    // Exact match to qa_wide_scan.rs lines 1278 & 1309 (csg_chain_two_holes, BUG-006, Genus g=2)
    const dag = [
      {
        id: 'node_box',
        name: 'Base Block 100×100×40mm',
        type: 'box' as const,
        params: { width: 0.1, height: 0.1, depth: 0.04 },
        enabled: true,
      },
      {
        id: 'node_hole_1',
        name: 'Left Keyway Bore Ø24mm',
        type: 'cut_hole' as const,
        params: {
          position: [-0.025, 0, 0],
          normal: [0, 0, 1],
          radius: 0.012,
          depth: 0.1,
          keyway_width: 0.005,
          keyway_depth: 0.0025,
        },
        enabled: true,
      },
      {
        id: 'node_hole_2',
        name: 'Right Through-Bore Ø24mm',
        type: 'cut_hole' as const,
        params: {
          position: [0.025, 0, 0],
          normal: [0, 0, 1],
          radius: 0.012,
          depth: 0.1,
        },
        enabled: true,
      },
    ];
    const csgMesh = evaluateFeatureTree(dag, q, 7850);
    const csgPart: CadPart = {
      id: 'csg_chain_two_holes',
      name: 'CSG Dual-Bore Block (g=2)',
      materialId: 'steel_1045',
      dag,
      mesh: csgMesh,
      visible: true,
      position: [0, 0, 0],
      rotation: [0, 0, 0],
      scale: [1, 1, 1],
    };
    return {
      parts: [csgPart],
      selectedPartId: csgPart.id,
      joints: [],
      feaResult: null,
    };
  }

  if (presetId === 'gears_clash_destruction') {
    // Opposing-gears destructive clash rig: Z1=18 (m=2.2, R1=19.8mm) & Z2=22 (m=2.2, R2=24.2mm), center distance a=44mm
    const leftGearDag = [
      {
        id: 'node_gcl_1',
        name: 'Ведущая шестерня Z=18 (m=2.2)',
        type: 'spur_gear' as const,
        params: {
          teeth: 18,
          module: 2.2,
          pressure_angle_deg: 20,
          face_width: 0.016,
          bore_diameter: 0.012,
          hub_diameter: 0.024,
          hub_length: 0.006,
          keyway_width: 0.004,
          keyway_depth: 0.0018,
        },
        enabled: true,
      },
    ];
    const rightGearDag = [
      {
        id: 'node_gcr_1',
        name: 'Встречная шестерня Z=22 (m=2.2)',
        type: 'spur_gear' as const,
        params: {
          teeth: 22,
          module: 2.2,
          pressure_angle_deg: 20,
          face_width: 0.016,
          bore_diameter: 0.014,
          hub_diameter: 0.028,
          hub_length: 0.006,
          keyway_width: 0.004,
          keyway_depth: 0.0018,
        },
        enabled: true,
      },
    ];
    const benchDag = [
      {
        id: 'node_bench',
        name: 'Испытательная плита стенда 200×12×90мм',
        type: 'box' as const,
        params: { width: 0.2, height: 0.012, depth: 0.09 },
        enabled: true,
      },
    ];

    const leftGear: CadPart = {
      id: 'gear_clash_left',
      name: 'Шестерня A (Сталь 4140, Z=18)',
      materialId: 'steel_4140',
      dag: leftGearDag,
      mesh: evaluateFeatureTree(leftGearDag, q, 7850),
      visible: true,
      position: [-0.0254, 0, 0],
      rotation: [0, 0, 0],
      scale: [1, 1, 1],
    };
    const rightGear: CadPart = {
      id: 'gear_clash_right',
      name: 'Шестерня B (Латунь C360, Z=22)',
      materialId: 'brass_c360',
      dag: rightGearDag,
      mesh: evaluateFeatureTree(rightGearDag, q, 8500),
      visible: true,
      position: [0.0254, 0, 0],
      rotation: [0, 0, Math.PI / 22],
      scale: [1, 1, 1],
    };
    const benchPart: CadPart = {
      id: 'test_rig_bench',
      name: 'Плита испытательного стенда',
      materialId: 'steel_4140',
      dag: benchDag,
      mesh: evaluateFeatureTree(benchDag, q, 7850),
      visible: true,
      position: [0, -0.048, 0],
      rotation: [0, 0, 0],
      scale: [1, 1, 1],
      isFixed: true,
    };

    return {
      parts: [leftGear, rightGear, benchPart],
      selectedPartId: leftGear.id,
      joints: [
        {
          id: 'joint_drive_left',
          name: 'Привод левой шестерни (+ω₁)',
          type: 'revolute',
          partA: 'test_rig_bench',
          partB: 'gear_clash_left',
          anchor: [-0.0254, 0, 0],
          axis: [0, 0, 1],
          motorSpeedRpm: 120,
          motorTorqueNm: 185,
          motorEnabled: true,
          currentAngleRad: 0,
        },
        {
          id: 'joint_drive_right',
          name: 'Встречный привод правой (+ω₂)',
          type: 'revolute',
          partA: 'test_rig_bench',
          partB: 'gear_clash_right',
          anchor: [0.0254, 0, 0],
          axis: [0, 0, 1],
          motorSpeedRpm: 120,
          motorTorqueNm: 185,
          motorEnabled: true,
          currentAngleRad: 0,
        },
      ],
      feaResult: null,
      destructionConfigOverride: getPresetDestructionConfig('counter_clash'),
      simulationSubModeOverride: 'destruction',
    };
  }

  if (presetId === 'gear_overload_burst') {
    // High-torque overload destruction rig: Steel Z1=20 + Aluminum Z2=30, m=2.0mm, a=50mm
    const pinionDag = [
      {
        id: 'node_ov_p1',
        name: 'Ведущая шестерня Z=20 (Сталь 4140)',
        type: 'spur_gear' as const,
        params: {
          teeth: 20,
          module: 2.0,
          pressure_angle_deg: 20,
          face_width: 0.015,
          bore_diameter: 0.01,
          hub_diameter: 0.022,
          hub_length: 0.005,
          keyway_width: 0.003,
          keyway_depth: 0.0015,
        },
        enabled: true,
      },
    ];
    const drivenDag = [
      {
        id: 'node_ov_g2',
        name: 'Ведомая шестерня Z=30 (Al 6061)',
        type: 'spur_gear' as const,
        params: {
          teeth: 30,
          module: 2.0,
          pressure_angle_deg: 20,
          face_width: 0.015,
          bore_diameter: 0.014,
          hub_diameter: 0.028,
          hub_length: 0.005,
          keyway_width: 0.004,
          keyway_depth: 0.002,
        },
        enabled: true,
      },
    ];
    const benchDag = [
      {
        id: 'node_ov_bench',
        name: 'Плита нагрузочного стенда 220×12×90мм',
        type: 'box' as const,
        params: { width: 0.22, height: 0.012, depth: 0.09 },
        enabled: true,
      },
    ];

    const pinionPart: CadPart = {
      id: 'gear_overload_pinion',
      name: 'Шестерня-привод Z=20 (Сталь)',
      materialId: 'steel_4140',
      dag: pinionDag,
      mesh: evaluateFeatureTree(pinionDag, q, 7850),
      visible: true,
      position: [-0.025, 0, 0],
      rotation: [0, 0, 0],
      scale: [1, 1, 1],
    };
    const drivenPart: CadPart = {
      id: 'gear_overload_driven',
      name: 'Ведомое колесо Z=30 (Al 6061)',
      materialId: 'alu_6061',
      dag: drivenDag,
      mesh: evaluateFeatureTree(drivenDag, q, 2700),
      visible: true,
      position: [0.025, 0, 0],
      rotation: [0, 0, Math.PI / 30],
      scale: [1, 1, 1],
    };
    const benchPart: CadPart = {
      id: 'test_rig_bench',
      name: 'Плита испытательного стенда',
      materialId: 'steel_1045',
      dag: benchDag,
      mesh: evaluateFeatureTree(benchDag, q, 7850),
      visible: true,
      position: [0, -0.052, 0],
      rotation: [0, 0, 0],
      scale: [1, 1, 1],
      isFixed: true,
    };

    return {
      parts: [pinionPart, drivenPart, benchPart],
      selectedPartId: pinionPart.id,
      joints: [
        {
          id: 'joint_ov_left',
          name: 'Привод редуктора (+180 RPM)',
          type: 'revolute',
          partA: 'test_rig_bench',
          partB: 'gear_overload_pinion',
          anchor: [-0.025, 0, 0],
          axis: [0, 0, 1],
          motorSpeedRpm: 180,
          motorTorqueNm: 260,
          motorEnabled: true,
          currentAngleRad: 0,
        },
        {
          id: 'joint_ov_right',
          name: 'Нагрузочный тормоз (-120 RPM)',
          type: 'revolute',
          partA: 'test_rig_bench',
          partB: 'gear_overload_driven',
          anchor: [0.025, 0, 0],
          axis: [0, 0, 1],
          motorSpeedRpm: -120,
          motorTorqueNm: 260,
          motorEnabled: true,
          currentAngleRad: 0,
        },
      ],
      feaResult: null,
      destructionConfigOverride: getPresetDestructionConfig('torque_overload'),
      simulationSubModeOverride: 'destruction',
    };
  }

  if (presetId === 'sculpt_clay_sphere') {
    const dag = [
      {
        id: 'node_clay_sphere',
        name: 'Шар глины DynaMesh (Polysphere R=36мм)',
        type: 'sculpt_clay_sphere' as const,
        params: { radius: 0.036, subdivisions: 4 },
        enabled: true,
      },
    ];
    const clayMesh = createSculptClaySphereMesh(0.036, 4, 1800);
    const clayPart: CadPart = {
      id: 'sculpt_clay_sphere',
      name: 'Шар глины DynaMesh',
      materialId: 'steel_1045',
      dag,
      mesh: clayMesh,
      visible: true,
      position: [0, 0, 0],
      rotation: [0, 0, 0],
      scale: [1, 1, 1],
    };
    return {
      parts: [clayPart],
      selectedPartId: clayPart.id,
      joints: [],
      feaResult: null,
      clearSculptStacks: true,
    };
  }

  if (presetId === 'sculpt_bust_blank') {
    const dag = [
      {
        id: 'node_bust_blank',
        name: 'Скульптурный бюст (Z-Bust 72мм)',
        type: 'sculpt_bust_blank' as const,
        params: { scale: 0.036, subdivisions: 4 },
        enabled: true,
      },
    ];
    const bustMesh = createSculptBustBlankMesh(0.036, 4, 1800);
    const bustPart: CadPart = {
      id: 'sculpt_bust_blank',
      name: 'Скульптурный бюст Z-Bust',
      materialId: 'steel_1045',
      dag,
      mesh: bustMesh,
      visible: true,
      position: [0, 0, 0],
      rotation: [0, 0, 0],
      scale: [1, 1, 1],
    };
    return {
      parts: [bustPart],
      selectedPartId: bustPart.id,
      joints: [],
      feaResult: null,
      clearSculptStacks: true,
    };
  }

  const aiScen = AI_UNOPTIMIZED_SCENARIOS.find((s) => s.id === presetId);
  if (aiScen) {
    const clonedDag = aiScen.dag.map((n) => ({
      ...n,
      params: JSON.parse(JSON.stringify(n.params)),
    }));
    const mesh = evaluateFeatureTree(clonedDag, q, aiScen.density);
    const aiPart: CadPart = {
      id: aiScen.id,
      name: aiScen.title.split(' (')[0],
      materialId: aiScen.materialId,
      dag: clonedDag,
      mesh,
      visible: true,
      position: [0, 0, 0],
      rotation: [0, 0, 0],
      scale: [1, 1, 1],
    };
    return {
      parts: [aiPart],
      selectedPartId: aiPart.id,
      joints: [],
      feaResult: null,
    };
  }

  return null;
}
