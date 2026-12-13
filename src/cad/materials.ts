import type { MaterialSpec } from '../types/cad.ts';

/**
 * PBR display palette and standard material defaults keyed by canonical IDs
 * (authoritative physical validation lives in Rust `mcp-cad-core`).
 */
export const MATERIALS_LIBRARY: MaterialSpec[] = [
  {
    id: 'steel_1045',
    name: 'AISI 1045 Carbon Steel',
    category: 'Metal',
    density: 7850,
    youngsModulus: 205e9,
    poissonsRatio: 0.29,
    yieldStrength: 350e6,
    ultimateStrengthPa: 585e6,
    hardeningModulusPa: 1.8e9,
    fractureStrain: 0.16,
    fractureEnergyJM2: 28_000,
    frictionCoeff: 0.25,
    failureMode: 'ductile',
    colorHex: '#8b9bb4',
    roughness: 0.32,
    metalness: 0.85,
  },
  {
    id: 'steel_structural_aisi1020',
    name: 'AISI 1020 Structural Steel',
    category: 'Metal',
    density: 7850,
    youngsModulus: 205e9,
    poissonsRatio: 0.29,
    yieldStrength: 250e6,
    ultimateStrengthPa: 420e6,
    hardeningModulusPa: 1.2e9,
    fractureStrain: 0.22,
    fractureEnergyJM2: 28_000,
    frictionCoeff: 0.25,
    failureMode: 'ductile',
    colorHex: '#7c8ea8',
    roughness: 0.36,
    metalness: 0.82,
  },
  {
    id: 'steel_4140',
    name: 'AISI 4140 Alloy Steel',
    category: 'Metal',
    density: 7850,
    youngsModulus: 210e9,
    poissonsRatio: 0.3,
    yieldStrength: 655e6,
    ultimateStrengthPa: 1020e6,
    hardeningModulusPa: 2.6e9,
    fractureStrain: 0.14,
    fractureEnergyJM2: 35_000,
    frictionCoeff: 0.22,
    failureMode: 'ductile',
    colorHex: '#6c7a89',
    roughness: 0.28,
    metalness: 0.9,
  },
  {
    id: 'alu_6061',
    name: 'Aluminum 6061-T6 (Aerospace)',
    category: 'Metal',
    density: 2700,
    youngsModulus: 68.9e9,
    poissonsRatio: 0.33,
    yieldStrength: 276e6,
    ultimateStrengthPa: 310e6,
    hardeningModulusPa: 0.45e9,
    fractureStrain: 0.12,
    fractureEnergyJM2: 11_000,
    frictionCoeff: 0.3,
    failureMode: 'ductile',
    colorHex: '#c4cdd6',
    roughness: 0.24,
    metalness: 0.82,
  },
  {
    id: 'ti_6al_4v',
    name: 'Titanium Grade 5 (Ti-6Al-4V)',
    category: 'Metal',
    density: 4430,
    youngsModulus: 114e9,
    poissonsRatio: 0.34,
    yieldStrength: 880e6,
    ultimateStrengthPa: 950e6,
    hardeningModulusPa: 0.9e9,
    fractureStrain: 0.1,
    fractureEnergyJM2: 44_000,
    frictionCoeff: 0.32,
    failureMode: 'ductile',
    colorHex: '#9aa0a6',
    roughness: 0.28,
    metalness: 0.88,
  },
  {
    id: 'brass_c360',
    name: 'Free-Cutting Brass C360',
    category: 'Metal',
    density: 8500,
    youngsModulus: 100e9,
    poissonsRatio: 0.34,
    yieldStrength: 310e6,
    ultimateStrengthPa: 400e6,
    hardeningModulusPa: 0.85e9,
    fractureStrain: 0.15,
    fractureEnergyJM2: 14_000,
    frictionCoeff: 0.2,
    failureMode: 'ductile',
    colorHex: '#d4af37',
    roughness: 0.28,
    metalness: 0.85,
  },
  {
    id: 'pla_3d',
    name: 'PLA Filament (3D Print)',
    category: 'Polymer',
    density: 1240,
    youngsModulus: 3.5e9,
    poissonsRatio: 0.36,
    yieldStrength: 60e6,
    ultimateStrengthPa: 65e6,
    hardeningModulusPa: 0.18e9,
    fractureStrain: 0.04,
    fractureEnergyJM2: 3_000,
    frictionCoeff: 0.35,
    failureMode: 'brittle',
    colorHex: '#38bdf8',
    roughness: 0.55,
    metalness: 0.05,
  },
  {
    id: 'petg_3d',
    name: 'PETG Filament (3D Print)',
    category: 'Polymer',
    density: 1270,
    youngsModulus: 2.1e9,
    poissonsRatio: 0.38,
    yieldStrength: 50e6,
    ultimateStrengthPa: 55e6,
    hardeningModulusPa: 0.12e9,
    fractureStrain: 0.18,
    fractureEnergyJM2: 7_200,
    frictionCoeff: 0.32,
    failureMode: 'ductile',
    colorHex: '#f97316',
    roughness: 0.5,
    metalness: 0.1,
  },
  {
    id: 'nylon_pa12',
    name: 'Engineering Nylon PA12',
    category: 'Polymer',
    density: 1010,
    youngsModulus: 1.8e9,
    poissonsRatio: 0.4,
    yieldStrength: 45e6,
    ultimateStrengthPa: 55e6,
    hardeningModulusPa: 0.15e9,
    fractureStrain: 0.25,
    fractureEnergyJM2: 9_500,
    frictionCoeff: 0.2,
    failureMode: 'ductile',
    colorHex: '#e2e8f0',
    roughness: 0.6,
    metalness: 0.05,
  },
  {
    id: 'borosilicate_glass',
    name: 'Borosilicate Glass E27',
    category: 'Ceramic',
    density: 2500,
    youngsModulus: 64e9,
    poissonsRatio: 0.2,
    yieldStrength: 120e6,
    ultimateStrengthPa: 120e6,
    hardeningModulusPa: 0,
    fractureStrain: 0.002,
    fractureEnergyJM2: 8.5,
    frictionCoeff: 0.18,
    failureMode: 'brittle',
    colorHex: '#dbeafe',
    roughness: 0.12,
    metalness: 0.15,
  },
];

export const DEFAULT_MATERIALS = MATERIALS_LIBRARY;

const MATERIAL_ALIAS_MAP: Record<string, string> = {
  steel_structural_aisi1020: 'steel_structural_aisi1020',
  steel_1020: 'steel_structural_aisi1020',
  aisi_1020: 'steel_structural_aisi1020',
  aisi1020: 'steel_structural_aisi1020',
  steel: 'steel_structural_aisi1020',
  structural_steel: 'steel_structural_aisi1020',
  steel_structural: 'steel_structural_aisi1020',

  steel_carbon_aisi1045: 'steel_1045',
  steel_1045: 'steel_1045',
  aisi_1045: 'steel_1045',
  aisi1045: 'steel_1045',
  '1045': 'steel_1045',
  carbon_steel_1045: 'steel_1045',
  steel_carbon_1045: 'steel_1045',

  steel_high_strength_4140: 'steel_4140',
  steel_4140: 'steel_4140',
  aisi_4140: 'steel_4140',
  aisi4140: 'steel_4140',
  '4140': 'steel_4140',
  alloy_steel_4140: 'steel_4140',

  aluminum_6061_t6: 'alu_6061',
  alu_6061: 'alu_6061',
  alu_6061_t6: 'alu_6061',
  al6061_t6: 'alu_6061',
  al_6061_t6: 'alu_6061',
  al6061: 'alu_6061',
  al_6061: 'alu_6061',
  aluminum_6061: 'alu_6061',
  aluminum: 'alu_6061',
  aluminium_6061_t6: 'alu_6061',
  aluminium_6061: 'alu_6061',
  aluminium: 'alu_6061',

  titanium_grade5_ti6al4v: 'ti_6al_4v',
  ti_6al_4v: 'ti_6al_4v',
  ti6al4v: 'ti_6al_4v',
  titanium_ti6al4v: 'ti_6al_4v',
  titanium_grade5: 'ti_6al_4v',
  titanium_grade_5: 'ti_6al_4v',
  ti_grade5: 'ti_6al_4v',
  titanium: 'ti_6al_4v',

  brass_c360: 'brass_c360',
  brass_c36000: 'brass_c360',
  c360: 'brass_c360',
  c36000: 'brass_c360',
  brass: 'brass_c360',

  pla_filament_3dprint: 'pla_3d',
  pla_3d: 'pla_3d',
  pla_plastic: 'pla_3d',
  pla_filament: 'pla_3d',
  pla: 'pla_3d',

  petg_filament_3dprint: 'petg_3d',
  petg_3d: 'petg_3d',
  petg_plastic: 'petg_3d',
  petg_filament: 'petg_3d',
  petg: 'petg_3d',

  nylon_pa12: 'nylon_pa12',
  nylon_pa6: 'nylon_pa12',
  nylon: 'nylon_pa12',
  pa12: 'nylon_pa12',
  pa6: 'nylon_pa12',
  polyamide_12: 'nylon_pa12',

  borosilicate_glass: 'borosilicate_glass',
  borosilicate: 'borosilicate_glass',
  glass_borosilicate: 'borosilicate_glass',
  pyrex: 'borosilicate_glass',
  glass: 'borosilicate_glass',
};

export interface MaterialVisualProps {
  colorHex: string;
  roughness: number;
  metalness: number;
}

export function resolveMaterialAlias(id: string): string {
  const normalized = String(id || '')
    .trim()
    .toLowerCase()
    .replace(/[-\s]+/g, '_');
  return MATERIAL_ALIAS_MAP[normalized] || id;
}

export function getMaterialById(
  id: string,
  customList: MaterialSpec[] = MATERIALS_LIBRARY
): MaterialSpec {
  const resolved = resolveMaterialAlias(id);
  return (
    customList.find((m) => m.id === id || m.id === resolved) ||
    MATERIALS_LIBRARY.find((m) => m.id === id || m.id === resolved) ||
    MATERIALS_LIBRARY[0]
  );
}

export function resolveMaterialVisual(
  id: string,
  customList: MaterialSpec[] = MATERIALS_LIBRARY
): MaterialVisualProps {
  const mat = getMaterialById(id, customList);
  return {
    colorHex: mat.colorHex,
    roughness: mat.roughness,
    metalness: mat.metalness,
  };
}

/**
 * Merges live material definitions returned by `GET /api/state` into the UI materials palette,
 * preserving PBR display styling (`colorHex`, `roughness`, `metalness`) for built-in materials.
 */
export function mergeRustMaterials(
  rustMaterials: Array<Record<string, unknown>>,
  existing: MaterialSpec[] = MATERIALS_LIBRARY
): MaterialSpec[] {
  const merged = [...existing];
  for (const raw of rustMaterials) {
    const rawName = String(raw.name ?? raw.id ?? '').trim();
    if (!rawName) continue;
    const aliasId = resolveMaterialAlias(rawName);
    const idx = merged.findIndex(
      (m) =>
        m.id === rawName ||
        m.id === aliasId ||
        m.name.toLowerCase() === rawName.toLowerCase()
    );
    const base = idx >= 0 ? merged[idx] : undefined;
    const youngsModulus =
      typeof raw.young_modulus_pa === 'number'
        ? raw.young_modulus_pa
        : typeof raw.youngs_modulus_pa === 'number'
          ? raw.youngs_modulus_pa
          : typeof raw.young_modulus_gpa === 'number'
            ? raw.young_modulus_gpa * 1e9
            : typeof raw.youngs_modulus_gpa === 'number'
              ? raw.youngs_modulus_gpa * 1e9
              : base?.youngsModulus ?? 205e9;
    const yieldStrength =
      typeof raw.yield_strength_pa === 'number'
        ? raw.yield_strength_pa
        : typeof raw.yield_strength_mpa === 'number'
          ? raw.yield_strength_mpa * 1e6
          : base?.yieldStrength ?? 350e6;
    const failureMode =
      String(raw.failure_mode ?? base?.failureMode ?? 'ductile')
        .trim()
        .toLowerCase() === 'brittle'
        ? 'brittle'
        : 'ductile';
    const nextSpec: MaterialSpec = {
      id: base?.id ?? rawName.toLowerCase().replace(/[^a-z0-9_-]+/g, '_'),
      name: base?.name ?? rawName,
      category: base?.category ?? 'Custom',
      density:
        typeof raw.density_kg_m3 === 'number'
          ? raw.density_kg_m3
          : typeof raw.density === 'number'
            ? raw.density
            : base?.density ?? 7850,
      youngsModulus,
      poissonsRatio:
        typeof raw.poisson_ratio === 'number'
          ? raw.poisson_ratio
          : typeof raw.poissons_ratio === 'number'
            ? raw.poissons_ratio
            : base?.poissonsRatio ?? 0.29,
      yieldStrength,
      ultimateStrengthPa:
        typeof raw.ultimate_strength_pa === 'number'
          ? raw.ultimate_strength_pa
          : base?.ultimateStrengthPa ?? yieldStrength * 1.25,
      hardeningModulusPa:
        typeof raw.hardening_modulus_pa === 'number'
          ? raw.hardening_modulus_pa
          : base?.hardeningModulusPa ?? youngsModulus * 0.01,
      fractureStrain:
        typeof raw.fracture_strain === 'number'
          ? raw.fracture_strain
          : base?.fractureStrain ?? (failureMode === 'brittle' ? 0.002 : 0.15),
      fractureEnergyJM2:
        typeof raw.fracture_energy_j_m2 === 'number'
          ? raw.fracture_energy_j_m2
          : base?.fractureEnergyJM2 ?? (failureMode === 'brittle' ? 50 : 15_000),
      frictionCoeff:
        typeof raw.friction_coeff === 'number'
          ? raw.friction_coeff
          : base?.frictionCoeff ?? 0.25,
      failureMode,
      colorHex:
        typeof raw.color_hex === 'string'
          ? raw.color_hex
          : base?.colorHex ?? '#7a8a9e',
      roughness:
        typeof raw.roughness === 'number'
          ? raw.roughness
          : base?.roughness ?? 0.32,
      metalness:
        typeof raw.metalness === 'number'
          ? raw.metalness
          : base?.metalness ?? 0.8,
    };
    if (idx >= 0) {
      merged[idx] = nextSpec;
    } else {
      merged.push(nextSpec);
    }
  }
  return merged;
}
