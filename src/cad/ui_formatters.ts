export interface DagParamMeta {
  label: string;
  unit?: string;
  /** Factor multiplying internal DAG value to produce UI display value (1000 for m -> mm). */
  scaleToDisplay?: number;
  /** Numeric input step in display units. */
  step?: number;
}

export interface DagParamDisplaySpec {
  label: string;
  unit?: string;
  scaleToDisplay: number;
  step: number;
}

const DAG_PARAM_LABELS: Record<string, DagParamMeta> = {
  width: { label: 'Ширина', unit: 'мм', scaleToDisplay: 1000, step: 1 },
  height: { label: 'Высота', unit: 'мм', scaleToDisplay: 1000, step: 1 },
  depth: { label: 'Глубина', unit: 'мм', scaleToDisplay: 1000, step: 1 },
  length: { label: 'Длина', unit: 'мм', scaleToDisplay: 1000, step: 1 },
  thickness: { label: 'Толщина', unit: 'мм', scaleToDisplay: 1000, step: 0.5 },
  radius: { label: 'Радиус', unit: 'мм', scaleToDisplay: 1000, step: 0.5 },
  diameter: { label: 'Диаметр', unit: 'мм', scaleToDisplay: 1000, step: 1 },
  outer_radius: { label: 'Внеш. радиус', unit: 'мм', scaleToDisplay: 1000, step: 0.5 },
  outerRadius: { label: 'Внеш. радиус', unit: 'мм', scaleToDisplay: 1000, step: 0.5 },
  inner_radius: { label: 'Внутр. радиус', unit: 'мм', scaleToDisplay: 1000, step: 0.5 },
  innerRadius: { label: 'Внутр. радиус', unit: 'мм', scaleToDisplay: 1000, step: 0.5 },
  radius_bottom: { label: 'Нижн. радиус', unit: 'мм', scaleToDisplay: 1000, step: 0.5 },
  radius_top: { label: 'Верхн. радиус', unit: 'мм', scaleToDisplay: 1000, step: 0.5 },
  bottom_radius: { label: 'Нижн. радиус', unit: 'мм', scaleToDisplay: 1000, step: 0.5 },
  top_radius: { label: 'Верхн. радиус', unit: 'мм', scaleToDisplay: 1000, step: 0.5 },
  chamfer_radius: { label: 'Фаска', unit: 'мм', scaleToDisplay: 1000, step: 0.2 },
  chamferRadius: { label: 'Фаска', unit: 'мм', scaleToDisplay: 1000, step: 0.2 },
  chamfer: { label: 'Фаска', unit: 'мм', scaleToDisplay: 1000, step: 0.2 },
  width_across_flats: { label: 'Размер под ключ', unit: 'мм', scaleToDisplay: 1000, step: 0.5 },
  sides: { label: 'Граней', scaleToDisplay: 1, step: 1 },
  segments: { label: 'Сегментов', scaleToDisplay: 1, step: 1 },
  angle_deg: { label: 'Угол вращения', unit: '°', scaleToDisplay: 1, step: 5 },
  rotation_deg: { label: 'Поворот', unit: '°', scaleToDisplay: 1, step: 5 },
  rotate_deg: { label: 'Поворот', unit: '°', scaleToDisplay: 1, step: 5 },
  rotation: { label: 'Поворот', unit: '°', scaleToDisplay: 1, step: 5 },
  profile: { label: 'Профиль сечения' },
  center: { label: 'Центр', unit: 'мм', scaleToDisplay: 1000, step: 1 },
  position: { label: 'Позиция', unit: 'мм', scaleToDisplay: 1000, step: 1 },
  translation: { label: 'Смещение', unit: 'мм', scaleToDisplay: 1000, step: 1 },
  translate: { label: 'Смещение', unit: 'мм', scaleToDisplay: 1000, step: 1 },
  normal: { label: 'Нормаль', scaleToDisplay: 1, step: 0.1 },
  direction: { label: 'Направление', scaleToDisplay: 1, step: 0.1 },
  scale: { label: 'Масштаб', scaleToDisplay: 1, step: 0.1 },
  teeth: { label: 'Число зубьев', scaleToDisplay: 1, step: 1 },
  module: { label: 'Модуль', unit: 'мм', scaleToDisplay: 1, step: 0.25 },
  pressure_angle_deg: { label: 'Угол зацепления', unit: '°', scaleToDisplay: 1, step: 1 },
  face_width: { label: 'Ширина венца', unit: 'мм', scaleToDisplay: 1000, step: 1 },
  bore_diameter: { label: 'Отверстие вала', unit: 'мм', scaleToDisplay: 1000, step: 0.5 },
  hub_diameter: { label: 'Диаметр ступицы', unit: 'мм', scaleToDisplay: 1000, step: 1 },
  hub_length: { label: 'Длина ступицы', unit: 'мм', scaleToDisplay: 1000, step: 1 },
  keyway_width: { label: 'Ширина шпонки', unit: 'мм', scaleToDisplay: 1000, step: 0.5 },
  keyway_depth: { label: 'Глубина шпонки', unit: 'мм', scaleToDisplay: 1000, step: 0.2 },
  helix_radius: { label: 'Радиус спирали', unit: 'мм', scaleToDisplay: 1000, step: 0.5 },
  coil_radius: { label: 'Радиус витка', unit: 'мм', scaleToDisplay: 1000, step: 0.5 },
  mean_radius: { label: 'Средний радиус', unit: 'мм', scaleToDisplay: 1000, step: 0.5 },
  mean_diameter: { label: 'Средний диаметр', unit: 'мм', scaleToDisplay: 1000, step: 1 },
  coil_diameter: { label: 'Диаметр пружины', unit: 'мм', scaleToDisplay: 1000, step: 1 },
  wire_radius: { label: 'Радиус проволоки', unit: 'мм', scaleToDisplay: 1000, step: 0.2 },
  wire_diameter: { label: 'Диаметр проволоки', unit: 'мм', scaleToDisplay: 1000, step: 0.5 },
  tube_radius: { label: 'Радиус сечения', unit: 'мм', scaleToDisplay: 1000, step: 0.2 },
  tube_diameter: { label: 'Диаметр сечения', unit: 'мм', scaleToDisplay: 1000, step: 0.5 },
  groove_radius: { label: 'Глубина канавки', unit: 'мм', scaleToDisplay: 1000, step: 0.2 },
  pitch: { label: 'Шаг', unit: 'мм', scaleToDisplay: 1000, step: 0.25 },
  free_length: { label: 'Свободная длина', unit: 'мм', scaleToDisplay: 1000, step: 1 },
  start_z: { label: 'Начало Z', unit: 'мм', scaleToDisplay: 1000, step: 1 },
  turns: { label: 'Витков', scaleToDisplay: 1, step: 1 },
  active_coils: { label: 'Рабочих витков', scaleToDisplay: 1, step: 1 },
  starts: { label: 'Заходов', scaleToDisplay: 1, step: 1 },
  is_right_hand: { label: 'Правая навивка' },
  profile_type: { label: 'Тип профиля' },
  rim_diameter: { label: 'Диаметр обода', unit: 'мм', scaleToDisplay: 1000, step: 1 },
  rim_width: { label: 'Ширина обода', unit: 'мм', scaleToDisplay: 1000, step: 1 },
  flange_diameter: { label: 'Диаметр фланца', unit: 'мм', scaleToDisplay: 1000, step: 1 },
  hub_bore_diameter: { label: 'ЦО ступицы', unit: 'мм', scaleToDisplay: 1000, step: 0.5 },
  bolt_circle_diameter: { label: 'Разболтовка PCD', unit: 'мм', scaleToDisplay: 1000, step: 1 },
  pcd_diameter: { label: 'Разболтовка PCD', unit: 'мм', scaleToDisplay: 1000, step: 1 },
  bolt_holes_count: { label: 'Отверстий креп.', scaleToDisplay: 1, step: 1 },
  bolt_pattern: { label: 'Отверстий креп.', scaleToDisplay: 1, step: 1 },
  bolt_hole_diameter: { label: 'Диаметр болта', unit: 'мм', scaleToDisplay: 1000, step: 0.5 },
  spoke_count: { label: 'Спиц', scaleToDisplay: 1, step: 1 },
  spokes_count: { label: 'Спиц', scaleToDisplay: 1, step: 1 },
  spokes: { label: 'Спиц', scaleToDisplay: 1, step: 1 },
  spoke_width: { label: 'Ширина спицы', unit: 'мм', scaleToDisplay: 1000, step: 1 },
  spoke_thickness: { label: 'Толщина спицы', unit: 'мм', scaleToDisplay: 1000, step: 1 },
  offset: { label: 'Вылет ET', unit: 'мм', scaleToDisplay: 1000, step: 1 },
  offset_et: { label: 'Вылет ET', unit: 'мм', scaleToDisplay: 1000, step: 1 },
  bulb_diameter: { label: 'Диаметр колбы', unit: 'мм', scaleToDisplay: 1000, step: 1 },
  total_height: { label: 'Общая высота', unit: 'мм', scaleToDisplay: 1000, step: 1 },
  mesh: { label: 'Буфер сетки' },
  tool_mesh: { label: 'Сетка инструмента' },
};

const INTEGER_KEY_PATTERN = /(teeth|sides|starts|spokes|count|segments|turns|coils|pattern)/i;

/**
 * Converts a snake_case internal DAG parameter key into a clean, human-readable label.
 */
export function formatDagParamLabel(key: string): string {
  const known = DAG_PARAM_LABELS[key];
  if (known) {
    return known.label;
  }
  const cleaned = key.replace(/_/g, ' ').trim();
  if (!cleaned) return key;
  return cleaned.charAt(0).toUpperCase() + cleaned.slice(1);
}

/**
 * Returns display unit, meter-to-millimeter scale factor, and step for a DAG parameter.
 */
export function getDagParamDisplaySpec(key: string): DagParamDisplaySpec {
  const known = DAG_PARAM_LABELS[key];
  if (known) {
    return {
      label: known.label,
      unit: known.unit,
      scaleToDisplay: known.scaleToDisplay ?? 1,
      step: known.step ?? (INTEGER_KEY_PATTERN.test(key) ? 1 : 0.5),
    };
  }
  if (key.endsWith('_deg')) {
    return {
      label: formatDagParamLabel(key),
      unit: '°',
      scaleToDisplay: 1,
      step: 5,
    };
  }
  return {
    label: formatDagParamLabel(key),
    unit: undefined,
    scaleToDisplay: 1,
    step: INTEGER_KEY_PATTERN.test(key) ? 1 : 0.5,
  };
}

/**
 * Converts an internal DAG numeric value (typically SI meters) to UI display units (e.g. mm).
 */
export function dagRawToDisplayValue(key: string, rawValue: number): number {
  if (!Number.isFinite(rawValue)) return rawValue;
  const { scaleToDisplay } = getDagParamDisplaySpec(key);
  if (scaleToDisplay === 1) {
    return Number(rawValue.toFixed(6));
  }
  return Number((rawValue * scaleToDisplay).toFixed(4));
}

/**
 * Converts a user-entered UI display value (e.g. mm) back to internal DAG storage units (SI meters).
 */
export function dagDisplayToRawValue(key: string, displayValue: number): number {
  if (!Number.isFinite(displayValue)) return displayValue;
  const { scaleToDisplay } = getDagParamDisplaySpec(key);
  if (scaleToDisplay === 1) {
    return displayValue;
  }
  return Number((displayValue / scaleToDisplay).toFixed(7));
}

/**
 * Returns a clean pluralized Russian noun for a given count (e.g. "21 точка", "4 точки", "5 точек").
 */
export function pluralizeRu(
  count: number,
  one: string,
  few: string,
  many: string
): string {
  const abs = Math.abs(Math.trunc(count));
  const mod100 = abs % 100;
  const mod10 = abs % 10;
  if (mod100 >= 11 && mod100 <= 19) return many;
  if (mod10 === 1) return one;
  if (mod10 >= 2 && mod10 <= 4) return few;
  return many;
}

/**
 * Formats complex readonly DAG parameter values (such as 2D revolve profiles,
 * booleans, or profile type enums) into concise human-readable summaries instead
 * of raw truncated JSON arrays like `[[0.0425,0],[0.0...`.
 */
export function formatDagReadonlyValue(key: string, rawValue: unknown, fallbackDisplay: string): string {
  if (typeof rawValue === 'boolean') {
    return rawValue ? 'Да' : 'Нет';
  }
  if (key === 'profile_type') {
    if (rawValue === 'metric_60') return 'Метрическая 60° (ISO)';
    if (rawValue === 'circular') return 'Круглая канавка';
  }
  if (Array.isArray(rawValue)) {
    const isPointList =
      rawValue.length > 0 &&
      rawValue.every(
        (pt) =>
          Array.isArray(pt) &&
          (pt.length === 2 || pt.length === 3) &&
          pt.every((n) => typeof n === 'number')
      );
    if (isPointList) {
      return `${rawValue.length} ${pluralizeRu(rawValue.length, 'точка', 'точки', 'точек')}`;
    }
    return `${rawValue.length} ${pluralizeRu(rawValue.length, 'элемент', 'элемента', 'элементов')}`;
  }
  return fallbackDisplay;
}

/**
 * Formats bounding-box dimensions in millimeters cleanly (`85.0 × 85.0 × 65.0 мм`).
 */
export function formatBoundingBoxMm(
  min: [number, number, number],
  max: [number, number, number]
): string {
  const dx = Math.abs(max[0] - min[0]) * 1000;
  const dy = Math.abs(max[1] - min[1]) * 1000;
  const dz = Math.abs(max[2] - min[2]) * 1000;
  return `${dx.toFixed(1)} × ${dy.toFixed(1)} × ${dz.toFixed(1)} мм`;
}

/**
 * Formats mass cleanly in grams or kilograms.
 */
export function formatMassMetric(massKg: number): string {
  if (!Number.isFinite(massKg) || massKg <= 0) return '0 г';
  if (massKg >= 1) {
    return `${massKg.toFixed(2)} кг`;
  }
  return `${(massKg * 1000).toFixed(1)} г`;
}
