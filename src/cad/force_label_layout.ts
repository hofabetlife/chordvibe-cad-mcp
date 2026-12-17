import type { ForceVectorCategory } from './force_vectors';

export type ForceLabelDisplayMode = 'auto' | 'hover' | 'all' | 'off';

export type ForceCategoryFilter = Record<ForceVectorCategory, boolean>;

export const DEFAULT_FORCE_CATEGORY_FILTER: ForceCategoryFilter = {
  applied_fea: true,
  motor_drive: true,
  contact: true,
  reaction: true,
};

export interface ForceCalloutAnchor {
  id: string;
  category: ForceVectorCategory;
  label: string;
  colorHex: number;
  magnitudeN: number;
  /** 3D point where the callout leader line attaches (arrow tip or arc outer rim). */
  worldAnchor: [number, number, number];
  /** 3D base/origin point of the vector (used for segment hover hit-testing). */
  worldOrigin: [number, number, number];
  /** Preferred 3D outward direction for initial callout offset. */
  worldOutward: [number, number, number];
  /** True for motorized drive arcs (M = ...), prioritized ahead of passive spin (ω = ...). */
  isPrimaryDrive?: boolean;
}

export interface SelectedForceCallout {
  anchor: ForceCalloutAnchor;
  duplicateCount: number;
  priority: number;
  hovered: boolean;
}

export interface SelectForceCalloutsResult {
  selected: SelectedForceCallout[];
  totalFiltered: number;
  suppressedCount: number;
}

export interface ScreenCalloutCandidate {
  id: string;
  category: ForceVectorCategory;
  label: string;
  duplicateCount: number;
  colorHex: number;
  /** Projected 2D anchor point in viewport CSS pixels. */
  ax: number;
  ay: number;
  /** Projected 2D vector origin in viewport CSS pixels. */
  ox: number;
  oy: number;
  /** Preferred 2D outward unit direction (or 0,0 if undefined). */
  dirX: number;
  dirY: number;
  /** Measured pill width and height in CSS pixels. */
  width: number;
  height: number;
  priority: number;
  hovered: boolean;
}

export interface ViewportSafeBounds {
  x: number;
  y: number;
  width: number;
  height: number;
  padTop?: number;
  padRight?: number;
  padBottom?: number;
  padLeft?: number;
}

export interface PlacedScreenCallout extends ScreenCalloutCandidate {
  /** Top-left pill box coordinates in CSS pixels. */
  boxX: number;
  boxY: number;
  /** Leader line attachment point on the pill border. */
  leaderX: number;
  leaderY: number;
  /** True when the pill is far enough from the anchor to draw a leader line. */
  showLeader: boolean;
  /** True if even ring fallback couldn't place it without overlap in a tiny viewport. */
  hiddenByOverlap: boolean;
}

export interface ProjectedForceHitTarget {
  id: string;
  ax: number;
  ay: number;
  ox: number;
  oy: number;
}

export interface LabelTextRun {
  text: string;
  subscript: boolean;
}

/**
 * Splits engineering tokens like `F_t`, `F_c`, `F_imp` into base + subscript runs
 * so Canvas 2D can render authentic subscripts without raw underscores.
 */
export function parseCalloutTextRuns(label: string): LabelTextRun[] {
  const runs: LabelTextRun[] = [];
  const regex = /\b([A-Za-zА-Яа-я])_([A-Za-zА-Яа-я0-9]{1,3})\b/g;
  let lastIdx = 0;
  let match: RegExpExecArray | null;
  while ((match = regex.exec(label)) !== null) {
    if (match.index > lastIdx) {
      runs.push({ text: label.slice(lastIdx, match.index), subscript: false });
    }
    runs.push({ text: match[1], subscript: false });
    runs.push({ text: match[2], subscript: true });
    lastIdx = match.index + match[0].length;
  }
  if (lastIdx < label.length) {
    runs.push({ text: label.slice(lastIdx), subscript: false });
  }
  return runs.length > 0 ? runs : [{ text: label, subscript: false }];
}

function categoryBasePriority(
  category: ForceVectorCategory,
  isPrimaryDrive?: boolean
): number {
  switch (category) {
    case 'applied_fea':
      return 400;
    case 'motor_drive':
      return isPrimaryDrive ? 350 : 210;
    case 'contact':
      return 290;
    case 'reaction':
      return 240;
  }
}

/**
 * Smartly selects which force vector labels should be displayed according to mode,
 * category filter, magnitude noise threshold, symmetric label deduplication, and label budget.
 */
export function selectForceCalloutCandidates(params: {
  anchors: readonly ForceCalloutAnchor[];
  mode: ForceLabelDisplayMode;
  categoryFilter: ForceCategoryFilter;
  hoveredId?: string | null;
  maxAutoLabels?: number;
}): SelectForceCalloutsResult {
  const {
    anchors,
    mode,
    categoryFilter,
    hoveredId = null,
    maxAutoLabels = 6,
  } = params;

  const filtered = anchors.filter(
    (a) => Boolean(categoryFilter[a.category]) && a.label.trim().length > 0
  );
  const totalFiltered = filtered.length;

  if (totalFiltered === 0 || mode === 'off') {
    return { selected: [], totalFiltered, suppressedCount: totalFiltered };
  }

  if (mode === 'hover') {
    const hovered = hoveredId
      ? filtered.find((a) => a.id === hoveredId)
      : undefined;
    if (!hovered) {
      return { selected: [], totalFiltered, suppressedCount: totalFiltered };
    }
    return {
      selected: [
        {
          anchor: hovered,
          duplicateCount: 1,
          priority: 1000,
          hovered: true,
        },
      ],
      totalFiltered,
      suppressedCount: Math.max(0, totalFiltered - 1),
    };
  }

  if (mode === 'all') {
    const selected: SelectedForceCallout[] = filtered
      .map((anchor) => {
        const isHov = hoveredId === anchor.id;
        return {
          anchor,
          duplicateCount: 1,
          priority:
            (isHov ? 1000 : categoryBasePriority(anchor.category, anchor.isPrimaryDrive)) +
            Math.min(40, Math.log10(Math.max(1, anchor.magnitudeN + 1)) * 10),
          hovered: isHov,
        };
      })
      .sort((a, b) => b.priority - a.priority);
    return { selected, totalFiltered, suppressedCount: 0 };
  }

  // 'auto' mode: noise suppression + symmetric deduplication + category-balanced top-N budget
  const maxMagByCat: Record<ForceVectorCategory, number> = {
    applied_fea: 0,
    motor_drive: 0,
    contact: 0,
    reaction: 0,
  };
  const countByCat: Record<ForceVectorCategory, number> = {
    applied_fea: 0,
    motor_drive: 0,
    contact: 0,
    reaction: 0,
  };
  for (const a of filtered) {
    countByCat[a.category] += 1;
    if (a.magnitudeN > maxMagByCat[a.category]) {
      maxMagByCat[a.category] = a.magnitudeN;
    }
  }

  // 1. Suppress tiny noise vectors (< 14% of category peak) for contact/reaction when busy
  const significant = filtered.filter((a) => {
    if (a.id === hoveredId) return true;
    if (totalFiltered <= 3) return true;
    if (
      (a.category === 'contact' || a.category === 'reaction') &&
      countByCat[a.category] > 1
    ) {
      const peak = maxMagByCat[a.category];
      if (peak > 1e-6 && a.magnitudeN < peak * 0.14) {
        return false;
      }
    }
    return true;
  });

  // 2. Deduplicate symmetric/identical labels within the same category (e.g. 3 identical planets)
  const groups = new Map<string, ForceCalloutAnchor[]>();
  for (const a of significant) {
    const key = `${a.category}::${a.label}`;
    const list = groups.get(key);
    if (list) {
      list.push(a);
    } else {
      groups.set(key, [a]);
    }
  }

  const deduped: SelectedForceCallout[] = [];
  for (const group of groups.values()) {
    // Prefer hovered anchor, otherwise highest magnitude, otherwise first
    let rep = group[0];
    for (const item of group) {
      if (item.id === hoveredId) {
        rep = item;
        break;
      }
      if (item.magnitudeN > rep.magnitudeN) {
        rep = item;
      }
    }
    const isHov = rep.id === hoveredId;
    deduped.push({
      anchor: rep,
      duplicateCount: group.length,
      priority:
        (isHov ? 1000 : categoryBasePriority(rep.category, rep.isPrimaryDrive)) +
        Math.min(40, Math.log10(Math.max(1, rep.magnitudeN + 1)) * 10),
      hovered: isHov,
    });
  }

  // 3. Category-balanced selection up to maxAutoLabels
  const budget = Math.max(1, maxAutoLabels);
  if (deduped.length <= budget) {
    deduped.sort((a, b) => b.priority - a.priority);
    return {
      selected: deduped,
      totalFiltered,
      suppressedCount: Math.max(0, totalFiltered - deduped.length),
    };
  }

  const chosen: SelectedForceCallout[] = [];
  const chosenIds = new Set<string>();
  const addItem = (item: SelectedForceCallout | undefined) => {
    if (!item || chosenIds.has(item.anchor.id) || chosen.length >= budget) return;
    chosen.push(item);
    chosenIds.add(item.anchor.id);
  };

  // Always keep hovered item first
  addItem(deduped.find((d) => d.hovered));

  // Bucket remaining items by category sorted by priority desc
  const byCat: Record<ForceVectorCategory, SelectedForceCallout[]> = {
    applied_fea: [],
    motor_drive: [],
    contact: [],
    reaction: [],
  };
  for (const item of deduped) {
    if (!chosenIds.has(item.anchor.id)) {
      byCat[item.anchor.category].push(item);
    }
  }
  for (const cat of Object.keys(byCat) as ForceVectorCategory[]) {
    byCat[cat].sort((a, b) => b.priority - a.priority);
  }

  // Round-robin across categories in engineering priority order so every active type is shown
  const order: ForceVectorCategory[] = [
    'applied_fea',
    'motor_drive',
    'contact',
    'reaction',
  ];
  let round = 0;
  while (chosen.length < budget) {
    let addedInRound = false;
    for (const cat of order) {
      const candidate = byCat[cat][round];
      if (candidate) {
        addItem(candidate);
        addedInRound = true;
        if (chosen.length >= budget) break;
      }
    }
    if (!addedInRound) break;
    round += 1;
  }

  chosen.sort((a, b) => b.priority - a.priority);
  return {
    selected: chosen,
    totalFiltered,
    suppressedCount: Math.max(0, totalFiltered - chosen.length),
  };
}

function rectsOverlapWithGap(
  ax: number,
  ay: number,
  aw: number,
  ah: number,
  bx: number,
  by: number,
  bw: number,
  bh: number,
  gap: number
): boolean {
  return (
    ax < bx + bw + gap &&
    ax + aw + gap > bx &&
    ay < by + bh + gap &&
    ay + ah + gap > by
  );
}

function clamp(v: number, min: number, max: number): number {
  if (max < min) return (min + max) * 0.5;
  return Math.max(min, Math.min(max, v));
}

function computeLeaderPoint(
  ax: number,
  ay: number,
  boxX: number,
  boxY: number,
  boxW: number,
  boxH: number
): { lx: number; ly: number; dist: number } {
  const cx = boxX + boxW * 0.5;
  const cy = boxY + boxH * 0.5;
  // Nearest point on pill perimeter to anchor
  const lx = clamp(ax, boxX, boxX + boxW);
  const ly = clamp(ay, boxY, boxY + boxH);
  // If anchor lies strictly inside the pill box, connect to center
  if (ax >= boxX && ax <= boxX + boxW && ay >= boxY && ay <= boxY + boxH) {
    return { lx: cx, ly: cy, dist: 0 };
  }
  return { lx, ly, dist: Math.hypot(lx - ax, ly - ay) };
}

const COAXIAL_SPREAD_ANGLES_RAD = [
  (-135 * Math.PI) / 180,
  (-45 * Math.PI) / 180,
  (135 * Math.PI) / 180,
  (45 * Math.PI) / 180,
  (-90 * Math.PI) / 180,
  (90 * Math.PI) / 180,
  Math.PI,
  0,
];

/**
 * Computes guaranteed non-overlapping 2D screen-space callout box positions with clean
 * radial perimeter placement and leader line attachment points.
 */
export function layoutScreenCallouts(
  candidates: readonly ScreenCalloutCandidate[],
  bounds: ViewportSafeBounds,
  gap = 7
): PlacedScreenCallout[] {
  if (candidates.length === 0) return [];

  const padTop = bounds.padTop ?? 54;
  const padRight = bounds.padRight ?? 14;
  const padBottom = bounds.padBottom ?? 54;
  const padLeft = bounds.padLeft ?? 14;

  const safeLeft = bounds.x + padLeft;
  const safeTop = bounds.y + padTop;
  const safeRight = Math.max(safeLeft + 40, bounds.x + bounds.width - padRight);
  const safeBottom = Math.max(safeTop + 24, bounds.y + bounds.height - padBottom);

  // Compute centroid & spread of all candidate anchors
  let sumX = 0;
  let sumY = 0;
  for (const c of candidates) {
    sumX += c.ax;
    sumY += c.ay;
  }
  const centroidX = sumX / candidates.length;
  const centroidY = sumY / candidates.length;

  let maxAnchorR = 0;
  for (const c of candidates) {
    const d = Math.hypot(c.ax - centroidX, c.ay - centroidY);
    if (d > maxAnchorR) maxAnchorR = d;
  }

  const minVpDim = Math.min(safeRight - safeLeft, safeBottom - safeTop);
  const denseCluster = candidates.length >= 3;
  const maxLeaderLen = Math.max(36, Math.min(132, minVpDim * 0.28));

  interface WorkingNode {
    cand: ScreenCalloutCandidate;
    cx: number;
    cy: number;
    idealX: number;
    idealY: number;
    hw: number;
    hh: number;
  }

  // Sort high-priority first for deterministic slot assignment
  const sorted = [...candidates].sort((a, b) => {
    if (b.priority !== a.priority) return b.priority - a.priority;
    return a.id.localeCompare(b.id);
  });

  let coaxialCounter = 0;
  const nodes: WorkingNode[] = sorted.map((cand) => {
    const hw = cand.width * 0.5;
    const hh = cand.height * 0.5;

    const rx = cand.ax - centroidX;
    const ry = cand.ay - centroidY;
    const radialDist = Math.hypot(rx, ry);

    let ux = 0;
    let uy = -1;
    if (radialDist >= 14) {
      ux = rx / radialDist;
      uy = ry / radialDist;
      const dLen = Math.hypot(cand.dirX, cand.dirY);
      if (dLen > 1e-4) {
        ux = ux * 0.78 + (cand.dirX / dLen) * 0.22;
        uy = uy * 0.78 + (cand.dirY / dLen) * 0.22;
        const nLen = Math.hypot(ux, uy) || 1;
        ux /= nLen;
        uy /= nLen;
      }
    } else {
      // Anchor sits right on the mechanism center (e.g. coaxial shafts): fan cleanly across quadrants
      const angle =
        COAXIAL_SPREAD_ANGLES_RAD[coaxialCounter % COAXIAL_SPREAD_ANGLES_RAD.length];
      coaxialCounter += 1;
      ux = Math.cos(angle);
      uy = Math.sin(angle);
    }

    // Push labels cleanly outside the mechanism cluster when 3+ labels are visible
    let pushLen: number;
    if (!denseCluster) {
      pushLen = Math.max(20, Math.min(44, Math.hypot(hw * 0.45, hh) + 14));
    } else {
      const desiredRingR = Math.max(
        radialDist + 24,
        Math.min(maxAnchorR * 0.9 + 34, minVpDim * 0.37)
      );
      const radialPush = Math.max(24, desiredRingR - radialDist);
      const pillClearance = Math.abs(ux) * hw + Math.abs(uy) * hh + 12;
      pushLen = Math.min(maxLeaderLen, Math.max(radialPush, pillClearance));
    }

    const idealX = clamp(cand.ax + ux * pushLen, safeLeft + hw, safeRight - hw);
    const idealY = clamp(cand.ay + uy * pushLen, safeTop + hh, safeBottom - hh);

    return {
      cand,
      cx: idealX,
      cy: idealY,
      idealX,
      idealY,
      hw,
      hh,
    };
  });

  // Iterative 2D AABB relaxation with Y-axis stacking preference
  const iterations = 44;
  for (let iter = 0; iter < iterations; iter++) {
    // Gentle spring toward ideal outward position
    for (const n of nodes) {
      const pull = n.cand.hovered ? 0.16 : 0.06;
      n.cx += (n.idealX - n.cx) * pull;
      n.cy += (n.idealY - n.cy) * pull;
    }

    // Pairwise separation
    let anyOverlap = false;
    for (let i = 0; i < nodes.length; i++) {
      const a = nodes[i];
      for (let j = i + 1; j < nodes.length; j++) {
        const b = nodes[j];
        const dx = b.cx - a.cx;
        const dy = b.cy - a.cy;
        const minW = a.hw + b.hw + gap;
        const minH = a.hh + b.hh + gap;
        const penX = minW - Math.abs(dx);
        const penY = minH - Math.abs(dy);
        if (penX > 0 && penY > 0) {
          anyOverlap = true;
          // Higher-priority node moves less
          const aFixed = a.cand.hovered ? 0.15 : 0.35;
          const bFixed = 1 - aFixed;
          // Prefer vertical separation for wide horizontal pills (1.35x factor)
          if (penY * 1.35 <= penX) {
            const signY = dy === 0 ? (i % 2 === 0 ? 1 : -1) : dy > 0 ? 1 : -1;
            const shift = penY + 0.5;
            a.cy -= signY * shift * aFixed;
            b.cy += signY * shift * bFixed;
          } else {
            const signX = dx === 0 ? (i % 2 === 0 ? 1 : -1) : dx > 0 ? 1 : -1;
            const shift = penX + 0.5;
            a.cx -= signX * shift * aFixed;
            b.cx += signX * shift * bFixed;
          }
        }
      }
    }

    // Clamp to viewport safe area
    for (const n of nodes) {
      n.cx = clamp(n.cx, safeLeft + n.hw, safeRight - n.hw);
      n.cy = clamp(n.cy, safeTop + n.hh, safeBottom - n.hh);
    }

    if (!anyOverlap && iter > 6) break;
  }

  // Final strict zero-overlap verification & ring-search fallback
  const accepted: { x: number; y: number; w: number; h: number }[] = [];
  const placed: PlacedScreenCallout[] = [];

  const fitsWithoutOverlap = (bx: number, by: number, bw: number, bh: number) => {
    for (const r of accepted) {
      if (rectsOverlapWithGap(bx, by, bw, bh, r.x, r.y, r.w, r.h, gap - 1)) {
        return false;
      }
    }
    return true;
  };

  for (const n of nodes) {
    let bx = n.cx - n.hw;
    let by = n.cy - n.hh;
    const bw = n.cand.width;
    const bh = n.cand.height;
    let hiddenByOverlap = false;

    if (!fitsWithoutOverlap(bx, by, bw, bh)) {
      let found = false;
      const radii = [18, 34, 52, 74, 98, 126, 158];
      const angleSteps = 16;
      outer: for (const r of radii) {
        for (let k = 0; k < angleSteps; k++) {
          const ang = (k / angleSteps) * Math.PI * 2;
          const testCx = clamp(
            n.idealX + Math.cos(ang) * r,
            safeLeft + n.hw,
            safeRight - n.hw
          );
          const testCy = clamp(
            n.idealY + Math.sin(ang) * r,
            safeTop + n.hh,
            safeBottom - n.hh
          );
          const testBx = testCx - n.hw;
          const testBy = testCy - n.hh;
          if (fitsWithoutOverlap(testBx, testBy, bw, bh)) {
            bx = testBx;
            by = testBy;
            found = true;
            break outer;
          }
        }
      }
      if (!found && !n.cand.hovered) {
        hiddenByOverlap = true;
      }
    }

    if (!hiddenByOverlap) {
      accepted.push({ x: bx, y: by, w: bw, h: bh });
    }

    const leader = computeLeaderPoint(n.cand.ax, n.cand.ay, bx, by, bw, bh);
    placed.push({
      ...n.cand,
      boxX: Math.round(bx),
      boxY: Math.round(by),
      leaderX: leader.lx,
      leaderY: leader.ly,
      showLeader: leader.dist >= 8,
      hiddenByOverlap,
    });
  }

  return placed;
}

function pointToSegmentDistSq(
  px: number,
  py: number,
  x1: number,
  y1: number,
  x2: number,
  y2: number
): number {
  const vx = x2 - x1;
  const vy = y2 - y1;
  const lenSq = vx * vx + vy * vy;
  if (lenSq < 1e-6) {
    const dx = px - x1;
    const dy = py - y1;
    return dx * dx + dy * dy;
  }
  const t = Math.max(0, Math.min(1, ((px - x1) * vx + (py - y1) * vy) / lenSq));
  const projX = x1 + t * vx;
  const projY = y1 + t * vy;
  const dx = px - projX;
  const dy = py - projY;
  return dx * dx + dy * dy;
}

/**
 * Hit-tests mouse CSS coordinates against placed callout pills first, then 2D projected
 * force arrow segments and anchor points.
 */
export function hitTestForceCallouts(
  mouseX: number,
  mouseY: number,
  placed: readonly PlacedScreenCallout[],
  targets: readonly ProjectedForceHitTarget[]
): string | null {
  // 1. Direct pill hover (top-most / hovered first)
  for (let i = placed.length - 1; i >= 0; i--) {
    const p = placed[i];
    if (p.hiddenByOverlap) continue;
    const slop = 4;
    if (
      mouseX >= p.boxX - slop &&
      mouseX <= p.boxX + p.width + slop &&
      mouseY >= p.boxY - slop &&
      mouseY <= p.boxY + p.height + slop
    ) {
      return p.id;
    }
  }

  // 2. Nearest projected 3D vector shaft/anchor within 15px
  let bestId: string | null = null;
  let bestDistSq = 15 * 15;
  for (const t of targets) {
    const dSq = pointToSegmentDistSq(mouseX, mouseY, t.ox, t.oy, t.ax, t.ay);
    if (dSq < bestDistSq) {
      bestDistSq = dSq;
      bestId = t.id;
    }
  }
  return bestId;
}

const CALLOUT_MAIN_FONT =
  '600 11px "Inter", "Segoe UI", system-ui, -apple-system, sans-serif';
const CALLOUT_SUB_FONT =
  '600 8.5px "Inter", "Segoe UI", system-ui, -apple-system, sans-serif';
const CALLOUT_BADGE_FONT =
  '700 9.5px "JetBrains Mono", "Consolas", monospace';
const CALLOUT_PILL_HEIGHT = 22;

export function measureCalloutPillSize(
  ctx: CanvasRenderingContext2D,
  label: string,
  duplicateCount: number
): { width: number; height: number; runs: LabelTextRun[] } {
  const runs = parseCalloutTextRuns(label);
  let textW = 0;
  for (const run of runs) {
    ctx.font = run.subscript ? CALLOUT_SUB_FONT : CALLOUT_MAIN_FONT;
    textW += ctx.measureText(run.text).width;
  }
  let badgeW = 0;
  if (duplicateCount > 1) {
    ctx.font = CALLOUT_BADGE_FONT;
    badgeW = Math.ceil(ctx.measureText(`×${duplicateCount}`).width) + 10;
  }
  // Left accent dot (6px) + left/right padding
  const width = Math.max(54, Math.ceil(textW + badgeW + 22));
  return { width, height: CALLOUT_PILL_HEIGHT, runs };
}

function hexToRgbTuple(colorHex: number): [number, number, number] {
  return [(colorHex >> 16) & 255, (colorHex >> 8) & 255, colorHex & 255];
}

/**
 * Draws sleek, Retina-crisp 2D callout leader lines and pills onto the overlay canvas.
 */
export function drawPlacedForceCallouts(
  ctx: CanvasRenderingContext2D,
  placed: readonly PlacedScreenCallout[],
  hoveredId: string | null,
  clipRect?: { x: number; y: number; width: number; height: number }
): void {
  if (placed.length === 0) return;

  ctx.save();
  if (clipRect) {
    ctx.beginPath();
    ctx.rect(clipRect.x, clipRect.y, clipRect.width, clipRect.height);
    ctx.clip();
  }

  const hasHover = Boolean(hoveredId);
  // Draw non-hovered items first, hovered item last so it sits crisply on top
  const drawOrder = [...placed]
    .filter((p) => !p.hiddenByOverlap)
    .sort((a, b) => Number(a.hovered) - Number(b.hovered));

  // Pass 1: Leader lines + anchor dots (drawn underneath all pills)
  for (const p of drawOrder) {
    const [r, g, b] = hexToRgbTuple(p.colorHex);
    const alpha = hasHover ? (p.hovered ? 0.96 : 0.34) : 0.78;

    if (p.showLeader) {
      // Subtle dark halo behind leader line for contrast against bright steel gears
      ctx.beginPath();
      ctx.moveTo(p.ax, p.ay);
      ctx.lineTo(p.leaderX, p.leaderY);
      ctx.strokeStyle = `rgba(9, 11, 16, ${alpha * 0.7})`;
      ctx.lineWidth = p.hovered ? 3.2 : 2.4;
      ctx.lineCap = 'round';
      ctx.stroke();

      ctx.beginPath();
      ctx.moveTo(p.ax, p.ay);
      ctx.lineTo(p.leaderX, p.leaderY);
      ctx.strokeStyle = `rgba(${r}, ${g}, ${b}, ${alpha})`;
      ctx.lineWidth = p.hovered ? 1.6 : 1.15;
      ctx.stroke();

      // Anchor point dot
      ctx.beginPath();
      ctx.arc(p.ax, p.ay, p.hovered ? 3.5 : 2.6, 0, Math.PI * 2);
      ctx.fillStyle = `rgba(${r}, ${g}, ${b}, ${Math.min(1, alpha + 0.15)})`;
      ctx.fill();
      ctx.lineWidth = 1.1;
      ctx.strokeStyle = `rgba(9, 11, 16, ${alpha * 0.85})`;
      ctx.stroke();
    }
  }

  // Pass 2: Callout pills
  for (const p of drawOrder) {
    const [r, g, b] = hexToRgbTuple(p.colorHex);
    const isDimmed = hasHover && !p.hovered;
    const pillAlpha = isDimmed ? 0.48 : 1;

    ctx.save();
    ctx.globalAlpha = pillAlpha;

    const x = p.boxX + 0.5;
    const y = p.boxY + 0.5;
    const w = p.width - 1;
    const h = p.height - 1;
    const radius = 6;

    // Subtle elevation shadow for hovered callout
    if (p.hovered) {
      ctx.shadowColor = `rgba(${r}, ${g}, ${b}, 0.35)`;
      ctx.shadowBlur = 10;
    }

    // Translucent dark pill background
    ctx.beginPath();
    ctx.roundRect(x, y, w, h, radius);
    ctx.fillStyle = p.hovered
      ? 'rgba(13, 17, 25, 0.95)'
      : 'rgba(12, 15, 22, 0.84)';
    ctx.fill();

    ctx.shadowBlur = 0;

    // Crisp colored border
    ctx.lineWidth = p.hovered ? 1.5 : 1;
    ctx.strokeStyle = p.hovered
      ? `rgba(${r}, ${g}, ${b}, 0.98)`
      : `rgba(${r}, ${g}, ${b}, 0.58)`;
    ctx.stroke();

    // Small colored category dot on the left
    const dotX = p.boxX + 8;
    const dotY = p.boxY + p.height * 0.5;
    ctx.beginPath();
    ctx.arc(dotX, dotY, 2.75, 0, Math.PI * 2);
    ctx.fillStyle = `rgb(${r}, ${g}, ${b})`;
    ctx.fill();

    // Crisp engineering text with true subscripts
    const runs = parseCalloutTextRuns(p.label);
    let cursorX = p.boxX + 14.5;
    const baseY = p.boxY + p.height * 0.5 + 0.5;
    ctx.fillStyle = '#f8fafc';
    ctx.textAlign = 'left';
    ctx.textBaseline = 'middle';

    for (const run of runs) {
      ctx.font = run.subscript ? CALLOUT_SUB_FONT : CALLOUT_MAIN_FONT;
      ctx.fillText(run.text, cursorX, run.subscript ? baseY + 2.8 : baseY);
      cursorX += ctx.measureText(run.text).width;
    }

    // Symmetric count badge (`×3`) when identical labels were deduplicated in Auto mode
    if (p.duplicateCount > 1) {
      const badgeText = `×${p.duplicateCount}`;
      ctx.font = CALLOUT_BADGE_FONT;
      const bw = Math.ceil(ctx.measureText(badgeText).width) + 6;
      const bh = 13;
      const bx = p.boxX + p.width - bw - 4;
      const by = p.boxY + (p.height - bh) * 0.5;

      ctx.beginPath();
      ctx.roundRect(bx, by, bw, bh, 3.5);
      ctx.fillStyle = `rgba(${r}, ${g}, ${b}, 0.22)`;
      ctx.fill();

      ctx.fillStyle = `rgb(${Math.min(255, r + 55)}, ${Math.min(255, g + 55)}, ${Math.min(255, b + 55)})`;
      ctx.textAlign = 'center';
      ctx.textBaseline = 'middle';
      ctx.fillText(badgeText, bx + bw * 0.5, by + bh * 0.5 + 0.5);
    }

    ctx.restore();
  }

  ctx.restore();
}
