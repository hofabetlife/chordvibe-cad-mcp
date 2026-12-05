import React from 'react';
import { CadPart } from '../types/cad';
import { formatBoundingBoxMm } from '../cad/ui_formatters';
import {
  formatDurationMsRu,
  type LiveFemSolveStatus,
} from '../cad/coupled_sim_stream';

interface CadStatusBarProps {
  parts: CadPart[];
  selectedPart?: CadPart;
  isSimulatingPhysics: boolean;
  fps: number;
  mcpToolsCount: number;
  liveSyncEnabled?: boolean;
  liveSyncConnected?: boolean;
  livePartsCount?: number;
  liveLastTool?: string;
  liveSolveStatus?: LiveFemSolveStatus | null;
}

export const CadStatusBar: React.FC<CadStatusBarProps> = ({
  parts,
  selectedPart,
  isSimulatingPhysics,
  liveSyncEnabled = true,
  livePartsCount = 0,
  liveLastTool,
  liveSolveStatus = null,
}) => {
  const totalTriangles = parts.reduce(
    (acc, p) => acc + (p.visible ? p.mesh.triangleCount : 0),
    0
  );

  const bboxText = selectedPart
    ? formatBoundingBoxMm(
        selectedPart.mesh.boundingBox.min,
        selectedPart.mesh.boundingBox.max
      )
    : null;

  return (
    <footer className="h-7 bg-[#0f1013] border-t border-white/[0.06] px-3.5 flex items-center justify-between text-[11px] text-zinc-400 select-none z-30 shrink-0">
      {/* Left: Selected part name, dimensions and clean face count */}
      <div className="flex items-center gap-2 min-w-0 truncate">
        <span className="text-zinc-200 font-medium truncate max-w-[220px]">
          {selectedPart?.name || 'Нет выбранной детали'}
        </span>
        {bboxText && (
          <>
            <span aria-hidden="true" className="text-zinc-600">·</span>
            <span className="font-mono tabular-nums text-zinc-400 hidden sm:inline">
              {bboxText}
            </span>
          </>
        )}
        {totalTriangles > 0 && (
          <>
            <span aria-hidden="true" className="text-zinc-600 hidden md:inline">·</span>
            <span className="font-mono tabular-nums text-zinc-500 hidden md:inline">
              {totalTriangles.toLocaleString('ru-RU')} треуг.
            </span>
          </>
        )}
      </div>

      {/* Right: Only meaningful active status (FEM progress, active simulation, or Live MCP) */}
      <div className="flex items-center gap-2.5 shrink-0">
        {liveSolveStatus?.active && (
          <>
            <span
              data-testid="statusbar-fem-progress"
              className="text-[#38bdf8] font-mono tabular-nums font-medium truncate max-w-[280px]"
            >
              Расчёт FEM {liveSolveStatus.progressPct}% · Кадр{' '}
              {liveSolveStatus.framesCached}
              {liveSolveStatus.frameCount > 0
                ? `/${liveSolveStatus.frameCount}`
                : ''}
              {liveSolveStatus.estimatedRemainingMs != null
                ? ` · ~${formatDurationMsRu(liveSolveStatus.estimatedRemainingMs)}`
                : ''}
            </span>
            <span aria-hidden="true" className="text-zinc-700">·</span>
          </>
        )}

        {isSimulatingPhysics && (
          <>
            <span className="text-emerald-400 font-medium">
              Кинематика активна
            </span>
            <span aria-hidden="true" className="text-zinc-700">·</span>
          </>
        )}

        <span className="text-zinc-500 truncate max-w-[240px]">
          {liveSyncEnabled
            ? livePartsCount > 0
              ? `Live MCP · ${liveLastTool || `${livePartsCount} дет.`}`
              : 'Live MCP готов'
            : 'Live MCP на паузе'}
        </span>
      </div>
    </footer>
  );
};
