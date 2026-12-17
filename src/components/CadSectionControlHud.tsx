import React from 'react';
import { ArrowLeftRight, RotateCcw, Scissors, X } from 'lucide-react';
import type { SectionAxis, SectionPlaneConfig } from '../types/cad';
import { SECTION_CAP_COLORS } from '../cad/section_plane';

export interface CadSectionControlHudProps {
  config: SectionPlaneConfig;
  coordMm: number;
  minMm: number;
  maxMm: number;
  hasBottomTimeline?: boolean;
  onChange: (
    next:
      | SectionPlaneConfig
      | ((prev: SectionPlaneConfig) => SectionPlaneConfig)
  ) => void;
}

const AXES: { id: SectionAxis; label: string }[] = [
  { id: 'x', label: 'X' },
  { id: 'y', label: 'Y' },
  { id: 'z', label: 'Z' },
];

export const CadSectionControlHud: React.FC<CadSectionControlHudProps> = ({
  config,
  coordMm,
  minMm,
  maxMm,
  hasBottomTimeline = false,
  onChange,
}) => {
  const isPartColorMode = config.capColorMode !== 'custom';
  const hudAccentColor = isPartColorMode ? '#38bdf8' : config.capColorHex;

  if (!config.enabled) return null;

  return (
    <div
      data-testid="section-plane-hud"
      onMouseDown={(e) => e.stopPropagation()}
      onWheel={(e) => e.stopPropagation()}
      className={`absolute left-1/2 -translate-x-1/2 z-20 max-w-[95vw] rounded-xl bg-[#121418]/92 backdrop-blur-md border border-white/[0.12] px-3 py-2 shadow-2xl flex flex-wrap items-center gap-2.5 text-xs text-zinc-200 select-none ${
        hasBottomTimeline ? 'bottom-28' : 'bottom-3'
      }`}
    >
      {/* Title */}
      <div className="flex items-center gap-1.5 text-zinc-100 font-medium shrink-0">
        <Scissors
          className="w-3.5 h-3.5 shrink-0"
          style={{ color: hudAccentColor }}
        />
        <span>Сечение</span>
      </div>

      <div className="h-4 w-px bg-white/[0.10] shrink-0" />

      {/* Axis selector */}
      <div
        role="group"
        aria-label="Ось сечения"
        className="flex items-center gap-0.5 bg-white/[0.04] p-0.5 rounded-lg border border-white/[0.08]"
      >
        {AXES.map((ax) => (
          <button
            key={ax.id}
            type="button"
            data-testid={`section-axis-${ax.id}`}
            onClick={() =>
              onChange((prev) => ({
                ...prev,
                axis: ax.id,
              }))
            }
            className={`px-2 py-0.5 rounded-md text-[11px] font-mono font-semibold cursor-pointer transition-colors ${
              config.axis === ax.id
                ? 'bg-white/[0.16] text-white'
                : 'text-zinc-400 hover:text-zinc-100 hover:bg-white/[0.05]'
            }`}
          >
            {ax.label}
          </button>
        ))}
      </div>

      {/* Position Slider + mm Readout */}
      <div className="flex items-center gap-2 min-w-[190px]">
        <input
          type="range"
          aria-label="Положение плоскости сечения"
          data-testid="section-position-slider"
          min={0}
          max={100}
          step={0.5}
          value={config.positionPct}
          onChange={(e) => {
            const val = Number(e.target.value);
            onChange((prev) => ({ ...prev, positionPct: val }));
          }}
          className="w-28 sm:w-36 h-1.5 bg-white/15 rounded cursor-pointer"
          style={{ accentColor: hudAccentColor }}
        />
        <span
          data-testid="section-coord-readout"
          title={`Диапазон по ${config.axis.toUpperCase()}: ${minMm.toFixed(1)} .. ${maxMm.toFixed(1)} мм`}
          className="font-mono text-[11px] text-zinc-300 tabular-nums whitespace-nowrap min-w-[66px] text-right"
        >
          {coordMm.toFixed(1)} мм
        </span>
      </div>

      {/* Center (50%) & Flip */}
      <div className="flex items-center gap-1 shrink-0">
        <button
          type="button"
          data-testid="section-center-btn"
          onClick={() =>
            onChange((prev) => ({
              ...prev,
              positionPct: 50,
            }))
          }
          title="Установить плоскость по центру (50%)"
          className="p-1 rounded-lg bg-white/[0.04] hover:bg-white/[0.10] border border-white/[0.08] text-zinc-300 hover:text-white cursor-pointer transition-colors"
        >
          <RotateCcw className="w-3.5 h-3.5" />
        </button>

        <button
          type="button"
          data-testid="section-flip-btn"
          aria-pressed={config.inverted}
          onClick={() =>
            onChange((prev) => ({
              ...prev,
              inverted: !prev.inverted,
            }))
          }
          title="Инвертировать отсекаемую сторону"
          className={`px-2 py-1 rounded-lg border text-[11px] font-medium flex items-center gap-1 cursor-pointer transition-colors ${
            config.inverted
              ? 'bg-[#38bdf8]/20 border-[#38bdf8]/45 text-[#7dd3fc]'
              : 'bg-white/[0.04] hover:bg-white/[0.10] border-white/[0.08] text-zinc-300'
          }`}
        >
          <ArrowLeftRight className="w-3 h-3" />
          <span>Сторона</span>
        </button>
      </div>

      <div className="h-4 w-px bg-white/[0.10] shrink-0" />

      {/* Interior Fill Color Swatches */}
      <div className="flex items-center gap-1.5 shrink-0">
        <span className="text-[11px] text-zinc-400 hidden sm:inline">
          Заполнение:
        </span>
        <div className="flex items-center gap-1">
          <button
            type="button"
            data-testid="section-cap-mode-part"
            aria-pressed={isPartColorMode}
            title="Заполнять цветом самой детали (если задан)"
            aria-label="Цвет заполнения: цвет детали"
            onClick={() =>
              onChange((prev) => ({ ...prev, capColorMode: 'part' }))
            }
            className={`px-2 py-0.5 rounded-md text-[11px] font-medium border cursor-pointer transition-colors ${
              isPartColorMode
                ? 'bg-[#38bdf8]/20 border-[#38bdf8]/45 text-[#7dd3fc]'
                : 'bg-white/[0.04] hover:bg-white/[0.10] border-white/[0.08] text-zinc-300'
            }`}
          >
            Деталь
          </button>
          {SECTION_CAP_COLORS.map((c) => {
            const active =
              !isPartColorMode &&
              config.capColorHex.toLowerCase() === c.hex.toLowerCase();
            return (
              <button
                key={c.hex}
                type="button"
                title={c.label}
                aria-label={`Цвет заполнения: ${c.label}`}
                onClick={() =>
                  onChange((prev) => ({
                    ...prev,
                    capColorMode: 'custom',
                    capColorHex: c.hex,
                  }))
                }
                className={`w-4 h-4 rounded-full cursor-pointer transition-transform ${
                  active
                    ? 'ring-2 ring-white ring-offset-1 ring-offset-[#121418] scale-110'
                    : 'opacity-80 hover:opacity-100'
                }`}
                style={{ backgroundColor: c.hex }}
              />
            );
          })}
          <input
            type="color"
            aria-label="Свой цвет заполнения сечения"
            title="Выбрать произвольный цвет заполнения"
            value={config.capColorHex}
            onChange={(e) => {
              const hex = e.target.value;
              onChange((prev) => ({
                ...prev,
                capColorMode: 'custom',
                capColorHex: hex,
              }));
            }}
            className="w-5 h-5 rounded cursor-pointer bg-transparent border border-white/[0.15] p-0"
          />
        </div>
      </div>

      {/* Close Section */}
      <button
        type="button"
        data-testid="section-close-btn"
        onClick={() =>
          onChange((prev) => ({
            ...prev,
            enabled: false,
          }))
        }
        aria-label="Выключить сечение"
        title="Выключить сечение"
        className="p-1 rounded-lg text-zinc-400 hover:text-white hover:bg-white/[0.10] cursor-pointer transition-colors"
      >
        <X className="w-3.5 h-3.5" />
      </button>
    </div>
  );
};
