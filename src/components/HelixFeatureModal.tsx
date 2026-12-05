import React, { useState } from 'react';
import { Sparkles, X } from 'lucide-react';

export interface HelixFeatureSubmitParams {
  helixRadius: number;
  grooveRadius: number;
  pitch: number;
  height: number;
  starts: number;
  profileType: 'metric_60' | 'circular';
  pitchMm: number;
}

interface HelixFeatureModalProps {
  isOpen: boolean;
  onClose: () => void;
  onSubmit: (params: HelixFeatureSubmitParams) => void;
}

export const HelixFeatureModal: React.FC<HelixFeatureModalProps> = ({
  isOpen,
  onClose,
  onSubmit,
}) => {
  const [helixProfileType, setHelixProfileType] = useState<
    'metric_60' | 'circular'
  >('metric_60');
  const [helixRadiusMm, setHelixRadiusMm] = useState<number>(5.0);
  const [helixGrooveRadiusMm, setHelixGrooveRadiusMm] = useState<number>(0.8);
  const [helixPitchMm, setHelixPitchMm] = useState<number>(1.5);
  const [helixHeightMm] = useState<number>(12.0);
  const [helixStarts, setHelixStarts] = useState<number>(1);

  if (!isOpen) return null;

  const handleSubmit = (e: React.FormEvent) => {
    e.preventDefault();
    onSubmit({
      helixRadius: Math.max(1, helixRadiusMm) / 1000,
      grooveRadius: Math.max(0.2, helixGrooveRadiusMm) / 1000,
      pitch: Math.max(0.5, helixPitchMm) / 1000,
      height: Math.max(2, helixHeightMm) / 1000,
      starts: Math.max(1, Math.round(helixStarts)),
      profileType: helixProfileType,
      pitchMm: helixPitchMm,
    });
  };

  return (
    <div className="fixed inset-0 z-50 bg-black/70 backdrop-blur-sm flex items-center justify-center p-4">
      <div className="bg-[#14161b] border border-white/[0.10] rounded-xl w-full max-w-md shadow-2xl overflow-hidden">
        <div className="flex items-center justify-between px-4 py-3 border-b border-white/[0.07]">
          <div className="flex items-center gap-2 text-sm font-medium text-zinc-100">
            <Sparkles className="w-4 h-4 text-[#38bdf8]" />
            <span>Винтовая канавка / резьба ISO</span>
          </div>
          <button
            type="button"
            onClick={onClose}
            aria-label="Закрыть окно"
            className="p-1 rounded-md text-zinc-400 hover:text-white hover:bg-white/[0.06] cursor-pointer transition-colors"
          >
            <X className="w-4 h-4" />
          </button>
        </div>

        <form onSubmit={handleSubmit} className="p-4 space-y-4 text-xs">
          <div className="grid grid-cols-2 gap-3 font-mono">
            <div className="col-span-2">
              <label className="text-[11px] font-sans text-zinc-400 block mb-1">
                Профиль канавки
              </label>
              <select
                value={helixProfileType}
                onChange={(e) =>
                  setHelixProfileType(
                    e.target.value as 'metric_60' | 'circular'
                  )
                }
                className="w-full bg-[#0f1013] border border-white/[0.09] focus:border-[#38bdf8] focus:outline-none rounded-lg px-2.5 py-1.5 font-sans text-zinc-100"
              >
                <option value="metric_60">
                  Метрическая резьба ISO 68-1 (60°)
                </option>
                <option value="circular">
                  Круглая спиральная канавка (сверло / фреза)
                </option>
              </select>
            </div>
            <div>
              <label className="text-[11px] font-sans text-zinc-400 block mb-1">
                Радиус спирали (мм)
              </label>
              <input
                type="number"
                step={0.5}
                value={helixRadiusMm}
                onChange={(e) => setHelixRadiusMm(Number(e.target.value))}
                className="w-full bg-[#0f1013] border border-white/[0.09] focus:border-[#38bdf8] focus:outline-none rounded-lg px-2.5 py-1.5 text-zinc-100"
              />
            </div>
            <div>
              <label className="text-[11px] font-sans text-zinc-400 block mb-1">
                Глубина канавки (мм)
              </label>
              <input
                type="number"
                step={0.1}
                value={helixGrooveRadiusMm}
                onChange={(e) => setHelixGrooveRadiusMm(Number(e.target.value))}
                className="w-full bg-[#0f1013] border border-white/[0.09] focus:border-[#38bdf8] focus:outline-none rounded-lg px-2.5 py-1.5 text-zinc-100"
              />
            </div>
            <div>
              <label className="text-[11px] font-sans text-zinc-400 block mb-1">
                Шаг спирали P (мм)
              </label>
              <input
                type="number"
                step={0.25}
                value={helixPitchMm}
                onChange={(e) => setHelixPitchMm(Number(e.target.value))}
                className="w-full bg-[#0f1013] border border-white/[0.09] focus:border-[#38bdf8] focus:outline-none rounded-lg px-2.5 py-1.5 text-zinc-100"
              />
            </div>
            <div>
              <label className="text-[11px] font-sans text-zinc-400 block mb-1">
                Число заходов
              </label>
              <input
                type="number"
                min={1}
                max={6}
                value={helixStarts}
                onChange={(e) => setHelixStarts(Number(e.target.value))}
                className="w-full bg-[#0f1013] border border-white/[0.09] focus:border-[#38bdf8] focus:outline-none rounded-lg px-2.5 py-1.5 text-zinc-100"
              />
            </div>
          </div>

          <div className="flex justify-end gap-2 pt-3 border-t border-white/[0.07]">
            <button
              type="button"
              onClick={onClose}
              className="px-3.5 py-1.5 rounded-lg bg-white/[0.05] hover:bg-white/[0.09] text-zinc-300 cursor-pointer transition-colors"
            >
              Отмена
            </button>
            <button
              type="submit"
              className="px-4 py-1.5 rounded-lg bg-[#38bdf8] hover:bg-[#7dd3fc] text-[#0b0d12] font-semibold cursor-pointer transition-colors"
            >
              Нарезать
            </button>
          </div>
        </form>
      </div>
    </div>
  );
};
