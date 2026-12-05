import React, { useState } from 'react';
import { Scissors, X } from 'lucide-react';

export interface CutHoleSubmitParams {
  position: [number, number, number];
  normal: [number, number, number];
  radius: number;
  depth: number;
  keywayWidth: number;
  keywayDepth: number;
  radiusMm: number;
}

interface CutHoleModalProps {
  isOpen: boolean;
  onClose: () => void;
  onSubmit: (params: CutHoleSubmitParams) => void;
}

export const CutHoleModal: React.FC<CutHoleModalProps> = ({
  isOpen,
  onClose,
  onSubmit,
}) => {
  const [holeRadiusMm, setHoleRadiusMm] = useState<number>(5.0);
  const [holeDepthMm, setHoleDepthMm] = useState<number>(40.0);
  const [holePosXMm, setHolePosXMm] = useState<number>(0.0);
  const [holePosYMm] = useState<number>(0.0);
  const [holeAxis, setHoleAxis] = useState<'Z' | 'Y'>('Z');
  const [holeKeywayWidthMm, setHoleKeywayWidthMm] = useState<number>(3.0);
  const [holeKeywayDepthMm, setHoleKeywayDepthMm] = useState<number>(1.5);

  if (!isOpen) return null;

  const handleSubmit = (e: React.FormEvent) => {
    e.preventDefault();
    onSubmit({
      position: [holePosXMm / 1000, holePosYMm / 1000, 0],
      normal: holeAxis === 'Z' ? [0, 0, -1] : [0, -1, 0],
      radius: Math.max(0.5, holeRadiusMm) / 1000,
      depth: Math.max(1.0, holeDepthMm) / 1000,
      keywayWidth: Math.max(0, holeKeywayWidthMm) / 1000,
      keywayDepth: Math.max(0, holeKeywayDepthMm) / 1000,
      radiusMm: holeRadiusMm,
    });
  };

  return (
    <div className="fixed inset-0 z-50 bg-black/70 backdrop-blur-sm flex items-center justify-center p-4">
      <div className="bg-[#14161b] border border-white/[0.10] rounded-xl w-full max-w-md shadow-2xl overflow-hidden">
        <div className="flex items-center justify-between px-4 py-3 border-b border-white/[0.07]">
          <div className="flex items-center gap-2 text-sm font-medium text-zinc-100">
            <Scissors className="w-4 h-4 text-[#38bdf8]" />
            <span>Отверстие и шпоночный паз (DIN 6885)</span>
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
            <div>
              <label className="text-[11px] font-sans text-zinc-400 block mb-1">
                Радиус отверстия (мм)
              </label>
              <input
                type="number"
                step={0.5}
                value={holeRadiusMm}
                onChange={(e) => setHoleRadiusMm(Number(e.target.value))}
                className="w-full bg-[#0f1013] border border-white/[0.09] focus:border-[#38bdf8] focus:outline-none rounded-lg px-2.5 py-1.5 text-zinc-100"
              />
            </div>
            <div>
              <label className="text-[11px] font-sans text-zinc-400 block mb-1">
                Глубина сверления (мм)
              </label>
              <input
                type="number"
                step={1}
                value={holeDepthMm}
                onChange={(e) => setHoleDepthMm(Number(e.target.value))}
                className="w-full bg-[#0f1013] border border-white/[0.09] focus:border-[#38bdf8] focus:outline-none rounded-lg px-2.5 py-1.5 text-zinc-100"
              />
            </div>
            <div>
              <label className="text-[11px] font-sans text-zinc-400 block mb-1">
                Смещение X (мм)
              </label>
              <input
                type="number"
                step={1}
                value={holePosXMm}
                onChange={(e) => setHolePosXMm(Number(e.target.value))}
                className="w-full bg-[#0f1013] border border-white/[0.09] focus:border-[#38bdf8] focus:outline-none rounded-lg px-2.5 py-1.5 text-zinc-100"
              />
            </div>
            <div>
              <label className="text-[11px] font-sans text-zinc-400 block mb-1">
                Ось сверления
              </label>
              <select
                value={holeAxis}
                onChange={(e) => setHoleAxis(e.target.value as 'Z' | 'Y')}
                className="w-full bg-[#0f1013] border border-white/[0.09] focus:border-[#38bdf8] focus:outline-none rounded-lg px-2.5 py-1.5 font-sans text-zinc-100"
              >
                <option value="Z">Ось Z (спереди назад)</option>
                <option value="Y">Ось Y (сверху вниз)</option>
              </select>
            </div>
            <div>
              <label className="text-[11px] font-sans text-zinc-400 block mb-1">
                Ширина паза (мм)
              </label>
              <input
                type="number"
                step={0.5}
                value={holeKeywayWidthMm}
                onChange={(e) => setHoleKeywayWidthMm(Number(e.target.value))}
                className="w-full bg-[#0f1013] border border-white/[0.09] focus:border-[#38bdf8] focus:outline-none rounded-lg px-2.5 py-1.5 text-zinc-100"
              />
            </div>
            <div>
              <label className="text-[11px] font-sans text-zinc-400 block mb-1">
                Глубина паза (мм)
              </label>
              <input
                type="number"
                step={0.5}
                value={holeKeywayDepthMm}
                onChange={(e) => setHoleKeywayDepthMm(Number(e.target.value))}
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
              Вырезать
            </button>
          </div>
        </form>
      </div>
    </div>
  );
};
