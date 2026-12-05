import React from 'react';
import {
  LayoutGrid,
  MousePointer2,
  Move,
  RotateCw,
  ZoomIn,
  Keyboard,
  X,
} from 'lucide-react';

interface ShortcutsHelpModalProps {
  isOpen: boolean;
  onClose: () => void;
}

const MOUSE_CONTROLS = [
  {
    icon: RotateCw,
    title: 'ЛКМ — Вращение',
    desc: 'Вращение вокруг точки на объекте по центру кадра (или вокруг начала мировых координат (0, 0, 0), если в центре пусто). В ортогональных видах — панорамирование.',
  },
  {
    icon: Move,
    title: 'ПКМ / СКМ — Панорама',
    desc: 'Перемещение центра обзора. В каждом из 4 окон положение камеры независимо.',
  },
  {
    icon: ZoomIn,
    title: 'Колёсико — Масштаб',
    desc: 'Плавный зум в активном окне под курсором мыши.',
  },
  {
    icon: MousePointer2,
    title: 'Клик СКМ — 4 проекции',
    desc: 'Переключает раскладку «1 вид ↔ 4 вида» или разворачивает проекцию под курсором.',
  },
];

const HOTKEYS = [
  { key: '1–7', label: 'Режимы шейдеров' },
  { key: 'O', label: 'Перспектива / Орто' },
  { key: 'R / F', label: 'Центрировать камеру' },
  { key: 'P', label: 'Пуск / пауза анимации' },
  { key: 'Q', label: 'Качество сетки' },
  { key: 'F1', label: 'Открыть справку' },
];

export const ShortcutsHelpModal: React.FC<ShortcutsHelpModalProps> = ({
  isOpen,
  onClose,
}) => {
  if (!isOpen) return null;

  return (
    <div
      className="fixed inset-0 z-50 flex items-center justify-center bg-black/70 backdrop-blur-sm p-4"
      onClick={onClose}
    >
      <div
        onClick={(e) => e.stopPropagation()}
        className="bg-[#14161b] border border-white/[0.10] rounded-xl shadow-2xl max-w-xl w-full max-h-[85vh] flex flex-col overflow-hidden text-zinc-200"
      >
        {/* Header */}
        <div className="px-5 py-3.5 border-b border-white/[0.07] flex items-center justify-between">
          <div>
            <h2 className="text-sm font-semibold text-zinc-100">
              Навигация и горячие клавиши
            </h2>
            <p className="text-[11px] text-zinc-500 mt-0.5">
              MCP-CAD Studio · Управление 3D сценой и проекциями
            </p>
          </div>
          <button
            type="button"
            onClick={onClose}
            aria-label="Закрыть справку"
            className="p-1.5 rounded-lg hover:bg-white/[0.06] text-zinc-400 hover:text-white transition-colors cursor-pointer"
          >
            <X className="w-4 h-4" />
          </button>
        </div>

        {/* Content */}
        <div className="p-5 space-y-5 overflow-y-auto text-xs">
          {/* Mouse Navigation */}
          <section className="space-y-2.5">
            <h3 className="text-xs font-medium text-zinc-400 flex items-center gap-1.5">
              <LayoutGrid className="w-3.5 h-3.5 text-[#38bdf8]" />
              <span>Управление мышью</span>
            </h3>
            <div className="grid grid-cols-1 sm:grid-cols-2 gap-2.5">
              {MOUSE_CONTROLS.map((item) => {
                const Icon = item.icon;
                return (
                  <div
                    key={item.title}
                    className="bg-white/[0.025] rounded-lg p-3 space-y-1"
                  >
                    <div className="flex items-center gap-1.5 font-medium text-zinc-100">
                      <Icon className="w-3.5 h-3.5 text-[#38bdf8] shrink-0" />
                      <span>{item.title}</span>
                    </div>
                    <p className="text-[11px] text-zinc-400 leading-relaxed">
                      {item.desc}
                    </p>
                  </div>
                );
              })}
            </div>
          </section>

          {/* Hotkeys */}
          <section className="pt-4 border-t border-white/[0.06] space-y-2.5">
            <h3 className="text-xs font-medium text-zinc-400 flex items-center gap-1.5">
              <Keyboard className="w-3.5 h-3.5 text-[#38bdf8]" />
              <span>Горячие клавиши</span>
            </h3>
            <div className="grid grid-cols-2 gap-2">
              {HOTKEYS.map((hk) => (
                <div
                  key={hk.key}
                  className="px-3 py-2 rounded-lg bg-white/[0.025] flex items-center justify-between gap-2"
                >
                  <span className="text-zinc-300">{hk.label}</span>
                  <kbd className="px-1.5 py-0.5 rounded bg-white/[0.07] border border-white/[0.08] font-mono text-[11px] text-zinc-100 shrink-0">
                    {hk.key}
                  </kbd>
                </div>
              ))}
            </div>
          </section>
        </div>

        {/* Footer */}
        <div className="px-5 py-3 border-t border-white/[0.07] flex justify-end">
          <button
            type="button"
            onClick={onClose}
            className="px-4 py-1.5 bg-[#38bdf8] hover:bg-[#7dd3fc] text-[#0b0d12] font-semibold text-xs rounded-lg transition-colors cursor-pointer"
          >
            Закрыть
          </button>
        </div>
      </div>
    </div>
  );
};
