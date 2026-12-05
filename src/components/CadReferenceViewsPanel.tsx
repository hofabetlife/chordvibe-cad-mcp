import React, { useRef, useState } from 'react';
import {
  Camera,
  Check,
  Download,
  Eye,
  Image as ImageIcon,
  Layers,
  Trash2,
  Upload,
  X,
} from 'lucide-react';
import {
  assignDroppedImagesToReferenceState,
  countLoadedReferenceImages,
  getReferenceSlotLabelRu,
  readImageFilesToIncomingReferences,
  REFERENCE_VIEW_SLOTS,
  ReferenceUploadMode,
  ReferenceViewsState,
  ReferenceViewSlot,
  selectReferenceForCapture,
} from '../cad/reference_views';

export interface CadReferenceViewsPanelProps {
  referenceState: ReferenceViewsState;
  onChangeReferenceState: React.Dispatch<React.SetStateAction<ReferenceViewsState>>;
  activeViewportView?: string;
  onRequestCaptureView?: (cameraPreset?: ReferenceViewSlot) => void;
  lastCapturedFrame?: {
    dataUrl: string;
    requestedSlot: ReferenceViewSlot;
    matchedSlot: ReferenceViewSlot | 'single' | null;
    width: number;
    height: number;
  } | null;
  compact?: boolean;
}

export const CadReferenceViewsPanel: React.FC<CadReferenceViewsPanelProps> = ({
  referenceState,
  onChangeReferenceState,
  activeViewportView = 'perspective',
  onRequestCaptureView,
  lastCapturedFrame,
  compact = false,
}) => {
  const mainFileInputRef = useRef<HTMLInputElement | null>(null);
  const slotInputRefs = useRef<Partial<Record<ReferenceViewSlot, HTMLInputElement | null>>>({});
  const [isDraggingGlobal, setIsDraggingGlobal] = useState(false);
  const [dragTargetSlot, setDragTargetSlot] = useState<ReferenceViewSlot | 'single' | null>(null);

  const loadedCount = countLoadedReferenceImages(referenceState);
  const activeMatch = selectReferenceForCapture(referenceState, {
    activeViewportView,
  });

  const handleFilesSelected = async (
    fileList: FileList | File[] | null,
    targetSlot: ReferenceViewSlot | 'single' | 'auto' = 'auto'
  ) => {
    if (!fileList || fileList.length === 0) return;
    const incoming = await readImageFilesToIncomingReferences(fileList);
    if (incoming.length === 0) return;

    onChangeReferenceState((prev) =>
      assignDroppedImagesToReferenceState(prev, incoming, {
        targetSlot,
        activeViewportView,
      })
    );
  };

  const handleSetMode = (mode: ReferenceUploadMode) => {
    onChangeReferenceState((prev) => {
      if (prev.mode === mode) return prev;
      // When switching from single to multi, if views is empty and single exists, copy single into 'front' (or detected slot)
      if (mode === 'multi' && prev.single && Object.keys(prev.views).length === 0) {
        return {
          ...prev,
          mode: 'multi',
          views: {
            front: {
              ...prev.single,
              slot: 'front',
            },
          },
        };
      }
      // When switching from multi to single, if single is null and views has an entry, copy primary entry to single
      if (mode === 'single' && !prev.single) {
        const firstEntry =
          prev.views.front ??
          prev.views.right ??
          prev.views.left ??
          prev.views.top ??
          prev.views.back ??
          prev.views.isometric ??
          null;
        if (firstEntry) {
          return {
            ...prev,
            mode: 'single',
            single: {
              ...firstEntry,
              slot: 'single',
            },
          };
        }
      }
      return {
        ...prev,
        mode,
      };
    });
  };

  const handleRemoveSlot = (slot: ReferenceViewSlot | 'single') => {
    onChangeReferenceState((prev) => {
      if (slot === 'single') {
        return {
          ...prev,
          single: null,
        };
      }
      const nextViews = { ...prev.views };
      delete nextViews[slot];
      return {
        ...prev,
        views: nextViews,
      };
    });
  };

  const handleMoveSlot = (fromSlot: ReferenceViewSlot | 'single', toSlot: ReferenceViewSlot) => {
    onChangeReferenceState((prev) => {
      const sourceEntry =
        fromSlot === 'single' ? prev.single : prev.views[fromSlot];
      if (!sourceEntry) return prev;

      const nextViews = { ...prev.views };
      if (fromSlot !== 'single') {
        delete nextViews[fromSlot];
      }
      nextViews[toSlot] = {
        ...sourceEntry,
        slot: toSlot,
      };

      return {
        ...prev,
        mode: 'multi',
        views: nextViews,
      };
    });
  };

  const handleClearAll = () => {
    onChangeReferenceState((prev) => ({
      ...prev,
      single: null,
      views: {},
    }));
  };

  return (
    <div
      className="flex flex-col gap-2.5 text-xs text-zinc-200 select-none"
      data-testid="reference-views-panel"
    >
      {/* Header & Mode Switch */}
      <div className="flex items-center justify-between gap-2">
        <div className="flex items-center gap-1.5">
          <ImageIcon className="w-3.5 h-3.5 text-[#38bdf8] shrink-0" />
          <span className="font-semibold text-zinc-100">
            Референсы (слева от CAD)
          </span>
          {loadedCount > 0 && (
            <span className="px-1.5 py-0.5 rounded bg-[#38bdf8]/15 border border-[#38bdf8]/40 text-[#7dd3fc] text-[10px] font-mono">
              {loadedCount}
            </span>
          )}
        </div>
        {loadedCount > 0 && (
          <button
            type="button"
            onClick={handleClearAll}
            title="Удалить все загруженные референсы"
            className="flex items-center gap-1 px-1.5 py-0.5 rounded text-[11px] text-zinc-400 hover:text-rose-300 hover:bg-rose-500/10 transition-colors cursor-pointer"
          >
            <Trash2 className="w-3 h-3" />
            <span>Очистить</span>
          </button>
        )}
      </div>

      {/* Mode Switch: Single Image vs Multi-View */}
      <div
        className="grid grid-cols-2 gap-1 p-1 rounded-lg bg-[#161920] border border-white/[0.07]"
        role="group"
        aria-label="Режим загрузки референсов"
      >
        <button
          type="button"
          onClick={() => handleSetMode('single')}
          aria-pressed={referenceState.mode === 'single'}
          className={`flex items-center justify-center gap-1.5 px-2 py-1.5 rounded-md text-xs font-medium transition-colors cursor-pointer ${
            referenceState.mode === 'single'
              ? 'bg-[#38bdf8]/20 text-[#7dd3fc] border border-[#38bdf8]/40'
              : 'text-zinc-400 hover:text-zinc-200 hover:bg-white/[0.04]'
          }`}
        >
          <ImageIcon className="w-3.5 h-3.5 shrink-0" />
          <span>Одна картинка</span>
        </button>
        <button
          type="button"
          onClick={() => handleSetMode('multi')}
          aria-pressed={referenceState.mode === 'multi'}
          className={`flex items-center justify-center gap-1.5 px-2 py-1.5 rounded-md text-xs font-medium transition-colors cursor-pointer ${
            referenceState.mode === 'multi'
              ? 'bg-[#38bdf8]/20 text-[#7dd3fc] border border-[#38bdf8]/40'
              : 'text-zinc-400 hover:text-zinc-200 hover:bg-white/[0.04]'
          }`}
        >
          <Layers className="w-3.5 h-3.5 shrink-0" />
          <span>Несколько видов</span>
        </button>
      </div>

      {/* Universal Drag & Drop Zone + File Input */}
      <div
        onDragOver={(e) => {
          e.preventDefault();
          e.stopPropagation();
          setIsDraggingGlobal(true);
        }}
        onDragLeave={(e) => {
          e.preventDefault();
          e.stopPropagation();
          setIsDraggingGlobal(false);
        }}
        onDrop={async (e) => {
          e.preventDefault();
          e.stopPropagation();
          setIsDraggingGlobal(false);
          if (e.dataTransfer?.files?.length) {
            await handleFilesSelected(
              e.dataTransfer.files,
              referenceState.mode === 'single' && e.dataTransfer.files.length === 1
                ? 'single'
                : 'auto'
            );
          }
        }}
        onClick={() => mainFileInputRef.current?.click()}
        className={`relative flex flex-col items-center justify-center gap-1.5 p-3 rounded-lg border border-dashed transition-colors cursor-pointer text-center ${
          isDraggingGlobal
            ? 'border-[#38bdf8] bg-[#38bdf8]/15 text-[#7dd3fc]'
            : 'border-white/[0.15] hover:border-[#38bdf8]/50 bg-[#181b22]/80 hover:bg-[#1e222b]'
        }`}
      >
        <input
          ref={mainFileInputRef}
          type="file"
          accept="image/*"
          multiple
          aria-label="Загрузить фото референса"
          data-testid="reference-file-input"
          className="sr-only"
          onChange={async (e) => {
            await handleFilesSelected(
              e.target.files,
              referenceState.mode === 'single' &&
                e.target.files &&
                e.target.files.length === 1
                ? 'single'
                : 'auto'
            );
            e.target.value = '';
          }}
        />
        <div className="flex items-center gap-1.5 text-zinc-200 font-medium">
          <Upload className="w-3.5 h-3.5 text-[#38bdf8]" />
          <span>
            {referenceState.mode === 'single'
              ? 'Перетащите фото сюда или выберите файл'
              : 'Перетащите 1 или несколько видов объекта'}
          </span>
        </div>
        <span className="text-[11px] text-zinc-400 leading-tight">
          Можно перетянуть фото прямо в 3D-окно программы (имена «сбоку», «side», «спереди», «top» распознаются автоматически)
        </span>
      </div>

      {/* Single Mode Card */}
      {referenceState.mode === 'single' && (
        <div
          onDragOver={(e) => {
            e.preventDefault();
            e.stopPropagation();
            setDragTargetSlot('single');
          }}
          onDragLeave={(e) => {
            e.preventDefault();
            e.stopPropagation();
            setDragTargetSlot(null);
          }}
          onDrop={async (e) => {
            e.preventDefault();
            e.stopPropagation();
            setDragTargetSlot(null);
            if (e.dataTransfer?.files?.length) {
              await handleFilesSelected(e.dataTransfer.files, 'single');
            }
          }}
          className={`p-2.5 rounded-lg border transition-colors ${
            dragTargetSlot === 'single'
              ? 'border-[#38bdf8] bg-[#38bdf8]/10'
              : 'border-white/[0.08] bg-[#161920]'
          }`}
        >
          {referenceState.single ? (
            <div className="flex flex-col gap-2">
              <div className="flex items-center gap-2.5">
                <img
                  src={referenceState.single.dataUrl}
                  alt={referenceState.single.name}
                  className="w-16 h-16 object-contain rounded bg-[#0e1015] border border-white/[0.08] shrink-0"
                />
                <div className="flex flex-col min-w-0 flex-1 gap-1">
                  <div className="font-medium text-zinc-100 truncate">
                    {referenceState.single.name}
                  </div>
                  <div className="text-[11px] text-zinc-400 font-mono">
                    {referenceState.single.width}×{referenceState.single.height} px · Универсальный
                  </div>
                  <div className="flex items-center gap-1.5 mt-0.5">
                    <select
                      aria-label="Перенести референс в конкретный вид"
                      defaultValue=""
                      onChange={(e) => {
                        const val = e.target.value as ReferenceViewSlot;
                        if (val) {
                          handleMoveSlot('single', val);
                        }
                      }}
                      className="bg-[#222731] text-zinc-200 text-[11px] px-2 py-1 rounded border border-white/[0.08] focus:outline-none focus:border-[#38bdf8]"
                    >
                      <option value="">Назначить как вид...</option>
                      {REFERENCE_VIEW_SLOTS.map((s) => (
                        <option key={s.slot} value={s.slot}>
                          Вид: {s.shortRu}
                        </option>
                      ))}
                    </select>
                    <button
                      type="button"
                      onClick={() => handleRemoveSlot('single')}
                      aria-label="Удалить универсальный референс"
                      className="p-1 rounded bg-rose-500/10 hover:bg-rose-500/20 text-rose-300 border border-rose-500/25 transition-colors cursor-pointer"
                    >
                      <Trash2 className="w-3.5 h-3.5" />
                    </button>
                  </div>
                </div>
              </div>
            </div>
          ) : (
            <div className="text-[11px] text-zinc-400 text-center py-1.5">
              Универсальный референс не загружен. Загрузите 1 картинку — она будет приклеиваться слева к любому кадру CAD.
            </div>
          )}
        </div>
      )}

      {/* Multi-View Mode Grid */}
      {referenceState.mode === 'multi' && (
        <div
          className={`grid ${compact ? 'grid-cols-2' : 'grid-cols-2'} gap-1.5`}
          data-testid="reference-multi-grid"
        >
          {REFERENCE_VIEW_SLOTS.map((slotMeta) => {
            const entry = referenceState.views[slotMeta.slot];
            const isTargeted = dragTargetSlot === slotMeta.slot;

            return (
              <div
                key={slotMeta.slot}
                data-testid={`reference-slot-${slotMeta.slot}`}
                onDragOver={(e) => {
                  e.preventDefault();
                  e.stopPropagation();
                  setDragTargetSlot(slotMeta.slot);
                }}
                onDragLeave={(e) => {
                  e.preventDefault();
                  e.stopPropagation();
                  setDragTargetSlot(null);
                }}
                onDrop={async (e) => {
                  e.preventDefault();
                  e.stopPropagation();
                  setDragTargetSlot(null);
                  if (e.dataTransfer?.files?.length) {
                    await handleFilesSelected(e.dataTransfer.files, slotMeta.slot);
                  }
                }}
                className={`flex flex-col justify-between p-2 rounded-lg border transition-colors ${
                  isTargeted
                    ? 'border-[#38bdf8] bg-[#38bdf8]/15'
                    : entry
                    ? 'border-[#38bdf8]/35 bg-[#161920]'
                    : 'border-white/[0.07] bg-[#14171d]/80 hover:border-white/[0.15]'
                }`}
              >
                <input
                  ref={(el) => {
                    slotInputRefs.current[slotMeta.slot] = el;
                  }}
                  type="file"
                  accept="image/*"
                  aria-label={`Загрузить референс: ${slotMeta.shortRu}`}
                  data-testid={`reference-input-${slotMeta.slot}`}
                  className="sr-only"
                  onChange={async (e) => {
                    await handleFilesSelected(e.target.files, slotMeta.slot);
                    e.target.value = '';
                  }}
                />

                <div className="flex items-center justify-between gap-1 mb-1">
                  <span className="font-semibold text-[11px] text-zinc-200 truncate">
                    {slotMeta.shortRu}
                  </span>
                  {entry ? (
                    <button
                      type="button"
                      onClick={() => handleRemoveSlot(slotMeta.slot)}
                      aria-label={`Удалить референс ${slotMeta.shortRu}`}
                      className="p-0.5 rounded text-zinc-400 hover:text-rose-300 hover:bg-rose-500/15 transition-colors cursor-pointer"
                    >
                      <X className="w-3 h-3" />
                    </button>
                  ) : (
                    <span className="text-[10px] text-zinc-500">Пусто</span>
                  )}
                </div>

                {entry ? (
                  <div className="flex flex-col gap-1.5">
                    <div
                      onClick={() => slotInputRefs.current[slotMeta.slot]?.click()}
                      title="Нажмите или перетащите фото для замены этого вида"
                      className="relative group h-16 w-full rounded bg-[#0c0e12] border border-white/[0.06] overflow-hidden flex items-center justify-center cursor-pointer"
                    >
                      <img
                        src={entry.dataUrl}
                        alt={slotMeta.labelRu}
                        className="max-h-full max-w-full object-contain"
                      />
                    </div>
                    <div className="flex items-center justify-between gap-1 text-[10px] text-zinc-400">
                      <span className="truncate">{entry.name}</span>
                      <span className="font-mono shrink-0">
                        {entry.width}×{entry.height}
                      </span>
                    </div>
                    {onRequestCaptureView && (
                      <button
                        type="button"
                        onClick={() => onRequestCaptureView(slotMeta.slot)}
                        aria-label={`Запросить кадр CAD для вида ${slotMeta.shortRu}`}
                        className="flex items-center justify-center gap-1 w-full py-1 px-1.5 rounded bg-[#38bdf8]/15 hover:bg-[#38bdf8]/25 text-[#7dd3fc] border border-[#38bdf8]/30 text-[10px] font-medium transition-colors cursor-pointer"
                      >
                        <Camera className="w-3 h-3 shrink-0" />
                        <span>Кадр: {slotMeta.shortRu}</span>
                      </button>
                    )}
                  </div>
                ) : (
                  <button
                    type="button"
                    onClick={() => slotInputRefs.current[slotMeta.slot]?.click()}
                    className="h-16 w-full rounded border border-dashed border-white/[0.1] hover:border-[#38bdf8]/40 bg-white/[0.02] hover:bg-white/[0.04] flex flex-col items-center justify-center gap-1 text-zinc-400 hover:text-zinc-200 transition-colors cursor-pointer"
                  >
                    <Upload className="w-3.5 h-3.5 text-zinc-400" />
                    <span className="text-[10px]">+ {slotMeta.shortRu}</span>
                  </button>
                )}
              </div>
            );
          })}
        </div>
      )}

      {/* Stitching & Viewport Display Toggles */}
      <div className="flex flex-col gap-1.5 p-2 rounded-lg bg-[#161920] border border-white/[0.07]">
        <label className="flex items-center justify-between gap-2 cursor-pointer">
          <span className="text-[11px] text-zinc-200">
            Приклеивать вид слева при запросе кадра CAD
          </span>
          <input
            type="checkbox"
            checked={referenceState.enabled}
            onChange={(e) =>
              onChangeReferenceState((prev) => ({
                ...prev,
                enabled: e.target.checked,
              }))
            }
            className="accent-[#38bdf8] w-3.5 h-3.5 cursor-pointer"
          />
        </label>

        <label className="flex items-center justify-between gap-2 cursor-pointer">
          <span className="text-[11px] text-zinc-300">
            Показывать референс слева в 3D-окне
          </span>
          <input
            type="checkbox"
            checked={referenceState.showOverlayInViewport}
            onChange={(e) =>
              onChangeReferenceState((prev) => ({
                ...prev,
                showOverlayInViewport: e.target.checked,
              }))
            }
            className="accent-[#38bdf8] w-3.5 h-3.5 cursor-pointer"
          />
        </label>

        <div className="text-[11px] text-zinc-400 pt-1 border-t border-white/[0.06] flex items-center justify-between">
          <span>Активный ракурс вьюпорта:</span>
          <span className="text-zinc-200 font-medium">
            {activeMatch
              ? `Приложится: ${getReferenceSlotLabelRu(activeMatch.matchedSlot)}`
              : 'Референс для ракурса не задан'}
          </span>
        </div>
      </div>

      {/* Quick CAD Frame Capture By View Buttons */}
      {onRequestCaptureView && (
        <div className="flex flex-col gap-1.5 p-2 rounded-lg bg-[#161920] border border-white/[0.07]">
          <div className="text-[11px] font-medium text-zinc-300">
            Запросить кадр из CAD системы (тест склейки):
          </div>
          <div className="grid grid-cols-3 gap-1">
            <button
              type="button"
              onClick={() => onRequestCaptureView('front')}
              className="flex items-center justify-center gap-1 px-2 py-1.5 rounded bg-white/[0.04] hover:bg-white/[0.09] border border-white/[0.08] text-zinc-200 text-[11px] font-medium transition-colors cursor-pointer"
            >
              <Camera className="w-3 h-3 text-[#38bdf8]" />
              <span>Спереди</span>
            </button>
            <button
              type="button"
              onClick={() => onRequestCaptureView('right')}
              className="flex items-center justify-center gap-1 px-2 py-1.5 rounded bg-[#38bdf8]/15 hover:bg-[#38bdf8]/25 border border-[#38bdf8]/35 text-[#7dd3fc] text-[11px] font-medium transition-colors cursor-pointer"
            >
              <Camera className="w-3 h-3" />
              <span>Сбоку</span>
            </button>
            <button
              type="button"
              onClick={() => onRequestCaptureView('top')}
              className="flex items-center justify-center gap-1 px-2 py-1.5 rounded bg-white/[0.04] hover:bg-white/[0.09] border border-white/[0.08] text-zinc-200 text-[11px] font-medium transition-colors cursor-pointer"
            >
              <Camera className="w-3 h-3 text-[#38bdf8]" />
              <span>Сверху</span>
            </button>
          </div>
        </div>
      )}

      {/* Last Captured CAD Frame Preview */}
      {lastCapturedFrame && (
        <div
          className="flex flex-col gap-1.5 p-2 rounded-lg bg-[#12151b] border border-[#38bdf8]/35"
          data-testid="captured-cad-frame-preview"
        >
          <div className="flex items-center justify-between gap-1">
            <div className="flex items-center gap-1 text-[11px] font-semibold text-[#7dd3fc]">
              <Check className="w-3.5 h-3.5 text-emerald-400 shrink-0" />
              <span>
                Кадр CAD ({getReferenceSlotLabelRu(lastCapturedFrame.requestedSlot)})
              </span>
            </div>
            <a
              href={lastCapturedFrame.dataUrl}
              download={`cad_frame_${lastCapturedFrame.requestedSlot}.png`}
              className="flex items-center gap-1 px-1.5 py-0.5 rounded bg-white/[0.06] hover:bg-white/[0.12] text-zinc-200 text-[10px] transition-colors"
            >
              <Download className="w-3 h-3" />
              <span>PNG</span>
            </a>
          </div>

          <div className="rounded bg-[#0a0c10] border border-white/[0.08] overflow-hidden flex items-center justify-center max-h-44">
            <img
              src={lastCapturedFrame.dataUrl}
              alt="Запрошенный кадр CAD"
              className="max-h-44 w-auto object-contain"
            />
          </div>

          <div className="flex items-center justify-between text-[10px] text-zinc-400">
            <span>
              {lastCapturedFrame.matchedSlot
                ? `Слева приклеен вид: ${getReferenceSlotLabelRu(lastCapturedFrame.matchedSlot)}`
                : 'Без референса (для этого вида фото не добавлено)'}
            </span>
            <span className="font-mono">
              {lastCapturedFrame.width}×{lastCapturedFrame.height}
            </span>
          </div>
        </div>
      )}
    </div>
  );
};
