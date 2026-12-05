import React, { useEffect, useState } from 'react';
import {
  GitBranch,
  Palette,
  Eye,
  EyeOff,
  Trash2,
  ChevronRight,
  ChevronDown,
  Link2,
  Zap,
  Plus,
  Check,
  RotateCw,
  ShieldAlert,
  Brush,
  Sparkles,
} from 'lucide-react';
import {
  CadPart,
  DagNode,
  EngineeringWorkbench,
  KinematicJoint,
  MaterialSpec,
} from '../types/cad';
import { deriveNonlinearMaterialDefaults, getMaterialById } from '../cad/materials';
import { buildDagInspectorEntries } from '../cad/dag_inspector';
import {
  dagDisplayToRawValue,
  dagRawToDisplayValue,
  formatDagParamLabel,
  formatDagReadonlyValue,
  getDagParamDisplaySpec,
} from '../cad/ui_formatters';
import { SCULPT_BRUSH_CATALOG } from '../cad/sculpt_engine';
import type { SculptingBundle } from '../types/ui_contracts';

interface CadLeftSidebarProps {
  activeWorkbench: EngineeringWorkbench;
  sculpting?: SculptingBundle;
  parts: CadPart[];
  selectedPartId: string;
  onSelectPart: (id: string) => void;
  onTogglePartVisibility: (id: string) => void;
  onDeletePart: (id: string) => void;
  onUpdateDagNodeParams: (
    partId: string,
    nodeId: string,
    newParams: Record<string, any>
  ) => void;
  onToggleDagNode: (partId: string, nodeId: string) => void;
  onDeleteDagNode: (partId: string, nodeId: string) => void;
  materials: MaterialSpec[];
  onAssignMaterial: (partId: string, materialId: string) => void;
  onDefineMaterial: (mat: MaterialSpec) => void;
  joints: KinematicJoint[];
  onUpdateJointMotor: (
    jointId: string,
    speedRpm: number,
    torqueNm: number,
    enabled: boolean
  ) => void;
  onAddJoint: (joint: KinematicJoint) => void;
  onDeleteJoint: (jointId: string) => void;
}

export const CadLeftSidebar: React.FC<CadLeftSidebarProps> = ({
  activeWorkbench,
  parts,
  selectedPartId,
  onSelectPart,
  onTogglePartVisibility,
  onDeletePart,
  onUpdateDagNodeParams,
  onToggleDagNode,
  onDeleteDagNode,
  materials,
  onAssignMaterial,
  onDefineMaterial,
  joints,
  onUpdateJointMotor,
  onAddJoint,
  onDeleteJoint,
  sculpting,
}) => {
  const [modelingSubTab, setModelingSubTab] = useState<'dag' | 'materials'>(
    'dag'
  );
  const [expandedNodes, setExpandedNodes] = useState<Record<string, boolean>>({
    node_root: true,
    node_1: true,
    node_2: true,
  });

  // Inline Create Joint state
  const [showNewJointForm, setShowNewJointForm] = useState(false);
  const [newJointType, setNewJointType] =
    useState<KinematicJoint['type']>('revolute');
  const [newJointPartA, setNewJointPartA] = useState('world');
  const [newJointPartB, setNewJointPartB] = useState('');
  const [newJointAxis, setNewJointAxis] = useState<'X' | 'Y' | 'Z'>('Z');
  const [newJointRpm, setNewJointRpm] = useState(45);

  // Inline Define Material state
  const [showNewMatForm, setShowNewMatForm] = useState(false);
  const [newMatName, setNewMatName] = useState('Inconel 718');
  const [newMatDensity, setNewMatDensity] = useState(8190);
  const [newMatE, setNewMatE] = useState(200);
  const [newMatNu, setNewMatNu] = useState(0.29);
  const [newMatYield, setNewMatYield] = useState(1035);
  const [newMatColor, setNewMatColor] = useState('#8b95a5');

  useEffect(() => {
    if (activeWorkbench === 'modeling') {
      setModelingSubTab('dag');
    }
  }, [activeWorkbench]);

  const selectedPart =
    parts.find((p) => p.id === selectedPartId) || parts[0];
  const activeMaterial = selectedPart
    ? getMaterialById(selectedPart.materialId, materials)
    : materials[0];

  const toggleNodeExpand = (nodeId: string) => {
    setExpandedNodes((prev) => ({ ...prev, [nodeId]: !prev[nodeId] }));
  };

  const handleCreateJointSubmit = (e: React.FormEvent) => {
    e.preventDefault();
    const targetB =
      newJointPartB || selectedPart?.id || parts[0]?.id || 'part_1';
    const axisVec: [number, number, number] =
      newJointAxis === 'X'
        ? [1, 0, 0]
        : newJointAxis === 'Y'
          ? [0, 1, 0]
          : [0, 0, 1];
    const targetPartObj = parts.find((p) => p.id === targetB);
    onAddJoint({
      id: `joint_${Date.now().toString().slice(-4)}`,
      name: `${newJointType.toUpperCase()} (${targetB})`,
      type: newJointType,
      partA: newJointPartA,
      partB: targetB,
      anchor: targetPartObj ? [...targetPartObj.position] : [0, 0, 0],
      axis: axisVec,
      motorSpeedRpm: newJointRpm,
      motorTorqueNm: 45,
      motorEnabled: newJointType === 'revolute' || newJointType === 'prismatic',
      currentAngleRad: 0,
    });
    setShowNewJointForm(false);
  };

  const handleDefineMaterialSubmit = (e: React.FormEvent) => {
    e.preventDefault();
    const id = `custom_${newMatName
      .toLowerCase()
      .replace(/[^a-z0-9]+/g, '_')}_${Date.now().toString().slice(-3)}`;
    const youngsModulus = Math.max(0.1, Number(newMatE)) * 1e9;
    const yieldStrength = Math.max(1, Number(newMatYield)) * 1e6;
    const nonlinear = deriveNonlinearMaterialDefaults(youngsModulus, yieldStrength, 'ductile');
    const spec: MaterialSpec = {
      id,
      name: newMatName || 'Свой сплав',
      category: 'Custom',
      density: Math.max(100, Number(newMatDensity)),
      youngsModulus,
      poissonsRatio: Math.max(0.05, Math.min(0.49, Number(newMatNu))),
      yieldStrength,
      ...nonlinear,
      colorHex: newMatColor,
      roughness: 0.3,
      metalness: 0.85,
    };
    onDefineMaterial(spec);
    if (selectedPart) {
      onAssignMaterial(selectedPart.id, spec.id);
    }
    setShowNewMatForm(false);
  };

  const renderPartsList = (compactLabel = 'Детали сцены') => (
    <div>
      <div className="flex items-center justify-between text-xs font-medium text-zinc-400 mb-2">
        <span>{compactLabel}</span>
        <span className="font-mono text-[11px] text-zinc-500 tabular-nums">
          {parts.length}
        </span>
      </div>

      <div className="space-y-1">
        {parts.map((part) => {
          const isSelected = part.id === selectedPartId;
          return (
            <div
              key={part.id}
              onClick={() => onSelectPart(part.id)}
              className={`group flex items-center justify-between px-2.5 py-2 rounded-lg text-xs cursor-pointer transition-colors ${
                isSelected
                  ? 'bg-white/[0.09] text-white'
                  : 'text-zinc-400 hover:bg-white/[0.04] hover:text-zinc-200'
              }`}
            >
              <span className="truncate font-medium pr-2">{part.name}</span>

              <div className="flex items-center gap-1 shrink-0">
                <button
                  type="button"
                  onClick={(e) => {
                    e.stopPropagation();
                    onTogglePartVisibility(part.id);
                  }}
                  aria-label={part.visible ? `Скрыть ${part.name}` : `Показать ${part.name}`}
                  title={part.visible ? 'Скрыть деталь' : 'Показать деталь'}
                  className="p-1 rounded text-zinc-500 hover:text-zinc-100 hover:bg-white/[0.06] cursor-pointer transition-colors"
                >
                  {part.visible ? (
                    <Eye className="w-3.5 h-3.5" />
                  ) : (
                    <EyeOff className="w-3.5 h-3.5 text-rose-400" />
                  )}
                </button>
                {parts.length > 1 && (
                  <button
                    type="button"
                    onClick={(e) => {
                      e.stopPropagation();
                      onDeletePart(part.id);
                    }}
                    aria-label={`Удалить ${part.name}`}
                    title="Удалить деталь"
                    className="p-1 rounded text-zinc-500 hover:text-rose-400 hover:bg-white/[0.06] cursor-pointer transition-colors"
                  >
                    <Trash2 className="w-3.5 h-3.5" />
                  </button>
                )}
              </div>
            </div>
          );
        })}
      </div>
    </div>
  );

  const renderDagTree = () => {
    if (!selectedPart) return null;
    return (
      <div className="pt-3 border-t border-white/[0.07]">
        <div className="flex items-center justify-between text-xs font-medium text-zinc-400 mb-2.5">
          <span>Дерево операций</span>
          <span className="font-mono text-[11px] text-zinc-500 tabular-nums">
            {selectedPart.dag.length}
          </span>
        </div>

        <div className="space-y-2">
          {selectedPart.dag.map((node: DagNode, idx: number) => {
            const isExpanded = expandedNodes[node.id] ?? idx === 0;
            return (
              <div
                key={node.id}
                className={`rounded-lg border overflow-hidden transition-opacity ${
                  node.enabled
                    ? 'bg-white/[0.025] border-white/[0.07]'
                    : 'bg-white/[0.01] border-white/[0.04] opacity-55'
                }`}
              >
                <div className="flex items-center justify-between px-2.5 py-2">
                  <button
                    type="button"
                    onClick={() => toggleNodeExpand(node.id)}
                    aria-expanded={isExpanded}
                    className="flex items-center gap-1.5 text-xs font-medium text-zinc-200 hover:text-white cursor-pointer flex-1 min-w-0 text-left"
                  >
                    {isExpanded ? (
                      <ChevronDown className="w-3.5 h-3.5 text-zinc-500 shrink-0" />
                    ) : (
                      <ChevronRight className="w-3.5 h-3.5 text-zinc-500 shrink-0" />
                    )}
                    <span className="text-[11px] font-mono text-zinc-500 shrink-0 tabular-nums">
                      {idx + 1}.
                    </span>
                    <span className="truncate">{node.name}</span>
                  </button>

                  <div className="flex items-center gap-1.5 ml-2 shrink-0">
                    <input
                      type="checkbox"
                      aria-label={`Включить операцию ${node.name}`}
                      checked={node.enabled}
                      onChange={() =>
                        onToggleDagNode(selectedPart.id, node.id)
                      }
                      title="Включить / отключить операцию"
                      className="accent-[#38bdf8] cursor-pointer w-3.5 h-3.5 rounded"
                    />
                    {selectedPart.dag.length > 1 && (
                      <button
                        type="button"
                        onClick={() =>
                          onDeleteDagNode(selectedPart.id, node.id)
                        }
                        aria-label={`Удалить операцию ${node.name}`}
                        title="Удалить операцию"
                        className="p-0.5 text-zinc-500 hover:text-rose-400 cursor-pointer transition-colors"
                      >
                        <Trash2 className="w-3.5 h-3.5" />
                      </button>
                    )}
                  </div>
                </div>

                {isExpanded && (
                  <div className="px-3 pb-3 pt-2 space-y-2 border-t border-white/[0.06]">
                    {buildDagInspectorEntries(node.params).map((entry) => {
                      const spec = getDagParamDisplaySpec(entry.key);
                      const humanLabel = spec.label || formatDagParamLabel(entry.key);

                      if (entry.kind === 'number') {
                        const { key, value: rawVal } = entry;
                        const displayVal = dagRawToDisplayValue(key, rawVal);
                        return (
                          <div
                            key={key}
                            className="flex items-center justify-between gap-2 text-xs"
                          >
                            <label className="text-zinc-400 truncate" title={key}>
                              {humanLabel}
                            </label>
                            <div className="flex items-center gap-1 shrink-0">
                              <input
                                type="number"
                                aria-label={
                                  spec.unit
                                    ? `${humanLabel} (${spec.unit})`
                                    : humanLabel
                                }
                                step={spec.step}
                                value={displayVal}
                                onChange={(e) => {
                                  const num = parseFloat(e.target.value);
                                  if (!Number.isNaN(num)) {
                                    onUpdateDagNodeParams(
                                      selectedPart.id,
                                      node.id,
                                      {
                                        ...node.params,
                                        [key]: dagDisplayToRawValue(key, num),
                                      }
                                    );
                                  }
                                }}
                                className="w-20 bg-[#0f1013] border border-white/[0.09] focus:border-[#38bdf8]/60 rounded-md px-2 py-1 text-right font-mono text-[11px] text-zinc-100 focus:outline-none tabular-nums"
                              />
                              {spec.unit && (
                                <span className="text-[10px] font-mono text-zinc-500 w-5 text-left select-none">
                                  {spec.unit}
                                </span>
                              )}
                            </div>
                          </div>
                        );
                      }

                      if (entry.kind === 'vec3') {
                        const { key, value: rawVec } = entry;
                        return (
                          <div key={key} className="space-y-1.5 text-xs">
                            <span className="text-zinc-400 block" title={key}>
                              {humanLabel} (X, Y, Z{spec.unit ? `, ${spec.unit}` : ''})
                            </span>
                            <div className="grid grid-cols-3 gap-1.5">
                              {(['X', 'Y', 'Z'] as const).map((axisLabel, axisIdx) => (
                                <input
                                  key={axisLabel}
                                  type="number"
                                  aria-label={
                                    spec.unit
                                      ? `${humanLabel} ${axisLabel} (${spec.unit})`
                                      : `${humanLabel} ${axisLabel}`
                                  }
                                  step={spec.step}
                                  value={dagRawToDisplayValue(key, rawVec[axisIdx])}
                                  onChange={(e) => {
                                    const num = parseFloat(e.target.value);
                                    if (!Number.isNaN(num)) {
                                      const nextArr = [...rawVec];
                                      nextArr[axisIdx] = dagDisplayToRawValue(key, num);
                                      onUpdateDagNodeParams(
                                        selectedPart.id,
                                        node.id,
                                        {
                                          ...node.params,
                                          [key]: nextArr,
                                        }
                                      );
                                    }
                                  }}
                                  className="bg-[#0f1013] border border-white/[0.09] focus:border-[#38bdf8]/60 rounded-md px-1.5 py-1 text-right font-mono text-[11px] text-zinc-200 focus:outline-none tabular-nums"
                                />
                              ))}
                            </div>
                          </div>
                        );
                      }

                      if (entry.kind === 'mesh_summary') {
                        return (
                          <div
                            key={entry.key}
                            className="flex items-center justify-between gap-2 text-xs"
                            title={entry.title}
                          >
                            <span className="text-zinc-400 truncate">
                              {humanLabel}
                            </span>
                            <span className="text-zinc-300 font-mono text-[11px] tabular-nums shrink-0">
                              {entry.summary}
                            </span>
                          </div>
                        );
                      }

                      const rawVal = node.params?.[entry.key];
                      const cleanDisplay = formatDagReadonlyValue(
                        entry.key,
                        rawVal,
                        entry.displayValue
                      );

                      return (
                        <div
                          key={entry.key}
                          className="flex items-center justify-between gap-2 text-xs"
                        >
                          <span className="text-zinc-400 truncate" title={entry.key}>
                            {humanLabel}
                          </span>
                          <span
                            className="text-zinc-300 font-mono text-[11px] truncate max-w-[120px] tabular-nums"
                            title={entry.displayValue}
                          >
                            {cleanDisplay}
                          </span>
                        </div>
                      );
                    })}
                  </div>
                )}
              </div>
            );
          })}
        </div>
      </div>
    );
  };

  const renderMaterialsSection = () => {
    if (!selectedPart) return null;
    return (
      <div className="pt-3 border-t border-white/[0.07] space-y-2.5">
        <div className="flex items-center justify-between">
          <span className="text-xs font-medium text-zinc-400">
            Материал детали
          </span>
          <button
            type="button"
            onClick={() => setShowNewMatForm((v) => !v)}
            className="flex items-center gap-1 px-2 py-1 rounded-md bg-white/[0.04] hover:bg-white/[0.08] text-zinc-200 border border-white/[0.08] text-[11px] font-medium cursor-pointer transition-colors"
          >
            <Plus className="w-3 h-3" />
            <span>Свой сплав</span>
          </button>
        </div>

        {showNewMatForm && (
          <form
            onSubmit={handleDefineMaterialSubmit}
            className="bg-white/[0.03] border border-white/[0.10] rounded-lg p-3 space-y-2.5 text-xs"
          >
            <div className="font-medium text-zinc-100">
              Новый материал
            </div>
            <input
              type="text"
              placeholder="Название сплава"
              value={newMatName}
              onChange={(e) => setNewMatName(e.target.value)}
              className="w-full bg-[#0f1013] border border-white/[0.09] rounded-md px-2.5 py-1.5 text-xs text-zinc-100 focus:outline-none focus:border-[#38bdf8]/60"
            />
            <div className="grid grid-cols-2 gap-2 text-[11px]">
              <div>
                <label className="text-zinc-400 block mb-1">Плотность (кг/м³)</label>
                <input
                  type="number"
                  value={newMatDensity}
                  onChange={(e) => setNewMatDensity(Number(e.target.value))}
                  className="w-full bg-[#0f1013] border border-white/[0.09] rounded-md px-2 py-1 font-mono text-zinc-100"
                />
              </div>
              <div>
                <label className="text-zinc-400 block mb-1">Модуль E (ГПа)</label>
                <input
                  type="number"
                  value={newMatE}
                  onChange={(e) => setNewMatE(Number(e.target.value))}
                  className="w-full bg-[#0f1013] border border-white/[0.09] rounded-md px-2 py-1 font-mono text-zinc-100"
                />
              </div>
              <div>
                <label className="text-zinc-400 block mb-1">Текучесть (МПа)</label>
                <input
                  type="number"
                  value={newMatYield}
                  onChange={(e) => setNewMatYield(Number(e.target.value))}
                  className="w-full bg-[#0f1013] border border-white/[0.09] rounded-md px-2 py-1 font-mono text-zinc-100"
                />
              </div>
              <div>
                <label className="text-zinc-400 block mb-1">Пуассон и цвет</label>
                <div className="flex items-center gap-1.5">
                  <input
                    type="number"
                    step={0.01}
                    value={newMatNu}
                    onChange={(e) => setNewMatNu(Number(e.target.value))}
                    className="w-16 bg-[#0f1013] border border-white/[0.09] rounded-md px-1.5 py-1 font-mono text-zinc-100"
                  />
                  <input
                    type="color"
                    value={newMatColor}
                    onChange={(e) => setNewMatColor(e.target.value)}
                    className="w-7 h-6 bg-transparent cursor-pointer rounded"
                  />
                </div>
              </div>
            </div>
            <button
              type="submit"
              className="w-full py-1.5 rounded-lg bg-[#38bdf8] hover:bg-[#7dd3fc] text-[#0b0d12] font-semibold text-xs cursor-pointer transition-colors"
            >
              Сохранить и применить
            </button>
          </form>
        )}

        <div className="space-y-1.5">
          {materials.map((mat) => {
            const isAssigned = activeMaterial?.id === mat.id;
            return (
              <button
                type="button"
                key={mat.id}
                onClick={() => onAssignMaterial(selectedPart.id, mat.id)}
                aria-pressed={isAssigned}
                data-material-id={mat.id}
                data-assigned={isAssigned ? 'true' : 'false'}
                className={`w-full text-left p-2.5 rounded-lg border cursor-pointer transition-colors ${
                  isAssigned
                    ? 'bg-white/[0.08] border-[#38bdf8]/45 text-white'
                    : 'bg-white/[0.02] border-white/[0.06] text-zinc-300 hover:bg-white/[0.05]'
                }`}
              >
                <div className="flex items-center justify-between mb-1.5">
                  <div className="flex items-center gap-2 min-w-0">
                    <span
                      className="w-3 h-3 rounded-full border border-white/20 shrink-0"
                      style={{ backgroundColor: mat.colorHex }}
                    />
                    <span className="text-xs font-medium truncate">
                      {mat.name}
                    </span>
                  </div>
                  <span className="text-[11px] text-zinc-500 shrink-0">
                    {mat.category}
                  </span>
                </div>

                <div className="flex items-center justify-between text-[11px] font-mono text-zinc-400 tabular-nums">
                  <span>{(mat.density / 1000).toFixed(2)} г/см³</span>
                  <span className="text-zinc-600">·</span>
                  <span>{(mat.youngsModulus / 1e9).toFixed(0)} ГПа</span>
                  <span className="text-zinc-600">·</span>
                  <span>{(mat.yieldStrength / 1e6).toFixed(0)} МПа</span>
                </div>
              </button>
            );
          })}
        </div>
      </div>
    );
  };

  return (
    <aside className="w-[276px] bg-[#131519] border-r border-white/[0.07] flex flex-col select-none shrink-0">
      {/* Contextual Top Header per Active Engineering Workbench */}
      {activeWorkbench === 'modeling' && (
        <div className="p-2 border-b border-white/[0.07]">
          <div className="grid grid-cols-2 gap-1 bg-white/[0.03] p-0.5 rounded-lg border border-white/[0.06]">
            <button
              type="button"
              onClick={() => setModelingSubTab('dag')}
              className={`flex items-center justify-center gap-1.5 py-1.5 rounded-md text-xs font-medium transition-colors cursor-pointer ${
                modelingSubTab === 'dag'
                  ? 'bg-white/[0.10] text-white'
                  : 'text-zinc-400 hover:text-zinc-200'
              }`}
            >
              <GitBranch className="w-3.5 h-3.5" />
              <span>Операции</span>
            </button>

            <button
              type="button"
              onClick={() => setModelingSubTab('materials')}
              className={`flex items-center justify-center gap-1.5 py-1.5 rounded-md text-xs font-medium transition-colors cursor-pointer ${
                modelingSubTab === 'materials'
                  ? 'bg-white/[0.10] text-white'
                  : 'text-zinc-400 hover:text-zinc-200'
              }`}
            >
              <Palette className="w-3.5 h-3.5" />
              <span>Материалы</span>
            </button>
          </div>
        </div>
      )}

      {activeWorkbench === 'sculpting' && (
        <div className="px-3.5 py-3 border-b border-white/[0.07] flex items-center justify-between text-xs font-medium text-zinc-100">
          <div className="flex items-center gap-2">
            <Brush className="w-3.5 h-3.5 text-fuchsia-400" />
            <span>Палитра кистей Z-Sculpt</span>
          </div>
          <span className="font-mono text-[11px] text-fuchsia-300">
            8 кистей
          </span>
        </div>
      )}

      {activeWorkbench === 'fea' && (
        <div className="px-3.5 py-3 border-b border-white/[0.07] flex items-center gap-2 text-xs font-medium text-zinc-100">
          <ShieldAlert className="w-3.5 h-3.5 text-zinc-400" />
          <span>Деталь и материал</span>
        </div>
      )}

      {activeWorkbench === 'simulation' && (
        <div className="px-3.5 py-3 border-b border-white/[0.07] flex items-center justify-between text-xs font-medium text-zinc-100">
          <div className="flex items-center gap-2">
            <Link2 className="w-3.5 h-3.5 text-zinc-400" />
            <span>Механизм и приводы</span>
          </div>
          <span className="font-mono text-[11px] text-zinc-500 tabular-nums">
            {joints.length}
          </span>
        </div>
      )}

      {activeWorkbench === 'optimizer' && (
        <div className="px-3.5 py-3 border-b border-white/[0.07] flex items-center justify-between text-xs font-medium text-zinc-100">
          <div className="flex items-center gap-2">
            <GitBranch className="w-3.5 h-3.5 text-zinc-400" />
            <span>Дерево построения</span>
          </div>
          <span className="font-mono text-[11px] text-zinc-500 tabular-nums">
            {selectedPart?.dag.length ?? 0} узл.
          </span>
        </div>
      )}

      {/* Contextual Body Content */}
      <div className="flex-1 overflow-y-auto p-3.5 space-y-4">
        {activeWorkbench === 'modeling' &&
          (modelingSubTab === 'dag' ? (
            <>
              {renderPartsList()}
              {renderDagTree()}
            </>
          ) : (
            <>
              {renderPartsList()}
              {renderMaterialsSection()}
            </>
          ))}

        {activeWorkbench === 'sculpting' && sculpting && (
          <div className="space-y-4">
            {/* Base Clay Primitives */}
            <div>
              <div className="flex items-center justify-between text-xs font-medium text-zinc-400 mb-2">
                <span>Базовые заготовки глины</span>
                <span className="text-[10px] font-mono text-fuchsia-300">DynaMesh</span>
              </div>
              <div className="grid grid-cols-2 gap-1.5">
                <button
                  type="button"
                  onClick={() => sculpting.onCreateClayPreset('clay_sphere')}
                  className="flex flex-col items-start p-2.5 rounded-lg bg-fuchsia-500/10 hover:bg-fuchsia-500/20 border border-fuchsia-400/25 text-left transition-colors cursor-pointer"
                >
                  <div className="flex items-center gap-1.5 text-xs font-semibold text-fuchsia-200">
                    <Sparkles className="w-3.5 h-3.5 text-fuchsia-400 shrink-0" />
                    <span>Шар глины</span>
                  </div>
                  <span className="text-[10px] text-zinc-400 mt-1">
                    Polysphere · 5120 тр.
                  </span>
                </button>
                <button
                  type="button"
                  onClick={() => sculpting.onCreateClayPreset('bust_blank')}
                  className="flex flex-col items-start p-2.5 rounded-lg bg-white/[0.03] hover:bg-white/[0.07] border border-white/[0.08] text-left transition-colors cursor-pointer"
                >
                  <div className="flex items-center gap-1.5 text-xs font-semibold text-zinc-100">
                    <Brush className="w-3.5 h-3.5 text-fuchsia-400 shrink-0" />
                    <span>Бюст Z-Bust</span>
                  </div>
                  <span className="text-[10px] text-zinc-400 mt-1">
                    Органика · 5120 тр.
                  </span>
                </button>
              </div>
            </div>

            {/* 8 ZBrush Brushes Grid */}
            <div className="pt-3 border-t border-white/[0.07]">
              <div className="flex items-center justify-between text-xs font-medium text-zinc-400 mb-2">
                <span>Кисти скульптинга</span>
                <span className="text-[10px] font-mono text-zinc-500">Клавиши 1–8</span>
              </div>
              <div className="grid grid-cols-2 gap-1.5">
                {SCULPT_BRUSH_CATALOG.map((b) => {
                  const isSelected = sculpting.config.brush === b.id;
                  return (
                    <button
                      type="button"
                      key={b.id}
                      onClick={() => sculpting.onSelectBrush(b.id)}
                      title={b.descriptionRu}
                      className={`flex flex-col items-start p-2 rounded-lg border text-left transition-colors cursor-pointer ${
                        isSelected
                          ? 'bg-fuchsia-500/20 border-fuchsia-400/50 text-white shadow-[inset_0_1px_0_rgba(240,171,252,0.15)]'
                          : 'bg-white/[0.025] hover:bg-white/[0.06] border-white/[0.07] text-zinc-300'
                      }`}
                    >
                      <div className="w-full flex items-center justify-between gap-1">
                        <span className="text-xs font-semibold truncate">
                          {b.nameRu.split(' (')[0]}
                        </span>
                        <span
                          className={`text-[10px] font-mono px-1 py-0.2 rounded ${
                            isSelected
                              ? 'bg-fuchsia-400/25 text-fuchsia-200'
                              : 'bg-white/[0.05] text-zinc-500'
                          }`}
                        >
                          {b.zbrushName}
                        </span>
                      </div>
                      <span className="text-[10px] text-zinc-400 truncate w-full mt-0.5">
                        {b.id}
                      </span>
                    </button>
                  );
                })}
              </div>

              {/* Active Brush Description */}
              {(() => {
                const activeMeta =
                  SCULPT_BRUSH_CATALOG.find(
                    (b) => b.id === sculpting.config.brush
                  ) || SCULPT_BRUSH_CATALOG[0];
                return (
                  <div className="mt-2.5 p-2.5 rounded-lg bg-white/[0.02] border border-white/[0.06] text-[11px] text-zinc-300 leading-relaxed">
                    <div className="font-semibold text-fuchsia-300 mb-0.5">
                      {activeMeta.nameRu}
                    </div>
                    <p className="text-zinc-400">{activeMeta.descriptionRu}</p>
                    <div className="mt-1.5 pt-1.5 border-t border-white/[0.05] text-[10px] text-zinc-500 flex flex-wrap gap-x-3 gap-y-0.5">
                      <span>ЛКМ по модели — лепка</span>
                      <span>Alt — ZSub</span>
                      <span>Shift — Smooth</span>
                    </div>
                  </div>
                );
              })()}
            </div>

            {renderPartsList('Скульптурные тела')}
            {renderDagTree()}
          </div>
        )}

        {activeWorkbench === 'fea' && (
          <>
            {renderPartsList('Исследуемая деталь')}

            {selectedPart && (
              <div className="pt-3 border-t border-white/[0.07] space-y-2">
                <div className="flex items-center justify-between text-xs">
                  <span className="font-medium text-zinc-400">Механика материала</span>
                  <span className="text-zinc-200 font-medium truncate max-w-[130px]">
                    {activeMaterial.name.split(' ')[0]}
                  </span>
                </div>
                <div className="grid grid-cols-2 gap-x-3 gap-y-2 text-xs pt-1">
                  <div>
                    <span className="text-[11px] text-zinc-500 block">Модуль Юнга</span>
                    <span className="font-mono tabular-nums text-zinc-100">
                      {(activeMaterial.youngsModulus / 1e9).toFixed(1)} ГПа
                    </span>
                  </div>
                  <div>
                    <span className="text-[11px] text-zinc-500 block">Предел текучести</span>
                    <span className="font-mono tabular-nums text-zinc-100">
                      {(activeMaterial.yieldStrength / 1e6).toFixed(0)} МПа
                    </span>
                  </div>
                  <div>
                    <span className="text-[11px] text-zinc-500 block">Коэф. Пуассона</span>
                    <span className="font-mono tabular-nums text-zinc-300">
                      {activeMaterial.poissonsRatio.toFixed(2)}
                    </span>
                  </div>
                  <div>
                    <span className="text-[11px] text-zinc-500 block">Масса детали</span>
                    <span className="font-mono tabular-nums text-zinc-300">
                      {(selectedPart.mesh.mass * 1000).toFixed(1)} г
                    </span>
                  </div>
                </div>
              </div>
            )}

            {renderMaterialsSection()}
          </>
        )}

        {activeWorkbench === 'simulation' && (
          <div className="space-y-3.5">
            {renderPartsList('Звенья механизма')}

            <div className="pt-3 border-t border-white/[0.07] flex items-center justify-between">
              <span className="text-xs font-medium text-zinc-400">
                Шарниры и приводы
              </span>
              <button
                type="button"
                onClick={() => setShowNewJointForm((v) => !v)}
                className="flex items-center gap-1 px-2 py-1 rounded-md bg-white/[0.04] hover:bg-white/[0.08] text-zinc-200 border border-white/[0.08] text-[11px] font-medium cursor-pointer transition-colors"
              >
                <Plus className="w-3 h-3" />
                <span>Добавить</span>
              </button>
            </div>

            {showNewJointForm && (
              <form
                onSubmit={handleCreateJointSubmit}
                className="bg-white/[0.03] border border-white/[0.10] rounded-lg p-3 space-y-2.5 text-xs"
              >
                <div className="font-medium text-zinc-100">
                  Новый шарнир
                </div>

                <div className="flex items-center justify-between gap-2">
                  <span className="text-zinc-400">Тип</span>
                  <select
                    value={newJointType}
                    onChange={(e) =>
                      setNewJointType(e.target.value as KinematicJoint['type'])
                    }
                    className="bg-[#0f1013] border border-white/[0.09] rounded-md px-2 py-1 text-xs text-zinc-100"
                  >
                    <option value="revolute">Вращательный</option>
                    <option value="prismatic">Поступательный</option>
                    <option value="gear">Зубчатый</option>
                    <option value="fixed">Жёсткий</option>
                    <option value="spherical">Шаровой</option>
                  </select>
                </div>

                <div className="flex items-center justify-between gap-2">
                  <span className="text-zinc-400">Звено A</span>
                  <select
                    value={newJointPartA}
                    onChange={(e) => setNewJointPartA(e.target.value)}
                    className="bg-[#0f1013] border border-white/[0.09] rounded-md px-2 py-1 text-xs text-zinc-100 max-w-[140px]"
                  >
                    <option value="world">Станина</option>
                    {parts.map((p) => (
                      <option key={p.id} value={p.id}>
                        {p.name}
                      </option>
                    ))}
                  </select>
                </div>

                <div className="flex items-center justify-between gap-2">
                  <span className="text-zinc-400">Звено B</span>
                  <select
                    value={newJointPartB || selectedPart?.id || ''}
                    onChange={(e) => setNewJointPartB(e.target.value)}
                    className="bg-[#0f1013] border border-white/[0.09] rounded-md px-2 py-1 text-xs text-zinc-100 max-w-[140px]"
                  >
                    {parts.map((p) => (
                      <option key={p.id} value={p.id}>
                        {p.name}
                      </option>
                    ))}
                  </select>
                </div>

                <div className="flex items-center justify-between gap-2">
                  <span className="text-zinc-400">Ось и об/мин</span>
                  <div className="flex items-center gap-1">
                    {(['X', 'Y', 'Z'] as const).map((ax) => (
                      <button
                        type="button"
                        key={ax}
                        onClick={() => setNewJointAxis(ax)}
                        className={`px-2 py-0.5 rounded text-[11px] font-mono cursor-pointer ${
                          newJointAxis === ax
                            ? 'bg-[#38bdf8] text-[#0b0d12] font-semibold'
                            : 'bg-[#0f1013] text-zinc-400'
                        }`}
                      >
                        {ax}
                      </button>
                    ))}
                    <input
                      type="number"
                      value={newJointRpm}
                      onChange={(e) => setNewJointRpm(Number(e.target.value))}
                      className="w-14 bg-[#0f1013] border border-white/[0.09] rounded-md px-1.5 py-0.5 text-right font-mono text-[11px] text-zinc-100"
                    />
                  </div>
                </div>

                <button
                  type="submit"
                  className="w-full py-1.5 rounded-lg bg-[#38bdf8] hover:bg-[#7dd3fc] text-[#0b0d12] font-semibold text-xs flex items-center justify-center gap-1 cursor-pointer transition-colors"
                >
                  <Check className="w-3.5 h-3.5" />
                  <span>Создать</span>
                </button>
              </form>
            )}

            {joints.length === 0 && (
              <div className="rounded-lg bg-white/[0.02] border border-white/[0.06] p-3 text-xs text-zinc-400 leading-relaxed">
                В текущей сцене нет шарниров. Выберите сборку на верхней панели или добавьте связь вручную.
              </div>
            )}

            {joints.map((joint) => (
              <div
                key={joint.id}
                className="rounded-lg bg-white/[0.025] border border-white/[0.07] p-3 space-y-2.5"
              >
                <div className="flex items-center justify-between gap-2">
                  <div className="flex items-center gap-1.5 min-w-0">
                    <Zap
                      className={`w-3.5 h-3.5 shrink-0 ${
                        joint.motorEnabled ? 'text-[#38bdf8]' : 'text-zinc-600'
                      }`}
                    />
                    <span className="text-xs font-medium text-zinc-100 truncate">
                      {joint.name}
                    </span>
                  </div>
                  <button
                    type="button"
                    onClick={() => onDeleteJoint(joint.id)}
                    aria-label={`Удалить шарнир ${joint.name}`}
                    title="Удалить шарнир"
                    className="p-0.5 text-zinc-500 hover:text-rose-400 cursor-pointer shrink-0"
                  >
                    <Trash2 className="w-3.5 h-3.5" />
                  </button>
                </div>

                <div className="text-[11px] text-zinc-400 flex justify-between font-mono tabular-nums">
                  <span className="truncate">
                    {joint.partA} → {joint.partB}
                  </span>
                  <span className="text-zinc-200 shrink-0">
                    {joint.type === 'prismatic'
                      ? `${(joint.currentAngleRad * 1000).toFixed(1)} мм`
                      : `${((joint.currentAngleRad * 180) / Math.PI).toFixed(1)}°`}
                  </span>
                </div>

                {(joint.type === 'revolute' || joint.type === 'prismatic') && (
                  <div className="pt-2 border-t border-white/[0.06] space-y-2">
                    <div className="flex items-center justify-between text-xs">
                      <span className="text-zinc-400">Привод</span>
                      <div className="flex items-center gap-2">
                        <button
                          type="button"
                          onClick={() =>
                            onUpdateJointMotor(
                              joint.id,
                              -joint.motorSpeedRpm,
                              joint.motorTorqueNm,
                              joint.motorEnabled
                            )
                          }
                          title="Инвертировать направление"
                          className="p-1 rounded bg-white/[0.05] hover:bg-white/[0.10] text-zinc-300 cursor-pointer"
                        >
                          <RotateCw className="w-3 h-3" />
                        </button>
                        <input
                          type="checkbox"
                          checked={joint.motorEnabled}
                          onChange={(e) =>
                            onUpdateJointMotor(
                              joint.id,
                              joint.motorSpeedRpm,
                              joint.motorTorqueNm,
                              e.target.checked
                            )
                          }
                          className="accent-[#38bdf8] cursor-pointer"
                        />
                      </div>
                    </div>

                    {joint.type === 'prismatic' ? (
                      <div className="space-y-1 text-[11px] font-mono tabular-nums text-zinc-400">
                        <div className="flex justify-between">
                          <span>Усилие / скорость</span>
                          <span className="text-zinc-200">
                            {Math.round(joint.motorTorqueNm)} Н ·{' '}
                            {Math.round(Math.abs(joint.motorLinearSpeedMs ?? 0.05) * 1000)} мм/с
                          </span>
                        </div>
                        {joint.limits && (
                          <div className="flex justify-between">
                            <span>Ход</span>
                            <span className="text-zinc-200">
                              [{(joint.limits[0] * 1000).toFixed(0)}, {(joint.limits[1] * 1000).toFixed(0)}] мм
                            </span>
                          </div>
                        )}
                      </div>
                    ) : (
                      <div className="space-y-1">
                        <div className="flex justify-between text-[11px] tabular-nums">
                          <span className="text-zinc-400">Скорость</span>
                          <span className="font-mono text-zinc-200">
                            {joint.motorSpeedRpm} об/мин
                          </span>
                        </div>
                        <input
                          type="range"
                          min={-120}
                          max={120}
                          step={5}
                          value={joint.motorSpeedRpm}
                          onChange={(e) =>
                            onUpdateJointMotor(
                              joint.id,
                              parseFloat(e.target.value),
                              joint.motorTorqueNm,
                              true
                            )
                          }
                          className="w-full h-1 cursor-pointer"
                        />
                      </div>
                    )}
                  </div>
                )}
              </div>
            ))}
          </div>
        )}

        {activeWorkbench === 'optimizer' && (
          <>
            {renderPartsList('Анализируемые тела')}
            {renderDagTree()}
          </>
        )}
      </div>
    </aside>
  );
};
