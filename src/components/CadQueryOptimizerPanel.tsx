import React, { useEffect, useMemo, useState } from 'react';
import {
  Cpu,
  Zap,
  ArrowRight,
  GitMerge,
  Layers,
  Terminal,
  ShieldCheck,
} from 'lucide-react';
import { CadPart, DagNode, QualityPreset } from '../types/cad';
import {
  AI_UNOPTIMIZED_SCENARIOS,
  AiUnoptimizedScenario,
  CadQueryOptimizationReport,
  mapRustOptimizationReport,
} from '../cad/optimizer_scenarios';
import { executeRemoteWindowsMcpTool } from '../cad/native_bridge';
import { pluralizeRu } from '../cad/ui_formatters';

interface CadQueryOptimizerPanelProps {
  selectedPart: CadPart | undefined;
  quality: QualityPreset;
  density: number;
  endpointUrl?: string;
  onApplyOptimizedDag: (partId: string, optimizedDag: DagNode[]) => void;
  onLoadUnoptimizedScenario: (scenario: AiUnoptimizedScenario) => void;
}

export const CadQueryOptimizerPanel: React.FC<CadQueryOptimizerPanelProps> = ({
  selectedPart,
  endpointUrl = '',
  onApplyOptimizedDag,
  onLoadUnoptimizedScenario,
}) => {
  const [inspectedPlanId, setInspectedPlanId] = useState<string>('');
  const [report, setReport] = useState<CadQueryOptimizationReport | null>(null);
  const [isLoading, setIsLoading] = useState<boolean>(false);
  const [errorMsg, setErrorMsg] = useState<string | null>(null);

  const dagSignature = useMemo(() => {
    if (!selectedPart) return '';
    return `${selectedPart.id}:${selectedPart.dag
      .map((n) => `${n.id}:${n.type}:${n.enabled ? 1 : 0}`)
      .join(',')}`;
  }, [selectedPart]);

  useEffect(() => {
    if (!selectedPart || typeof fetch !== 'function') {
      setReport(null);
      setErrorMsg(null);
      return;
    }

    const ac = new AbortController();
    setIsLoading(true);
    setErrorMsg(null);

    void (async () => {
      try {
        const res = await executeRemoteWindowsMcpTool(
          endpointUrl,
          'optimize_feature_tree',
          {
            part_id: selectedPart.id,
            apply_best_plan: false,
            length_unit: 'm',
          },
          ac.signal
        );
        if (ac.signal.aborted) return;
        if (!res.ok) {
          throw new Error(
            res.errorMessage || 'Ошибка анализа CBO на Rust сервере'
          );
        }
        setReport(mapRustOptimizationReport(res.payload || {}));
      } catch (err: any) {
        if (ac.signal.aborted || err?.name === 'AbortError') return;
        setReport(null);
        setErrorMsg(
          err?.message || 'Не удалось получить план оптимизации от Rust CBO'
        );
      } finally {
        if (!ac.signal.aborted) {
          setIsLoading(false);
        }
      }
    })();

    return () => {
      ac.abort();
    };
  }, [dagSignature, endpointUrl, selectedPart]);

  if (!selectedPart) {
    return (
      <p className="text-xs text-zinc-500">
        Выберите деталь для анализа плана выполнения дерева операций.
      </p>
    );
  }

  const ScenarioSelector = (
    <section className="pt-3 border-t border-white/[0.06] space-y-2">
      <span className="text-xs font-medium text-zinc-300 block">
        Тестовые неоптимальные цепочки
      </span>
      <div className="space-y-1.5">
        {AI_UNOPTIMIZED_SCENARIOS.map((scen) => (
          <button
            key={scen.id}
            type="button"
            onClick={() => {
              onLoadUnoptimizedScenario(scen);
              setInspectedPlanId('');
            }}
            className="w-full text-left px-2.5 py-2 rounded-lg bg-white/[0.025] hover:bg-white/[0.06] border border-white/[0.06] transition-colors cursor-pointer flex items-center justify-between gap-2"
          >
            <div className="min-w-0">
              <div className="text-xs font-medium text-zinc-200 truncate">
                {scen.title.split(' (')[0]}
              </div>
              <div className="text-[11px] font-mono text-zinc-500 truncate">
                {scen.dag.length} опер. · {scen.shortTag}
              </div>
            </div>
            <span className="text-[11px] text-[#38bdf8] shrink-0">Открыть</span>
          </button>
        ))}
      </div>
    </section>
  );

  if (!report) {
    return (
      <div className="space-y-4 text-xs">
        <div className="bg-white/[0.025] rounded-lg p-3 text-zinc-400">
          {isLoading
            ? 'Анализ дерева операций (Rust CBO)...'
            : errorMsg || 'Ожидание анализа плана выполнения от Rust сервера...'}
        </div>
        {ScenarioSelector}
      </div>
    );
  }

  const activePlan =
    report.candidatePlans.find((p) => p.planId === inspectedPlanId) ||
    report.bestPlan;

  const isAlreadyOptimal =
    report.costReductionPct < 0.5 &&
    report.originalNodeCount === report.optimalNodeCount;

  const baselineSliver =
    report.candidatePlans[0]?.costBreakdown.sliverRiskScore ?? 0;

  return (
    <div className="space-y-4 text-xs">
      {/* Summary & Cost Comparison */}
      <section className="space-y-3">
        <div className="flex items-center justify-between">
          <div className="flex items-center gap-1.5 font-medium text-zinc-100">
            <Cpu className="w-3.5 h-3.5 text-[#38bdf8]" />
            <span>Оптимизатор дерева (CBO)</span>
          </div>
          <span
            className={`text-[11px] font-mono font-medium ${
              isAlreadyOptimal ? 'text-emerald-400' : 'text-amber-400'
            }`}
          >
            {isAlreadyOptimal ? 'Оптимально' : `−${report.costReductionPct}%`}
          </span>
        </div>

        <div className="grid grid-cols-3 gap-2 text-center font-mono tabular-nums">
          <div className="bg-white/[0.025] px-2 py-2 rounded-lg">
            <span className="text-[10px] font-sans text-zinc-500 block">
              Стоимость
            </span>
            <div className="text-[11px] font-semibold flex items-center justify-center gap-1 mt-0.5">
              <span className="text-zinc-500 line-through">
                {report.originalCost}
              </span>
              <ArrowRight className="w-2.5 h-2.5 text-[#38bdf8]" />
              <span className="text-emerald-400">{report.optimalCost}</span>
            </div>
          </div>

          <div className="bg-white/[0.025] px-2 py-2 rounded-lg">
            <span className="text-[10px] font-sans text-zinc-500 block">
              Операции
            </span>
            <div className="text-[11px] font-semibold flex items-center justify-center gap-1 mt-0.5">
              <span className="text-zinc-400">{report.originalNodeCount}</span>
              <ArrowRight className="w-2.5 h-2.5 text-[#38bdf8]" />
              <span className="text-[#38bdf8]">{report.optimalNodeCount}</span>
            </div>
          </div>

          <div className="bg-white/[0.025] px-2 py-2 rounded-lg">
            <span className="text-[10px] font-sans text-zinc-500 block">
              Риск сетки
            </span>
            <div className="text-[11px] font-semibold flex items-center justify-center gap-1 mt-0.5">
              <span className="text-rose-400">{baselineSliver}%</span>
              <ArrowRight className="w-2.5 h-2.5 text-[#38bdf8]" />
              <span className="text-emerald-400">
                {report.bestPlan.costBreakdown.sliverRiskScore}%
              </span>
            </div>
          </div>
        </div>

        {/* Equivalence Proof */}
        <div className="bg-white/[0.025] rounded-lg p-2.5 space-y-1 text-[11px] font-mono tabular-nums">
          <div className="flex items-center justify-between text-zinc-200">
            <span className="flex items-center gap-1.5 font-sans">
              <ShieldCheck className="w-3.5 h-3.5 text-emerald-400" />
              <span>Топология</span>
            </span>
            <span className="text-emerald-400 font-medium">
              {report.invariantCheck.equivalenceVerified
                ? 'Сохранена'
                : 'Проверить Δ'}
            </span>
          </div>
          <div className="flex justify-between text-zinc-400">
            <span className="font-sans">Объём</span>
            <span className="text-zinc-200">
              {(report.invariantCheck.volumeBeforeM3 * 1e6).toFixed(2)} →{' '}
              {(report.invariantCheck.volumeAfterM3 * 1e6).toFixed(2)} см³
            </span>
          </div>
        </div>

        <button
          type="button"
          onClick={() =>
            onApplyOptimizedDag(selectedPart.id, report.bestPlan.dag)
          }
          disabled={isAlreadyOptimal}
          className={`w-full py-2 rounded-lg font-semibold text-xs flex items-center justify-center gap-1.5 transition-colors ${
            isAlreadyOptimal
              ? 'bg-white/[0.04] text-zinc-500 border border-white/[0.06] cursor-default'
              : 'bg-emerald-500 hover:bg-emerald-400 text-[#0b0d12] cursor-pointer'
          }`}
        >
          <Zap className="w-3.5 h-3.5 fill-current" />
          <span>
            {isAlreadyOptimal
              ? 'Дерево уже оптимизировано'
              : `Применить план (${report.originalNodeCount} → ${report.optimalNodeCount}, ×${report.speedupFactor})`}
          </span>
        </button>
      </section>

      {ScenarioSelector}

      {/* Candidate Plans */}
      <section className="pt-3 border-t border-white/[0.06] space-y-2">
        <div className="flex items-center justify-between text-xs font-medium text-zinc-300">
          <span>Альтернативные планы ({report.candidatePlans.length})</span>
          <Layers className="w-3.5 h-3.5 text-zinc-500" />
        </div>

        <div className="space-y-1.5">
          {report.candidatePlans.map((plan) => {
            const isInspected = activePlan.planId === plan.planId;
            const costRatio = Math.min(
              100,
              Math.max(
                10,
                Math.round(
                  (plan.costBreakdown.totalCostScore /
                    Math.max(1, report.originalCost)) *
                    100
                )
              )
            );
            return (
              <button
                key={plan.planId}
                type="button"
                onClick={() => setInspectedPlanId(plan.planId)}
                className={`w-full text-left p-2.5 rounded-lg border transition-colors cursor-pointer space-y-1.5 ${
                  isInspected
                    ? 'bg-white/[0.06] border-[#38bdf8]/50'
                    : 'bg-white/[0.02] border-white/[0.06] hover:bg-white/[0.04]'
                }`}
              >
                <div className="flex items-center justify-between gap-1">
                  <span className="font-medium text-xs text-zinc-100 truncate">
                    {plan.strategyName}
                  </span>
                  <span
                    className={`text-[11px] font-mono shrink-0 ${
                      plan.isSelectedBest
                        ? 'text-emerald-400 font-semibold'
                        : 'text-zinc-400'
                    }`}
                  >
                    {plan.costBreakdown.totalCostScore}
                  </span>
                </div>

                <div className="w-full h-1 bg-white/[0.06] rounded-full overflow-hidden">
                  <div
                    className={`h-full rounded-full ${
                      plan.isSelectedBest ? 'bg-emerald-400' : 'bg-amber-400'
                    }`}
                    style={{ width: `${costRatio}%` }}
                  />
                </div>

                <div className="flex items-center justify-between text-[10px] font-mono text-zinc-500">
                  <span>
                    {plan.dag.length}{' '}
                    {pluralizeRu(plan.dag.length, 'узел', 'узла', 'узлов')}
                  </span>
                  <span>~{plan.costBreakdown.estimatedTimeMs} мс</span>
                  <span>BSP {plan.costBreakdown.bspSplitDepth}</span>
                </div>
              </button>
            );
          })}
        </div>
      </section>

      {/* Applied Algebraic Rewrite Rules */}
      {activePlan.appliedRules.length > 0 && (
        <section className="pt-3 border-t border-white/[0.06] space-y-2">
          <div className="flex items-center justify-between text-xs font-medium text-zinc-300">
            <span>Правила ({activePlan.appliedRules.length})</span>
            <GitMerge className="w-3.5 h-3.5 text-emerald-400" />
          </div>

          <div className="space-y-1.5">
            {activePlan.appliedRules.map((rule, idx) => (
              <div
                key={`${rule.ruleId}_${idx}`}
                className="bg-white/[0.025] rounded-lg p-2.5 space-y-1"
              >
                <div className="flex items-center justify-between gap-1">
                  <span className="text-[11px] font-medium text-[#38bdf8]">
                    {rule.title}
                  </span>
                  <span className="text-[10px] font-mono text-emerald-400 shrink-0">
                    −{rule.costSaved}
                  </span>
                </div>
                <p className="text-[11px] text-zinc-400 leading-snug">
                  {rule.description}
                </p>
              </div>
            ))}
          </div>
        </section>
      )}

      {/* Execution Plan Tree */}
      <section className="pt-3 border-t border-white/[0.06] space-y-1.5">
        <div className="flex items-center justify-between text-xs font-medium text-zinc-300">
          <span>Дерево выполнения</span>
          <Terminal className="w-3.5 h-3.5 text-zinc-500" />
        </div>
        <pre className="bg-[#0f1013] border border-white/[0.07] rounded-lg p-2.5 text-[10px] font-mono text-zinc-300 overflow-x-auto leading-relaxed">
          {activePlan.explainTree.join('\n')}
        </pre>
      </section>
    </div>
  );
};
