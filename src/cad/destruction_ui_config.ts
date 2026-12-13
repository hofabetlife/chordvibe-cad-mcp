import type {
  DestructionCache,
  DestructionScenarioMode,
  DestructionSimConfig,
} from '../types/cad';

export const DEFAULT_DESTRUCTION_CONFIG: DestructionSimConfig = {
  scenarioMode: 'counter_clash',
  durationSec: 2.5,
  fps: 60,
  motorRpmLeft: 120,
  motorRpmRight: 120,
  impactTorqueNm: 185,
  brittleness: 0.68,
  shardCountPerPart: 24,
  gravityY: -9.81,
  restitution: 0.42,
  seed: 4217,
};

export function getPresetDestructionConfig(
  mode: DestructionScenarioMode
): DestructionSimConfig {
  switch (mode) {
    case 'counter_clash':
      return {
        ...DEFAULT_DESTRUCTION_CONFIG,
        scenarioMode: 'counter_clash',
        motorRpmLeft: 120,
        motorRpmRight: 120,
        impactTorqueNm: 185,
        brittleness: 0.68,
        shardCountPerPart: 24,
        durationSec: 2.5,
      };
    case 'torque_overload':
      return {
        ...DEFAULT_DESTRUCTION_CONFIG,
        scenarioMode: 'torque_overload',
        motorRpmLeft: 180,
        motorRpmRight: -120,
        impactTorqueNm: 260,
        brittleness: 0.58,
        shardCountPerPart: 28,
        durationSec: 2.8,
      };
    case 'impact_crush':
      return {
        ...DEFAULT_DESTRUCTION_CONFIG,
        scenarioMode: 'impact_crush',
        motorRpmLeft: 35,
        motorRpmRight: 0,
        impactTorqueNm: 310,
        brittleness: 0.78,
        shardCountPerPart: 30,
        durationSec: 2.4,
      };
  }
}

export function formatCacheBytes(bytes: number): string {
  if (bytes < 1024) return `${bytes} Б`;
  if (bytes < 1024 * 1024) return `${(bytes / 1024).toFixed(1)} КБ`;
  return `${(bytes / (1024 * 1024)).toFixed(2)} МБ`;
}

export function exportDestructionCacheSummaryJson(
  cache: DestructionCache
): string {
  return JSON.stringify(
    {
      id: cache.id,
      createdAt: cache.createdAt,
      config: cache.config,
      fps: cache.fps,
      totalFrames: cache.totalFrames,
      durationSec: cache.durationSec,
      bakeTimeMs: cache.bakeTimeMs,
      cacheBytes: cache.cacheBytes,
      shardsCount: cache.shards.length,
      maxStressOverallMPa: cache.maxStressOverallMPa,
      events: cache.events,
      frameTelemetry: cache.frames.map((f) => ({
        frameIndex: f.frameIndex,
        timeSec: f.timeSec,
        metrics: f.metrics,
      })),
    },
    null,
    2
  );
}
