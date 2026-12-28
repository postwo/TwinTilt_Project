import type { RunRecord } from '../src/domain/history';

export const record = (over: Partial<RunRecord>): RunRecord => ({
  id: 'r', name: 'r', group: '기본', algo: 'mappo', seed: 0, stage: 1, envVersion: 1,
  startedAt: 1, durationSec: 100, steps: 100, totalSteps: 100, success: 1, lengthSec: 1,
  curve: [[50, 0.5, 2], [100, 1, 1]], evals: [{ step: 100, success: 1, timeSec: 0.9 }],
  smoothCoef: 0.01, gitRev: 'abcdef1234', status: 'done', playable: false, ...over,
});
