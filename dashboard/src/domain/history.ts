/** /api/history가 주는 형식 (scripts/sync_dashboard_history.py). 시각은 epoch 초. */
export interface Evaluation {
  step: number;
  success: number;
  timeSec: number | null;
}

export interface RunRecord {
  id: string;
  name: string;
  group: string;
  algo: string;
  seed: number | null;
  stage: number | null;
  envVersion: number | null;
  startedAt: number | null;
  /** 이어서 학습한 실행은 쉬는 시간이 섞여 null */
  durationSec: number | null;
  steps: number;
  totalSteps: number | null;
  /** 마지막 학습 성공률 [0, 1] */
  success: number | null;
  lengthSec: number | null;
  /** [step, 성공률, 에피소드 길이(s)] */
  curve: [number, number, number][];
  evals: Evaluation[];
  smoothCoef: number | null;
  gitRev: string | null;
  status: 'run' | 'done' | 'stop';
  /** 시뮬레이션 화면에서 볼 수 있는 best 정책이 이 PC에 있는지 */
  playable: boolean;
}

export interface ConfigChange {
  startedAt: number | null;
  name: string;
  detail: string;
}

export interface HistoryData {
  generatedAt: number;
  runs: RunRecord[];
  changes: ConfigChange[];
  /** 새 기록을 읽지 못해 보관본만 준 경우 */
  error: string | null;
}
