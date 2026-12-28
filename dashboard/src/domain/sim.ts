import { EMPTY_STATE, type MujocoState } from './mujoco';

/** 시작 버튼 하나. 정책을 불러왔으면 run, 못 불러왔으면 error가 있다. */
export interface SimPolicy {
  run?: string;
  error?: string;
}

/** /api/mujoco/state가 주는 형식 (scripts/mujoco_bridge.py의 PolicySource). */
export interface SimState extends MujocoState {
  play: {
    /** 마지막으로 시작한 정책. 아직 시작하지 않았으면 null */
    algo: string | null;
    running: boolean;
    /** 따라가고 있는 학습. step이 null이면 첫 정책을 기다리는 중 */
    training: { run: string; step: number | null; level: string | null } | null;
    /** 마지막으로 끝난 판의 시간 [s] */
    lastSec: number | null;
    /** 정책 행동에 곱한 크기 */
    actionScale: number | null;
    /** 알고리즘(또는 학습 기록에서 고른 실행의 경로) → 정책 */
    policies: Record<string, SimPolicy>;
  };
}

/** ppo → PPO, ppo/env-v3/test_s0 → test_s0 */
export const policyLabel = (key: string) => (key.includes('/') ? key.slice(key.lastIndexOf('/') + 1) : key.toUpperCase());

export const EMPTY_SIM: SimState = {
  ...EMPTY_STATE,
  play: { algo: null, running: false, training: null, lastSec: null, actionScale: null, policies: {} },
};
