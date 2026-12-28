export type RealAction = 'start' | 'placed' | 'ball' | 'anyway' | 'stop' | 'lower';

/**
 * home: 두 팔을 초기 자세로 보내고 그리퍼 열기, place: 판을 놓기를 기다림, grip: 판을 잡고 들기, hold: 다 풀고 판을 든 채 기다림, lower: 판을 내리고 놓기.
 * 나머지는 run_real이 도는 동안이다. prepare: 연결·영점·수평 맞추기, ball: 공을 놓기를 기다림, far: 공이 출발점에서 멀어 다시 물음,
 * run: 공을 확인하고 정책이 푸는 중, finish: 판을 처음 자세로 되돌리는 중
 */
export type RealPhase = 'home' | 'place' | 'grip' | 'prepare' | 'ball' | 'far' | 'run' | 'finish' | 'hold' | 'lower' | 'done' | 'fail';

/** /api/real이 주는 형식 (dashboard/server/realApi.js). */
export interface RealState {
  /** 알고리즘 → 쓸 수 없는 까닭 */
  policies: Record<string, { error: string | null }>;
  maxEpisodes: number;
  /** 이 화면에서 시작할 수 없는 까닭 */
  error?: string;
  /** 마지막으로 시작한 실행. 없으면 null */
  session: {
    algo: string;
    episodes: number;
    episode: number;
    phase: RealPhase;
    /** 정지를 눌러 끝내는 중 */
    stopping: boolean;
    /** 판을 잡고 있는지 */
    held: boolean;
    results: { outcome: string; sec: number }[];
    warnings: string[];
    error: string | null;
    /** 로봇 프로그램이 쓴 마지막 몇 줄 */
    log: string[];
  } | null;
}

export const PHASE_TEXT: Record<RealPhase, string> = {
  home: '두 팔이 초기 자세로 갑니다. 한 팔씩 움직이고, 도착하면 그리퍼를 엽니다. 가까이 가지 마세요',
  place: '판을 받침에 올려 손잡이를 두 그리퍼 사이에 놓고, 손을 뺀 뒤 누르세요',
  grip: '판을 잡고 들어 올립니다. 손을 대지 마세요',
  prepare: '준비 중입니다. 판이 천천히 움직입니다. 판과 공을 건드리지 마세요',
  ball: '공을 출발점에 놓고, 손을 뺀 뒤 누르세요',
  far: '공이 출발점에서 멉니다. 다시 놓거나 그 자리에서 시작하세요',
  run: '로봇이 움직입니다. 공이 멈춘 것을 확인하면 바로 풀기 시작합니다',
  finish: '판을 처음 자세로 되돌리는 중입니다',
  hold: '정한 횟수를 마쳤습니다. 공을 꺼내고, 손을 뺀 뒤 누르세요',
  lower: '판을 받침에 내려놓고 그리퍼를 엽니다. 손을 대지 마세요',
  done: '끝났습니다',
  fail: '이상이 있어 끝났습니다. 원인을 먼저 확인하세요',
};

export const isActive = (phase?: RealPhase) => phase !== undefined && phase !== 'done' && phase !== 'fail';
export const isSuccess = (outcome: string) => outcome === 'success' || outcome === 'success_lost';
const OUTCOMES: Record<string, string> = { success: '성공', success_lost: '성공', lost: '공 놓침', timeout: '시간 초과', interrupted: '멈춤', running: '이상으로 멈춤' };
export const outcomeText = (outcome: string) => OUTCOMES[outcome] ?? outcome;

/**
 * 실물 실행 때문에 로봇 신호가 비어 있을 때의 안내. 다른 까닭으로 신호가 없으면 null.
 * 로봇은 연결을 하나만 받아, 프로그램을 바꾸는 동안과 다 끝난 뒤에는 신호가 없는 것이 정상이다.
 */
export function signalGapNotice(session: RealState['session'] | undefined): { title: string; body: string } | null {
  if (!session) return null;
  if (session.phase === 'done') return { title: '동작이 끝났습니다', body: '로봇 연결을 끊었습니다. 지금 그림은 마지막으로 받은 모습입니다.' };
  if (session.phase === 'fail') return { title: '이상이 있어 멈췄습니다', body: '아래 실물 실행에서 원인을 확인하세요. 지금 그림은 마지막으로 받은 모습입니다.' };
  return { title: '다음 동작을 준비하는 중', body: '로봇에 다시 연결하고 있습니다. 곧 움직일 수 있으니 손을 대지 마세요. 지금 그림은 마지막으로 받은 모습입니다.' };
}
