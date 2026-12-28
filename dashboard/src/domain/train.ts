/** /api/train이 주는 형식 (scripts/train_job.py). */
export type Algo = 'ppo' | 'mappo';

export interface TrainDefaults {
  /** 알고리즘 → configs/<algo>.yaml의 지금 값 */
  algos: Record<Algo, Record<string, number>>;
  totalSteps: Record<Algo, number>;
  /** configs/reward.yaml의 지금 값 */
  reward: Record<string, number>;
}

export interface TrainJob {
  /** runs/ 아래 실행 경로 */
  run: string;
  status: 'run' | 'done' | 'stop' | 'fail';
  step: number;
  totalSteps: number;
  /** 최근 학습 성공률 [0, 1] */
  success: number | null;
  /** 학습을 잠시 멈추고 정책을 평가하는 중. 덜 배운 정책은 1분 넘게 걸릴 수 있다 */
  evaluating: boolean;
  /** 평가 시간을 뺀 남은 시간 */
  leftSec: number | null;
  /** 기본값에서 바꾼 설정 */
  changed: string[];
  resumable: boolean;
  error: string | null;
}

export interface TrainState {
  defaults: TrainDefaults;
  /** 대시보드에서 마지막으로 시작한 학습 */
  job: TrainJob | null;
}

export type TrainAction = 'start' | 'stop' | 'resume';

export const SCOPES = {
  curriculum: '커리큘럼 (1→4단계)',
  1: '1단계 · 빈 판',
  2: '2단계 · 벽 하나',
  3: '3단계 · 실제 미로',
};

export const JOB_STATUS: Record<TrainJob['status'], string> = { run: '학습 중', done: '완료', stop: '중지함', fail: '오류로 끝남' };

export const SETTING_LABELS: Record<string, string> = {
  lr: '학습률',
  ent_coef: '엔트로피 계수',
  action_bound_coef: '행동 범위 감점',
  progress_coef_per_m: '전진 보상 (1 m당)',
  smooth_coef: '부드러움 감점',
  time_penalty: '시간 감점 (스텝당)',
  success_reward: '성공 보상',
  timeout_penalty: '시간 초과 감점',
};

/** 화면의 입력칸. 숫자도 적는 중에는 글자로 둔다. */
export interface TrainForm {
  algo: Algo;
  name: string;
  seed: string;
  totalSteps: string;
  scope: string;
  randomize: boolean;
  /** 기본값에서 고친 항목만 */
  settings: Record<string, string>;
  reward: Record<string, string>;
}

export const newForm = (now = new Date()): TrainForm => {
  const two = (n: number) => String(n).padStart(2, '0');
  const name = `${two(now.getMonth() + 1)}${two(now.getDate())}-${two(now.getHours())}${two(now.getMinutes())}`;
  return { algo: 'ppo', name, seed: '0', totalSteps: '3000000', scope: 'curriculum', randomize: true, settings: {}, reward: {} };
};

/** 빈칸은 기본값으로 본다. 숫자가 아닌 값은 null로 보내 서버가 까닭과 함께 거절하게 한다. */
export function toRequest(form: TrainForm) {
  const number = (text: string) => (text.trim() === '' ? NaN : Number(text));
  const filled = (values: Record<string, string>) =>
    Object.fromEntries(Object.entries(values).filter(([, text]) => text.trim() !== '').map(([key, text]) => [key, number(text)]));
  return {
    ...form,
    seed: number(form.seed),
    totalSteps: number(form.totalSteps),
    settings: filled(form.settings),
    reward: filled(form.reward),
  };
}
