import { useState, type ReactNode } from 'react';
import { JOB_STATUS, newForm, SCOPES, SETTING_LABELS, toRequest, type Algo, type TrainAction, type TrainForm, type TrainJob, type TrainState } from '../../domain/train';
import { duration, millions, percent } from '../../format';
import { Panel } from '../Panel';
import { ProgressBar } from '../ProgressBar';
import { SegmentedControl } from '../SegmentedControl';

export interface TrainPanelProps {
  state: TrainState | null;
  /** 마지막 버튼이 실패한 까닭 */
  error: string | null;
  /** 버튼을 누른 뒤 답을 기다리는 중 */
  busy: boolean;
  send: (action: TrainAction, request?: object) => void;
  /** 시뮬레이션 화면이 따라가고 있는 실행 */
  following: string | null;
  onFollow: (run: string) => void;
}

const ALGOS = { ppo: { label: 'PPO' }, mappo: { label: 'MAPPO' } };

/** 설정을 바꿔 새로 학습한다. configs/의 파일은 바뀌지 않는다. */
export function TrainPanel({ state, error, busy, send, following, onFollow }: TrainPanelProps) {
  const [form, setForm] = useState(newForm);
  const set = (part: Partial<TrainForm>) => setForm({ ...form, ...part });
  if (!state) return <Panel title="새 학습"><p className="muted small">학습 설정을 읽는 중입니다.</p></Panel>;
  const { defaults, job } = state;
  const running = job?.status === 'run';
  const numbers = (group: 'settings' | 'reward', base: Record<string, number>) =>
    Object.entries(base).map(([key, value]) => (
      <Field key={key} label={SETTING_LABELS[key] ?? key}>
        <input
          inputMode="decimal"
          placeholder={String(value)}
          value={form[group][key] ?? ''}
          onChange={(event) => set({ [group]: { ...form[group], [key]: event.target.value } })}
        />
      </Field>
    ));
  return (
    <Panel title="새 학습" aside="시작하면 위 화면이 학습을 따라감 · 한 번에 하나">
      <form
        className="train-form"
        onSubmit={(event) => {
          event.preventDefault();
          send('start', toRequest(form));
        }}
      >
        <div className="train-fields">
          <Field label="방식" group>
            <SegmentedControl<Algo> label="방식" options={ALGOS} value={form.algo} onPick={(algo) => set({ algo, settings: {} })} />
          </Field>
          <Field label="이름 (dash- 뒤)">
            <input value={form.name} onChange={(event) => set({ name: event.target.value })} />
          </Field>
          <Field label="학습 범위">
            <select value={form.scope} onChange={(event) => set({ scope: event.target.value })}>
              {Object.entries(SCOPES).map(([key, label]) => <option key={key} value={key}>{label}</option>)}
            </select>
          </Field>
          <Field label="총 스텝">
            <input inputMode="numeric" value={form.totalSteps} onChange={(event) => set({ totalSteps: event.target.value })} />
          </Field>
          <Field label="시드">
            <input inputMode="numeric" value={form.seed} onChange={(event) => set({ seed: event.target.value })} />
          </Field>
          <label className="train-check">
            <input type="checkbox" checked={form.randomize} onChange={(event) => set({ randomize: event.target.checked })} />
            도메인 랜덤화
          </label>
        </div>
        <details>
          <summary>고급 설정 (비워 두면 기본값)</summary>
          <div className="train-fields">
            {numbers('settings', defaults.algos[form.algo])}
            {numbers('reward', defaults.reward)}
          </div>
          <p className="muted small">보상이나 학습 설정을 바꾼 정책은 기존 PPO·MAPPO 비교에 섞지 않습니다.</p>
        </details>
        <div className="train-buttons">
          <button type="submit" className="action primary" disabled={busy || running}>학습 시작</button>
          <button type="button" className="action" disabled={busy || !running} onClick={() => send('stop')}>중지</button>
          <button type="button" className="action" disabled={busy || !job?.resumable} onClick={() => send('resume')}>이어서 학습</button>
          {job && running && (
            <button type="button" className="action" disabled={following === job.run} onClick={() => onFollow(job.run)}>
              {following === job.run ? '따라가는 중' : '학습 따라가기'}
            </button>
          )}
          {error && <span className="error small-text" role="alert">{error}</span>}
        </div>
      </form>
      {job && <JobProgress job={job} />}
    </Panel>
  );
}

function JobProgress({ job }: { job: TrainJob }) {
  return (
    <div className="train-job">
      <div className="panel-head">
        <span className="mono small-text">{job.run}</span>
        <span className="small-text">
          {job.evaluating ? '평가 중' : JOB_STATUS[job.status]} · {millions(job.step)} / {millions(job.totalSteps)}
          {job.success !== null && ` · 학습 성공률 ${percent(job.success)}`}
          {job.leftSec !== null && !job.evaluating && ` · 약 ${duration(job.leftSec)} 남음`}
        </span>
      </div>
      <ProgressBar label="학습 진행" value={Math.min(job.step, job.totalSteps)} max={job.totalSteps} tone="accent" />
      {job.changed.length > 0 && <p className="small-text warn">기본값에서 바꾼 설정: {job.changed.join(', ')}</p>}
      {job.error && <p className="small-text error">{job.error}</p>}
    </div>
  );
}

/** group: 안에 버튼이 여러 개라 label로 묶을 수 없는 칸 */
function Field({ label, group = false, children }: { label: string; group?: boolean; children: ReactNode }) {
  const Tag = group ? 'div' : 'label';
  return (
    <Tag className="train-field">
      <span className="muted small">{label}</span>
      {children}
    </Tag>
  );
}
