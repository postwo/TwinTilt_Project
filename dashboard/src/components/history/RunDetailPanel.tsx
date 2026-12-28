import type { TrainingRun } from '../../domain/TrainingRun';
import { millions, percent } from '../../format';
import { Panel } from '../Panel';
import { StatGrid } from '../Values';
import { runFields } from './runFields';
import { StatusChip } from './StatusChip';

export function RunDetailPanel({ run }: { run: TrainingRun }) {
  const fields = runFields(run);
  return (
    <Panel label="선택한 실행" className="detail">
      <div className="panel-head center">
        <div className="stack">
          <span className="muted small">선택한 실행</span>
          <span className="mono run-name">{run.name}</span>
        </div>
        <StatusChip status={run.record.status} />
      </div>
      <StatGrid
        className="compact"
        stats={[
          { label: '커리큘럼', value: fields.stage },
          { label: '시작', value: fields.date, tone: 'mono' },
          { label: '환경 스텝', value: fields.steps, tone: 'mono' },
          { label: '학습 시간', value: fields.duration, tone: 'mono' },
          { label: '마지막 학습 성공률', value: fields.success, tone: 'mono accent' },
          { label: '평균 에피소드 길이', value: fields.length, tone: 'mono violet' },
        ]}
      />
      {run.record.playable && (
        <a className="action" href={`index.html?source=sim&run=${encodeURIComponent(run.id)}`}>시뮬레이션에서 보기</a>
      )}
      <div className="checkpoints">
        <span className="muted small">주기 평가</span>
        {run.record.evals.length === 0 && <span className="muted small">아직 없음</span>}
        {run.record.evals.slice(-5).reverse().map((evaluation) => (
          <div key={evaluation.step} className="checkpoint mono small">
            <span>step {millions(evaluation.step)}</span>
            <span className="muted">
              성공률 {percent(evaluation.success)}
              {evaluation.timeSec !== null && ` · ${evaluation.timeSec.toFixed(2)} s`}
            </span>
          </div>
        ))}
      </div>
    </Panel>
  );
}
