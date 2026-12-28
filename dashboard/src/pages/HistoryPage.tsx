import { useMemo, useState } from 'react';
import { AppHeader } from '../components/AppHeader';
import { ChangeLogPanel } from '../components/history/ChangeLogPanel';
import { CurvesPanel } from '../components/history/CurvesPanel';
import { RunDetailPanel } from '../components/history/RunDetailPanel';
import { RunTablePanel } from '../components/history/RunTablePanel';
import { SummaryCards } from '../components/history/SummaryCards';
import type { HistoryData } from '../domain/history';
import { RunRepository } from '../domain/RunRepository';
import { dateTime } from '../format';

/** 강화학습 기록 페이지. 선택한 실행이 바뀌면 관련 부품이 함께 바뀐다. */
export function HistoryPage({ data, error }: { data: HistoryData | null; error: string | null }) {
  const [id, setId] = useState<string | null>(null);
  const repository = useMemo(() => new RunRepository(data?.runs ?? []), [data]);
  const selected = repository.find(id);
  return (
    <>
      <AppHeader current="history.html" />
      <main className="history">
        <div className="title-row">
          <div className="stack">
            <h1>강화학습 기록</h1>
            <p className="muted">학습 실행마다 성공률, 에피소드 길이, 평가 결과, 설정 변경을 모아 봅니다. 새 학습은 시뮬레이션 화면에서 시작합니다.</p>
          </div>
          {data && <span className="data-badge">TensorBoard 기록 · {dateTime(data.generatedAt)} 갱신</span>}
        </div>
        {error && <p className="error small" role="alert">새 기록을 읽지 못했습니다: {error}</p>}
        {!selected ? (
          <p className="muted">
            {data ? 'runs/에 학습 기록이 없습니다.' : '학습 기록을 읽는 중입니다. 처음에는 1~2분 걸릴 수 있습니다.'}
          </p>
        ) : (
          <>
            <SummaryCards repository={repository} />
            <div className="history-row">
              <CurvesPanel repository={repository} selected={selected} />
              <RunDetailPanel run={selected} />
            </div>
            <RunTablePanel repository={repository} selected={selected} onPick={setId} />
            <ChangeLogPanel changes={data?.changes ?? []} />
          </>
        )}
      </main>
    </>
  );
}
