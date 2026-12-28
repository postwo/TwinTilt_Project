import { useState } from 'react';
import { isActive, isSuccess, outcomeText, PHASE_TEXT, type RealAction, type RealState } from '../../domain/real';
import { policyLabel } from '../../domain/sim';
import { Panel } from '../Panel';

export interface RealControlsProps {
  state: RealState | null;
  /** 대시보드 서버가 답하는지 */
  online: boolean;
  /** 마지막 버튼이 실패한 까닭 */
  error: string | null;
  busy: boolean;
  send: (action: RealAction, request?: object) => void;
}

/** 실물 로봇에서 정책을 시작하고 멈춘다. 로봇에 명령을 보내는 것은 plate_ctl과 run_real이다. */
export function RealControls({ state, online, error, busy, send }: RealControlsProps) {
  const [confirmed, setConfirmed] = useState(false);
  const [episodes, setEpisodes] = useState('1');
  if (!state) return <Panel title="실물 실행"><p className="muted small">실행 상태를 읽는 중입니다.</p></Panel>;
  if (state.error) return <Panel title="실물 실행"><p className="muted small">{state.error}</p></Panel>;
  const { session, policies } = state;
  const active = isActive(session?.phase);
  const phase = session?.stopping ? null : session?.phase;
  const start = (algo: string) => {
    send('start', { algo, episodes: Number(episodes), confirmed });
    setConfirmed(false); // 시작할 때마다 다시 확인한다
  };
  return (
    <Panel title="실물 실행" aside="실제 로봇이 움직임 · 관문 3과 같은 정책과 설정">
      {!active && (
        <>
          <label className="train-check">
            <input type="checkbox" checked={confirmed} onChange={(event) => setConfirmed(event.target.checked)} />
            두 팔이 움직일 자리에 판과 사람이 없고, 비상정지 버튼을 잡은 사람이 있습니다 (두 팔이 이미 초기 자세면 판은 받침에 두어도 됩니다)
          </label>
          <div className="replay-row">
            <label className="real-episodes">
              <span className="muted small">횟수</span>
              <input type="number" min={1} max={state.maxEpisodes} value={episodes} onChange={(event) => setEpisodes(event.target.value)} />
            </label>
            {Object.entries(policies).map(([algo, policy]) => (
              <button key={algo} type="button" className="play" disabled={!online || busy || !confirmed || policy.error !== null} title={policy.error ?? undefined} onClick={() => start(algo)}>
                {policyLabel(algo)} 실물 시작
              </button>
            ))}
          </div>
        </>
      )}
      {session && (
        <>
          <p className={session.phase === 'fail' ? 'error' : undefined} role="status">
            <strong>{policyLabel(session.algo)}{active && session.episode > 0 && ` · ${session.episode} / ${session.episodes}판`}</strong> · {PHASE_TEXT[session.phase]}{session.stopping && ' · 정지를 눌러 끝내는 중입니다'}
          </p>
          {session.warnings.map((line) => <p key={line} className="small-text warn">{line}</p>)}
        </>
      )}
      {active && (
        <div className="replay-row">
          {phase === 'place' && (
            <button type="button" className="action primary" disabled={!online || busy} onClick={() => send('placed')}>판 놓았음 · 잡고 들기</button>
          )}
          {(phase === 'ball' || phase === 'far') && (
            <button type="button" className="action primary" disabled={!online || busy} onClick={() => send('ball')}>공 놓았음 · 이 판 시작</button>
          )}
          {phase === 'far' && (
            <button type="button" className="action" disabled={!online || busy} onClick={() => send('anyway')}>지금 자리에서 시작</button>
          )}
          {(phase === 'hold' || ((phase === 'ball' || phase === 'far') && session!.results.length > 0)) && (
            <button type="button" className={phase === 'hold' ? 'action primary' : 'action'} disabled={!online || busy} onClick={() => send('lower')}>미로판 내려놓고 그리퍼 열기</button>
          )}
          <button type="button" className="action real-stop" disabled={session?.stopping || session?.phase === 'lower'} onClick={() => send('stop')}>정지</button>
          <span className="small-text">
            {session && ['ball', 'far', 'run', 'place', 'hold'].includes(session.phase) ? '정지하면 판을 내려놓고 끝냅니다.' : '정지를 눌러도 지금 하는 동작은 마칩니다.'} 급하면 비상정지를 누르세요
          </span>
        </div>
      )}
      {session?.error && <p className="small-text error">{session.error}</p>}
      {session?.phase === 'fail' && session.held && (
        <div className="replay-row">
          <button type="button" className="action" disabled={!online || busy} onClick={() => send('lower')}>확인했음 · 판 내려놓기</button>
          <span className="small-text warn">판을 잡은 채 멈춰 있을 수 있습니다. 로봇과 판을 직접 확인한 뒤 누르세요. 판이 기울어 있으면 움직이지 않습니다</span>
        </div>
      )}
      {session && session.results.length > 0 && (
        <p className="mono small-text">
          성공 {session.results.filter((result) => isSuccess(result.outcome)).length} / {session.results.length}판 · {session.results.map((result) => `${outcomeText(result.outcome)} ${result.sec.toFixed(1)}초`).join(', ')}
        </p>
      )}
      {session && (
        <details className="real-log">
          <summary>로봇 프로그램 출력</summary>
          <pre className="mono small-text">{session.log.join('\n')}</pre>
        </details>
      )}
      {Object.entries(policies).map(([algo, policy]) => policy.error && <p key={algo} className="small-text warn">{policyLabel(algo)}: {policy.error}</p>)}
      {error && <p className="small-text error" role="alert">{error}</p>}
      {!online && <p className="small-text error" role="alert">대시보드 서버가 답하지 않습니다. 로봇을 멈춰야 하면 비상정지를 누르세요</p>}
    </Panel>
  );
}
