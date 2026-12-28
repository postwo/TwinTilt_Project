import { policyLabel, type SimState } from '../../domain/sim';
import { Panel } from '../Panel';

interface SimControlsProps {
  state: SimState;
  online: boolean;
  /** 브리지의 /control에 보낼 값 */
  onControl: (query: Record<string, string>) => void;
}

/** 시뮬레이션에서 돌릴 정책을 시작하고 멈춘다. 실물 로봇에는 아무것도 보내지 않는다. */
export function SimControls({ state: { episodes, successes, play }, online, onControl }: SimControlsProps) {
  const policies = Object.entries(play.policies);
  return (
    <Panel title="정책 실행" aside="시뮬레이션 · 실물 로봇은 움직이지 않음">
      <div className="replay-row">
        {policies.map(([algo, { run, error }]) => (
          <button
            key={algo}
            type="button"
            className="play"
            aria-pressed={play.running && play.algo === algo}
            disabled={!online || !run}
            title={error ?? run}
            onClick={() => onControl({ start: algo })}
          >
            {policyLabel(algo)} {play.running && play.algo === algo ? '다시 시작' : '시작'}
          </button>
        ))}
        <button type="button" className="play" disabled={!online || !play.running} onClick={() => onControl({ stop: '1' })}>
          정지
        </button>
        <span className="mono small-text">
          {play.algo
            ? `${policyLabel(play.algo)} ${play.running ? '실행 중' : '멈춤'} · 성공 ${successes} / ${episodes}판 · 직전 판 ${play.lastSec === null ? '–' : `${play.lastSec.toFixed(1)}초`}`
            : '시작 버튼을 누르면 공을 출발점에 놓고 시작합니다'}
        </span>
      </div>
      {policies.map(([algo, { error }]) => error && (
        <p key={algo} className="small-text warn">{policyLabel(algo)}: {error}</p>
      ))}
    </Panel>
  );
}
