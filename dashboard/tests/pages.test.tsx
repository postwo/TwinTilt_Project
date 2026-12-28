import { renderToStaticMarkup } from 'react-dom/server';
import { describe, expect, it } from 'vitest';
import { LiveOptions } from '../src/domain/LiveOptions';
import { MockTwinSource } from '../src/domain/MockTwinSource';
import { HistoryPage } from '../src/pages/HistoryPage';
import { LivePage } from '../src/pages/LivePage';
import { MujocoLivePage } from '../src/pages/MujocoLivePage';
import { RealTwinPage } from '../src/pages/RealTwinPage';
import { ReplayPage } from '../src/pages/ReplayPage';
import { EMPTY_SIM, type SimState } from '../src/domain/sim';
import { EMPTY_LIVE, type LiveState } from '../src/domain/live';
import { EMPTY_REPLAY } from '../src/domain/replay';
import { RealControls, type RealControlsProps } from '../src/components/live/RealControls';
import { TrainPanel, type TrainPanelProps } from '../src/components/live/TrainPanel';
import type { RealPhase } from '../src/domain/real';
import type { TrainJob } from '../src/domain/train';
import { record } from './fixtures';

const live = (search: string) =>
  renderToStaticMarkup(<LivePage options={new LiveOptions(search)} source={new MockTwinSource()} />);

const training: TrainPanelProps = { state: null, error: null, busy: false, send: () => {}, following: null, onFollow: () => {} };
const robot: RealControlsProps = { state: { policies: { ppo: { error: null } }, maxEpisodes: 20, session: null }, online: true, error: null, busy: false, send: () => {} };
const sessionAt = (phase: RealPhase) => ({ algo: 'ppo', episodes: 3, episode: 1, phase, stopping: false, held: phase === 'fail', results: [], warnings: [], error: null, log: [] });
const defaults = {
  algos: { ppo: { lr: 0.0003 }, mappo: { lr: 0.0003 } },
  totalSteps: { ppo: 5_000_000, mappo: 5_000_000 },
  reward: { smooth_coef: 0.01 },
};
const job: TrainJob = {
  run: 'ppo/env-v3/dash-a_s0', status: 'run', step: 1_000_000, totalSteps: 3_000_000, success: 0.9,
  leftSec: 1200, evaluating: false, changed: ['lr 0.0003 → 0.001'], resumable: false, error: null,
};

describe('pages', () => {
  it('mirror 연결 상태에는 오차 패널과 끊김 안내가 없다', () => {
    const html = live('');
    expect(html).not.toContain('Sim2Real');
    expect(html).not.toContain('마지막 프레임');
  });

  it('shadow와 연결 끊김 상태를 보여 준다', () => {
    const html = live('?mode=shadow&conn=disconnected');
    expect(html).toContain('Sim2Real 오차');
    expect(html).toContain('마지막 프레임을 보여 주는 중');
  });

  it('학습 기록은 가장 최근 실행을 고른다', () => {
    const data = { generatedAt: 0, changes: [], error: null, runs: [record({ id: 'a', name: 'run-a' })] };
    const html = renderToStaticMarkup(<HistoryPage data={data} error={null} />);
    expect(html).toContain('run-a');
    expect(html).toContain('주기 평가');
  });

  it('새 학습은 도는 동안 중지만, 멈춘 뒤에는 이어서 학습할 수 있다', () => {
    const panel = (over: Partial<TrainJob> | null) =>
      renderToStaticMarkup(<TrainPanel {...training} state={{ defaults, job: over && { ...job, ...over } }} />).replaceAll('<!-- -->', '');
    const enabled = (html: string) =>
      ['학습 시작', '중지', '이어서 학습'].filter((text) => !new RegExp(`<button[^>]*disabled=""[^>]*>${text}</button>`).test(html));
    expect(enabled(panel(null))).toEqual(['학습 시작']);
    const running = panel({});
    expect(enabled(running)).toEqual(['중지']);
    expect(running).toContain('학습 따라가기');
    expect(running).toContain('학습 중 · 1.00M / 3.00M · 학습 성공률 90% · 약 20분 남음');
    expect(running).toContain('lr 0.0003 → 0.001');
    expect(running).toContain('placeholder="0.01"');
    expect(panel({ evaluating: true })).toContain('평가 중 · 1.00M / 3.00M · 학습 성공률 90%<');
    expect(enabled(panel({ status: 'stop', resumable: true }))).toEqual(['학습 시작', '이어서 학습']);
    expect(panel({ status: 'fail', error: '메모리 부족' })).toContain('메모리 부족');
  });

  it('best 정책이 있는 실행만 시뮬레이션으로 이어진다', () => {
    const page = (playable: boolean) =>
      renderToStaticMarkup(
        <HistoryPage data={{ generatedAt: 0, changes: [], error: null, runs: [record({ id: 'ppo/env-v3/a_s0', playable })] }} error={null} />,
      );
    expect(page(true)).toContain('run=ppo%2Fenv-v3%2Fa_s0');
    expect(page(false)).not.toContain('시뮬레이션에서 보기');
  });

  it('기록이 없거나 읽지 못하면 알려 준다', () => {
    expect(renderToStaticMarkup(<HistoryPage data={null} error={null} />)).toContain('읽는 중');
    expect(renderToStaticMarkup(<HistoryPage data={null} error="실패" />)).toContain('새 기록을 읽지 못했습니다');
  });

  it('MuJoCo 화면은 연결된 뒤에 영상을 받고, 끊기면 알려 준다', () => {
    const page = (online: boolean, error: string | null) =>
      renderToStaticMarkup(
        <MujocoLivePage options={new LiveOptions()} state={{ ...EMPTY_SIM, run: 'G1' }} online={online} error={error} onControl={() => {}} training={training} />,
      );
    expect(page(true, null)).toContain('api/mujoco/view.mjpg');
    expect(page(true, null)).toContain('api/mujoco/top.mjpg');
    expect(page(false, '실패')).not.toContain('mjpg');
    expect(page(false, '실패')).toContain('연결할 수 없습니다');
  });

  it('시뮬레이션은 불러온 정책만 시작할 수 있고, 실행 중일 때만 멈출 수 있다', () => {
    const page = (play: Partial<SimState['play']>) =>
      renderToStaticMarkup(
        <MujocoLivePage
          options={new LiveOptions()}
          state={{ ...EMPTY_SIM, episodes: 3, successes: 2, play: { ...EMPTY_SIM.play, policies: { ppo: { run: 'ppo_s1' }, mappo: { error: '파일 없음' } }, ...play } }}
          online
          error={null}
          onControl={() => {}}
          training={training}
        />,
      ).replaceAll('<!-- -->', '');
    const disabled = (html: string, text: string) => new RegExp(`<button[^>]*disabled=""[^>]*>${text}</button>`).test(html);
    const waiting = page({});
    expect(waiting).toContain('PPO 시작');
    expect(disabled(waiting, 'PPO 시작')).toBe(false);
    expect(disabled(waiting, 'MAPPO 시작')).toBe(true);
    expect(waiting).toContain('MAPPO: 파일 없음');
    expect(disabled(waiting, '정지')).toBe(true);
    const running = page({ algo: 'ppo', running: true, lastSec: 8.5, actionScale: 0.45 });
    expect(running).toContain('PPO 다시 시작');
    expect(running).toContain('PPO 실행 중 · 성공 2 / 3판 · 직전 판 8.5초');
    expect(disabled(running, '정지')).toBe(false);
    const run = 'ppo/env-v3/dash-a_s0';
    expect(page({ training: { run, step: null, level: null } })).toContain('학습을 시작하는 중');
    const followed = page({ training: { run, step: 350_000, level: '2단계' } });
    expect(followed).toContain('학습 0.35M · 2단계');
    expect(followed).not.toContain('학습을 시작하는 중');
  });

  it('실물 시작은 확인 전에는 꺼져 있고, 공을 기다릴 때만 판을 시작할 수 있다', () => {
    const panel = (phase?: RealPhase, results: { outcome: string; sec: number }[] = []) => {
      const session = phase ? { ...sessionAt(phase), results } : null;
      return renderToStaticMarkup(<RealControls {...robot} state={{ ...robot.state!, session }} />);
    };
    expect(panel()).toMatch(/disabled=""[^>]*>PPO 실물 시작/);
    expect(panel('place')).toContain('잡고 들기');
    expect(panel('hold')).toContain('내려놓고 그리퍼 열기');
    expect(panel('ball')).not.toContain('내려놓고 그리퍼 열기');
    expect(panel('ball', [{ outcome: 'success', sec: 8 }])).toContain('내려놓고 그리퍼 열기');
    expect(panel('run', [{ outcome: 'success', sec: 8 }])).not.toContain('내려놓고 그리퍼 열기');
    expect(panel('fail')).toContain('판 내려놓기');
    expect(panel('done')).not.toContain('판 내려놓기');
    expect(panel('ball')).toContain('이 판 시작');
    expect(panel('ball')).not.toContain('지금 자리에서');
    expect(panel('far')).toContain('지금 자리에서');
    for (const phase of ['home', 'grip', 'prepare', 'run', 'finish', 'lower'] as const) {
      expect(panel(phase)).toContain('정지');
      expect(panel(phase)).not.toContain('이 판 시작');
      expect(panel(phase)).not.toContain('실물 시작');
    }
  });

  it('라이브 트윈은 신호가 없으면 알리고, 공은 보일 때만 위치를 적는다', () => {
    const page = (live: Partial<LiveState['live']>, phase?: RealPhase) =>
      renderToStaticMarkup(
        <RealTwinPage
          options={new LiveOptions()}
          state={{ ...EMPTY_LIVE, run: 'run_real', ball: { x: 12.3, y: 4 }, live: { ...EMPTY_LIVE.live, ...live } }}
          online
          error={null}
          robot={phase ? { ...robot, state: { ...robot.state!, session: sessionAt(phase) } } : robot}
        />,
      );
    const waiting = page({});
    expect(waiting).toContain('실물 로봇의 신호가 없습니다');
    expect(waiting).toContain('api/live/view.mjpg');
    // 카메라 신호가 없으면 MuJoCo 그림 위에 안내판을 띄우고, 기울기는 마지막 값을 적지 않는다
    expect(waiting).toContain('카메라 신호 없음');
    expect(waiting).toContain('api/live/top.mjpg');
    expect(waiting).toContain('Pitch 신호 없음');
    expect(waiting).not.toContain('정상');
    // 실물 실행이 프로그램을 바꾸는 동안과 끝난 뒤에는 신호가 없는 까닭을 적는다
    for (const [phase, title] of [['prepare', '다음 동작을 준비하는 중'], ['done', '동작이 끝났습니다'], ['fail', '이상이 있어 멈췄습니다']] as const) {
      const html = page({}, phase);
      expect(html).toContain(title);
      expect(html).not.toContain('실물 로봇의 신호가 없습니다');
      expect(page({ connected: true }, phase)).not.toContain(title);
    }
    const filmed = page({ connected: true, arms: true, camera: true });
    expect(filmed).toContain('api/live/real.mjpg');
    expect(filmed).not.toContain('카메라 신호 없음');
    expect(filmed).not.toContain('api/live/top.mjpg');
    expect(filmed).toContain('정상');
    const held = page({ connected: true, arms: true, held: true });
    expect(held).not.toContain('신호가 없습니다');
    expect(held).toContain('판 잡음');
    expect(held).toContain('공 안 보임');
    expect(held).not.toContain('%</span>');
    const grippers = { L: { pct: 87, held: true }, R: { pct: 100, held: false } };
    const text = page({ connected: true, arms: true, grippers }).replaceAll('<!-- -->', '');
    expect(text).toContain('왼쪽 그리퍼 87% 잡음');
    expect(text).toContain('오른쪽 그리퍼 100% 안 잡음');
    expect(held).not.toContain('+12.3');
    expect(held).toContain('정책 실행 중 아님');
    expect(page({ connected: true, ballSeen: true })).toContain('+12.3');
  });

  it('실물 기록은 고른 실행의 판과 실패를 보여 준다', () => {
    const episode = (run: string, number: number, success: boolean) =>
      ({ key: `${run}/${number}`, run, number, success, outcome: success ? 'success' : 'timeout', duration: 9.5 });
    const episodes = [episode('new', 1, true), episode('new', 2, false), episode('old', 1, true)];
    const page = (video: boolean) => {
      const state = { ...EMPTY_REPLAY, run: 'new', replay: { ...episodes[1], end: 10.4, paused: false, video } };
      return renderToStaticMarkup(<ReplayPage state={state} online error={null} episodes={episodes} onControl={() => {}} />);
    };
    const html = page(true);
    expect(html).toContain('api/replay/view.mjpg');
    expect(html).toContain('new · 성공 1/2판');
    expect(html).toContain('2판 · 시간 초과 9.5초');
    expect(html.match(/class="episode/g)).toHaveLength(2);
    expect(html).toContain('일시정지');
    expect(html).toContain('api/replay/real.mjpg');
    expect(html).not.toContain('top.mjpg');
    expect(page(false)).toContain('api/replay/top.mjpg');
    expect(page(false)).toContain('실제 영상 없음');
  });
});
