import '../styles/base.css';
import '../styles/live.css';
import { LiveOptions } from './domain/LiveOptions';
import { MockTwinSource } from './domain/MockTwinSource';
import { EMPTY_LIVE } from './domain/live';
import { LIVE_URL, MUJOCO_URL } from './domain/mujoco';
import { EMPTY_SIM } from './domain/sim';
import type { RealAction, RealState } from './domain/real';
import type { TrainAction } from './domain/train';
import { useActionApi } from './hooks/useActionApi';
import { useMujoco } from './hooks/useMujoco';
import { useTraining } from './hooks/useTraining';
import { mount } from './mount';
import { LivePage } from './pages/LivePage';
import { MujocoLivePage } from './pages/MujocoLivePage';
import { RealTwinPage } from './pages/RealTwinPage';

const options = new LiveOptions(location.search);

function RealApp() {
  const robot = useActionApi<RealState, RealAction>('api/real', 500);
  return <RealTwinPage options={options} {...useMujoco(LIVE_URL, EMPTY_LIVE)} robot={robot} />;
}

/** 다음 상태 요청(0.1초 뒤)에서 결과가 보이므로 응답은 쓰지 않는다. */
const control = (query: Record<string, string>) =>
  void fetch(`${MUJOCO_URL}/control?${new URLSearchParams(query)}`).catch(() => {});

// 학습 기록에서 "시뮬레이션에서 보기"로 왔으면 그 정책을 바로 시작한다
if (options.source === 'sim' && options.run) control({ run: options.run });

const follow = (run: string) => {
  control({ follow: run });
  window.scrollTo({ top: 0, behavior: 'smooth' });
};

function MujocoApp() {
  const training = useTraining();
  // 학습을 시작하거나 이어서 하면 화면이 바로 그 학습을 따라간다
  const send = async (action: TrainAction, request?: object) => {
    const next = await training.send(action, request);
    if (next?.job && action !== 'stop') follow(next.job.run);
  };
  return <MujocoLivePage options={options} {...useMujoco(MUJOCO_URL, EMPTY_SIM)} onControl={control} training={{ ...training, send, onFollow: follow }} />;
}

const PAGES = {
  real: () => <RealApp />,
  sim: () => <MujocoApp />,
  mock: () => <LivePage options={options} source={new MockTwinSource()} />,
};

mount(PAGES[options.source]());
