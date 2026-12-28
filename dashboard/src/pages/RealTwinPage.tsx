import { LiveLayout } from '../components/live/LiveLayout';
import { MujocoCameraPanel } from '../components/live/MujocoCameraPanel';
import { RealControls, type RealControlsProps } from '../components/live/RealControls';
import { RealCameraPanel } from '../components/live/RealCameraPanel';
import { MujocoViewport } from '../components/twin/MujocoViewport';
import type { LiveOptions } from '../domain/LiveOptions';
import type { GripperState, LiveState } from '../domain/live';
import { signalGapNotice } from '../domain/real';
import { LIVE_URL } from '../domain/mujoco';

interface RealTwinPageProps {
  options: LiveOptions;
  state: LiveState;
  online: boolean;
  error: string | null;
  robot: RealControlsProps;
}

const gripperText = ({ pct, held }: GripperState) => `${Math.round(pct)}% ${held ? '잡음' : '안 잡음'}`;

const NO_CAMERA = { title: '카메라 신호 없음', body: 'run_real이나 plate_ctl session이 켜져 있을 때 나옵니다.' };

/** 실물의 지금 상태를 MuJoCo로 보여 주는 디지털 트윈. 신호가 없으면 시뮬레이션으로 대신하지 않고 알린다. */
export function RealTwinPage({ options, state, online, error, robot }: RealTwinPageProps) {
  const { live } = state;
  const tiltKnown = online && live.connected && (live.arms || live.tiltFrom === 'imu');
  const waiting = (robot.online && signalGapNotice(robot.state?.session)) || {
    title: '실물 로봇의 신호가 없습니다',
    body: '로봇 상태를 보내는 프로그램을 켜면 바로 보입니다. 지금 그림은 실물의 지금 모습이 아닙니다.',
    detail: live.error,
  };
  return (
    <LiveLayout
      ballSeen={live.ballSeen}
      running={live.running}
      viewport={
        <>
          <MujocoViewport
            url={LIVE_URL}
            state={state}
            online={online}
            error={error}
            notice={live.connected ? null : waiting}
            initialCamera={options.camera}
            gripViews
            readouts={
              live.connected && (
                <>
                  <span>실물 · {state.run}</span>
                  <span>판 {live.held ? '잡음' : '안 잡음'}</span>
                  {live.grippers && (
                    <>
                      <span title="그리퍼가 열린 정도. 100%가 완전히 열림">왼쪽 그리퍼 {gripperText(live.grippers.L)}</span>
                      <span title="그리퍼가 열린 정도. 100%가 완전히 열림">오른쪽 그리퍼 {gripperText(live.grippers.R)}</span>
                    </>
                  )}
                  <span>공 {live.ballSeen ? '보임' : '안 보임'}</span>
                </>
              )
            }
            note="실물 로봇의 지금 상태를 그대로 그림 · 물리 계산 없음"
            armsNote={live.arms || !live.connected ? '팔은 측정한 관절 각도' : '팔 신호 없음 · 마지막 자세'}
          />
          <RealControls {...robot} />
        </>
      }
      joints={state.joints}
      jointsNote={live.arms ? '실물 로봇에서 지금 측정한 값' : '신호 없음 · 마지막 값'}
      tiltKnown={tiltKnown}
      tiltNote={!tiltKnown ? '신호 없음' : live.tiltFrom === 'imu' ? 'IMU로 측정' : '팔 관절각으로 계산'}
      frame={state}
      history={state.history}
    >
      {live.camera ? (
        <RealCameraPanel url={LIVE_URL} ball={live.ballSeen ? state.ball : null} online={online} instance={state.instance} />
      ) : (
        <MujocoCameraPanel
          url={LIVE_URL}
          ball={live.ballSeen ? state.ball : null}
          online={online}
          instance={state.instance}
          aside="MuJoCo 화면"
          notice={NO_CAMERA}
        />
      )}
    </LiveLayout>
  );
}
