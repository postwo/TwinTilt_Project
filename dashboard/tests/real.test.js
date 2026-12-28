import { createHash } from 'node:crypto';
import { existsSync, mkdtempSync, readFileSync, writeFileSync } from 'node:fs';
import { tmpdir } from 'node:os';
import { join } from 'node:path';
import { fileURLToPath } from 'node:url';
import { afterEach, describe, expect, it } from 'vitest';
import { createRobot, readHeights, readLog } from '../server/realApi.js';

const local = (name) => fileURLToPath(new URL(name, import.meta.url));

function fakeRobot({ busy = () => null, sha256 = createHash('sha256').update('policy').digest('hex'), program = local('fake_run_real.py') } = {}) {
  const logDir = mkdtempSync(join(tmpdir(), 'twintilt-real-'));
  const path = join(logDir, 'best.onnx');
  writeFileSync(path, 'policy');
  process.env.FAKE_STATE = join(logDir, 'state.json');
  const config = { program, plate_program: local('fake_plate_ctl.py'), home_vel_percent: 5, lift_mm: 50, args: ['--action-scale', '0.45'], policies: { ppo: { path, sha256 } } };
  return createRobot({ config, busy, logDir });
}
const plate = () => (existsSync(process.env.FAKE_STATE) ? JSON.parse(readFileSync(process.env.FAKE_STATE, 'utf8')) : { calls: [], held: false, lift: 0 });

async function until(robot, ...phases) {
  for (let i = 0; i < 1000; i++) {
    const { session } = robot.status();
    if (session && phases.includes(session.phase)) return session;
    await new Promise((done) => setTimeout(done, 5));
  }
  throw new Error(`${phases}이(가) 되지 않음: ${JSON.stringify(robot.status())}`);
}
const go = { algo: 'ppo', episodes: 2, confirmed: true };

/** phase까지 사람처럼 버튼을 누른다. */
async function advance(robot, phase) {
  robot.start(go);
  if (phase === 'home') return;
  await until(robot, 'place');
  if (phase === 'place') return;
  robot.placed();
  await until(robot, phase === 'grip' || phase === 'prepare' ? phase : 'ball');
  if (phase !== 'run' && phase !== 'hold') return;
  robot.ball();
  await until(robot, 'far');
  robot.anyway();
  await until(robot, 'run');
  if (phase !== 'hold') return;
  await until(robot, 'ball');
  robot.ball();
  await until(robot, 'hold');
}

afterEach(() => { delete process.env.FAKE_FAIL; });

describe('real', () => {
  it('초기 자세부터 내려놓기까지 차례로 하고, 사람이 알려야 판을 잡고 공을 굴린다', async () => {
    const robot = fakeRobot();
    robot.start(go);
    expect(() => robot.start(go)).toThrow('이미 실행 중');
    expect(() => robot.placed()).toThrow('지금은');
    await until(robot, 'place');
    expect(plate().calls).toEqual(['start --arm l --go 1 --vel 5', 'start --arm r --go 1 --vel 5', 'release']);
    expect(() => robot.ball()).toThrow('지금은 시작할 수 없습니다');
    robot.placed();
    const waiting = await until(robot, 'ball');
    expect(plate()).toMatchObject({ held: true, lift: 50 });
    expect(waiting.log[0]).toContain('--episodes 2 --action-scale 0.45');
    expect(() => robot.anyway()).toThrow('지금은 시작할 수 없습니다');
    robot.ball();
    expect(() => robot.ball()).toThrow('지금은 시작할 수 없습니다'); // 두 번 눌러도 다음 판으로 넘어가지 않는다
    expect((await until(robot, 'far')).warnings[0]).toContain('30 mm 넘게');
    robot.anyway();
    await until(robot, 'run');
    expect(await until(robot, 'ball')).toMatchObject({ episode: 2, results: [{ outcome: 'success', sec: 8.1 }] });
    robot.ball();
    await until(robot, 'hold');
    await new Promise((done) => setTimeout(done, 300));
    expect(plate()).toMatchObject({ held: true, lift: 50 }); // 누르기 전에는 내리지 않는다
    robot.lower();
    await until(robot, 'lower');
    expect(await until(robot, 'done', 'fail')).toMatchObject({ phase: 'done', error: null, held: false, results: [{}, {}] });
    expect(plate().calls.slice(3)).toEqual(['status', 'grip', 'move --dz-mm 25', 'move --dz-mm 25', 'status', 'status', 'move --dz-mm -25.00', 'move --dz-mm -25.00', 'release']);
    expect(plate()).toMatchObject({ held: false, lift: 0 });
  });

  it('판 사이에 내려놓기를 누르면 남은 판을 하지 않고 끝낸다', async () => {
    const robot = fakeRobot();
    await advance(robot, 'run');
    expect(() => robot.lower()).toThrow('지금은');
    await until(robot, 'ball');
    robot.lower();
    expect(() => robot.ball()).toThrow('지금은');
    expect(await until(robot, 'done', 'fail', 'hold')).toMatchObject({ phase: 'done', held: false, results: [{ outcome: 'success' }] });
    expect(plate()).toMatchObject({ held: false, lift: 0 });
  });

  it.each(['home', 'place', 'grip', 'prepare', 'ball', 'run', 'hold'])('%s 단계에서 정지하면 판을 놓은 채로 끝난다', async (phase) => {
    const robot = fakeRobot();
    await advance(robot, phase);
    robot.stop();
    expect(robot.status().session.stopping).toBe(true);
    expect(await until(robot, 'done', 'fail')).toMatchObject({ phase: 'done', stopping: false, held: false });
    expect(plate()).toMatchObject({ held: false, lift: 0 });
  });

  it('run_real이 이상으로 끝나면 움직이지 않고, 사람이 확인한 뒤에만 내려놓는다', async () => {
    const robot = fakeRobot();
    expect(() => robot.lower()).toThrow('내려놓을 판이 없습니다');
    process.env.FAKE_FAIL = 'run_real';
    await advance(robot, 'place');
    robot.placed();
    expect(await until(robot, 'fail', 'done')).toMatchObject({ phase: 'fail', held: true, error: '오류: 토크 한계 초과' });
    expect(plate()).toMatchObject({ held: true, lift: 50 });
    robot.lower();
    expect(await until(robot, 'done', 'fail')).toMatchObject({ phase: 'done', held: false });
    expect(plate()).toMatchObject({ held: false, lift: 0 });
  });

  it.each(['start', 'grip', 'move'])('plate_ctl %s이(가) 실패하면 다음 동작을 하지 않는다', async (command) => {
    process.env.FAKE_FAIL = command;
    const robot = fakeRobot();
    robot.start(go);
    if (command !== 'start') {
      await until(robot, 'place');
      robot.placed();
    }
    expect((await until(robot, 'fail', 'done')).error).toBe('오류: 가짜 고장');
    expect(plate().calls.pop()).toContain(command);
  });

  it('확인하지 않았거나 다른 프로그램이 돌거나 정책이 다르면 시작하지 않는다', () => {
    expect(() => fakeRobot().start({ ...go, confirmed: false })).toThrow('확인');
    expect(() => fakeRobot().start({ ...go, episodes: 0 })).toThrow('횟수');
    expect(() => fakeRobot().start({ ...go, algo: 'toString' })).toThrow('모르는 정책');
    expect(() => fakeRobot({ busy: () => 'plate_ctl' }).start(go)).toThrow('plate_ctl');
    expect(() => fakeRobot({ sha256: '0' }).start(go)).toThrow('sha256');
    expect(() => fakeRobot({ program: '/no/run_real' }).start(go)).toThrow('빌드');
  });

  it('안내문 뒤에 붙은 오류와 높이를 읽는다', () => {
    expect(readLog('에피소드 1: running (3.0초, 정책 60스텝)\n중단 사유: 토크 한계 초과\n').error).toBe('중단 사유: 토크 한계 초과');
    expect(readLog('[에피소드 1/1] 공을 놓고 Enter (끝내려면 q): 오류: SafetyFilter 시작 거부\n').error).toBe('오류: SafetyFilter 시작 거부');
    expect(readHeights('arm_l 1.2.3.4 tool 1 TCP [466.31 39.10 -25.04] 그리퍼\narm_r 1.2.3.5 tool 2 TCP [-500.08 -18.56 33.11] 그리퍼\n')).toEqual([-25.04, 33.11]);
    expect(() => readHeights('arm_l 1.2.3.4 tool 1 TCP [466.31 39.10 -25.04]')).toThrow('높이');
  });

  it('읽는 글자가 실제 C++ 프로그램에 그대로 있다', () => {
    const source = (name) => readFileSync(new URL(`../../core/apps/${name}`, import.meta.url), 'utf8');
    const real = source('run_real.cpp');
    for (const text of ['\\n[에피소드 %d/%d] 공을 출발점', '놓고 Enter (끝내려면 q): "', '다시 놓고 Enter (판이 기울어', '다시 잡으세요): "', '그대로 시작하려면 g + Enter, 끝내려면 q: "',
      '"에피소드 %d: %s (%.1f초', '중단 사유: ', '되돌리기 실패: ', '시작하지 않음: ', '오류: ', '명령 0° 자세로 되돌림', '떨어져 있습니다', '보이지 않거나', '주의: ', '경고: 판 roll']) {
      expect(real).toContain(text);
    }
    const ctl = source('plate_ctl/main.cpp');
    for (const text of ['"연결됨. ', '"[%s 종료 코드 %d]\\n"', '%s %s tool %d TCP [%.2f %.2f %.2f] ', 'mode != "start"', 'mode == "quit"', '열지 않습니다: ', '중단 사유: ', '오류: ']) {
      expect(ctl).toContain(text);
    }
  });
});
