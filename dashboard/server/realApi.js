// 개발·미리보기 서버에 /api/real을 붙인다. GET은 상태, POST는 {action: start|placed|ball|anyway|stop|lower, request}.
// 로봇에 명령을 보내고 안전 검사를 하는 것은 C++ plate_ctl(초기 자세, 잡기, 들기, 놓기)과 run_real(정책)뿐이다.
// 여기서는 둘을 차례로 띄우고 사람이 터미널에서 치던 명령과 키를 대신 보낸다. 로봇은 연결을 하나만 받으므로 하나를 끝낸 뒤 다음을 띄운다.
//   run_real에는 ball = Enter (공을 놓았음), anyway = g (그 자리에서 시작), stop = Ctrl+C와 q (판을 수평으로 되돌리고 끝냄)
// 정지 버튼은 비상정지를 대신하지 않는다.
import { execFileSync, spawn } from 'node:child_process';
import { createHash } from 'node:crypto';
import { closeSync, existsSync, mkdirSync, openSync, readdirSync, readFileSync } from 'node:fs';
import { basename, dirname, resolve } from 'node:path';
import { repo, python, pythonEnv } from './python.js';
import { allowed, readBody } from './trainApi.js';

const MAX_EPISODES = 20;
const MAX_MOVE_MM = 25; // 한 번에 옮기는 높이. plate_ctl move는 40 mm까지 받는다
const MIN_MOVE_MM = 0.5; // plate_ctl move가 받는 가장 작은 값
const HEIGHT_TOL_MM = 1; // 두 팔 높이 차이와 든 높이의 허용 오차
// 로봇 연결, 카메라를 함께 쓸 수 없는 프로그램과, 제어 주기를 늦출 수 있는 학습
const ROBOT_PROGRAMS = ['run_real', 'plate_ctl', 'tilt_speed', 'live_reader', 'live_camera', 'calib'];
const TRAIN_SCRIPTS = ['train_ppo.py', 'train_mappo.py'];
const EXIT_SIGNALS = ['SIGINT', 'SIGTERM', 'SIGHUP'];

/** 같이 돌리면 안 되는 프로그램의 이름. 없으면 null. */
export function busyProgram() {
  for (const pid of readdirSync('/proc').filter((name) => /^\d+$/.test(name))) {
    let command;
    try {
      command = readFileSync(`/proc/${pid}/cmdline`, 'utf8').split('\0');
    } catch {
      continue; // 방금 끝난 프로세스
    }
    const name = basename(command[0]);
    if (ROBOT_PROGRAMS.includes(name)) return name;
    if (name.startsWith('python') && TRAIN_SCRIPTS.includes(basename(command[1] ?? ''))) return basename(command[1]);
  }
  return null;
}

function loadConfig(path) {
  const code = 'import json, sys, yaml; print(json.dumps(yaml.safe_load(open(sys.argv[1], encoding="utf-8"))))';
  return JSON.parse(execFileSync(python, ['-c', code, path], { env: pythonEnv, encoding: 'utf8' }));
}

/** 정책을 쓸 수 없는 까닭. 쓸 수 있으면 null. */
function policyProblem({ path, sha256 }) {
  const file = resolve(repo, path);
  if (!existsSync(file)) return `정책 파일이 없습니다: ${path}`;
  const actual = createHash('sha256').update(readFileSync(file)).digest('hex');
  return actual === sha256 ? null : `관문 3에 쓴 정책 파일이 아닙니다 (sha256이 다름): ${path}`;
}

/** run_real이 지금까지 쓴 글자에서 단계와 결과를 읽는다. sent는 마지막으로 키를 보냈을 때의 길이다. */
export function readLog(raw, sent = 0) {
  const fresh = raw.slice(sent);
  // Enter를 누른 줄바꿈은 파일에 남지 않아 다음 출력이 안내문 바로 뒤에 붙는다
  const text = raw.replace(/(Enter[^\n:]*: )/g, '$1\n');
  const prompt = /[^\n]*Enter[^\n]*: $/.exec(fresh)?.[0];
  const episodes = [...text.matchAll(/^에피소드 (\d+): (\w+) \(([\d.]+)초/gm)].map(([, , outcome, sec]) => ({ outcome, sec: Number(sec) }));
  let phase = 'run';
  if (prompt) phase = prompt.includes('g + Enter') ? 'far' : 'ball';
  else if (text.includes('명령 0° 자세로 되돌림')) phase = 'finish';
  else if (!text.includes('[에피소드 ')) phase = 'prepare';
  const lines = text.split('\n').map((line) => line.trim()).filter(Boolean);
  return {
    phase,
    episode: Number([...text.matchAll(/\[에피소드 (\d+)\//g)].pop()?.[1] ?? 0),
    results: episodes,
    // 판 roll이 밀렸다는 경고와 공 위치 안내는 사람이 봐야 한다
    warnings: fresh.split('\n').filter((line) => /경고:|주의:|떨어져 있습니다|보이지 않거나/.test(line)).map((line) => line.trim()),
    error: lines.filter((line) => /^(오류|중단 사유|되돌리기 실패|시작하지 않음): /.test(line)).pop() ?? null,
    log: lines.slice(-12),
  };
}

/** 로봇 프로그램 하나를 띄운다. */
function launch(program, args, logFile) {
  mkdirSync(dirname(logFile), { recursive: true });
  // 출력은 파이프가 아니라 파일로 받는다. 파이프면 이 서버가 죽었을 때 판을 움직이다가 SIGPIPE로 죽는다.
  // 입력은 파이프다. 이 서버가 죽으면 run_real은 하던 판을 마치고 수평으로 되돌린 뒤, plate_ctl은 하던 동작을 마친 뒤 끝낸다.
  const log = openSync(logFile, 'w');
  const child = spawn('stdbuf', ['-oL', program, ...args], {
    cwd: repo,
    stdio: ['pipe', log, log],
    detached: true, // 터미널을 닫을 때 오는 신호로 바로 죽지 않게 한다
  });
  closeSync(log);
  child.stdin.on('error', () => {});
  const process = { child, ended: false, code: null, read: () => readFileSync(logFile, 'utf8'), write: (line) => child.stdin.write(`${line}\n`) };
  process.exited = new Promise((done) => {
    const end = (code) => {
      process.ended = true;
      process.code = code;
      done();
    };
    child.on('error', () => end(null));
    child.on('exit', end);
  });
  return process;
}

const sleep = (ms) => new Promise((done) => setTimeout(done, ms));
const lastLines = (text) => text.split('\n').map((line) => line.trim()).filter(Boolean).slice(-12);

/** plate_ctl session. 명령 하나가 끝날 때까지 기다리고, 실패하면 까닭을 던진다. */
async function openPlate(program, logFile) {
  const plate = launch(program, ['session'], logFile);
  const waitFor = async (pattern, from) => {
    for (;;) {
      const text = plate.read().slice(from);
      const match = pattern.exec(text);
      if (match) return { text, match };
      if (plate.ended) throw new Error(lastLines(plate.read()).pop() ?? 'plate_ctl이 끝났습니다');
      await sleep(50);
    }
  };
  await waitFor(/^연결됨/m, 0);
  return {
    process: plate,
    async run(command) {
      const from = plate.read().length;
      plate.write(command);
      const { text, match } = await waitFor(/^\[\w+ 종료 코드 (-?\d+)\]$/m, from);
      if (match[1] === '0') return text;
      const lines = text.slice(0, match.index).split('\n').filter((line) => line.trim());
      throw new Error(lines.find((line) => /^(오류|중단 사유|열지 않습니다)/.test(line)) ?? lines.pop() ?? `${command} 실패`);
    },
    async close() {
      plate.write('quit');
      await plate.exited;
    },
  };
}

/** status 출력에서 두 팔의 TCP 높이 [mm] (arm_l, arm_r). */
export function readHeights(text) {
  const heights = ['arm_l', 'arm_r'].map((arm) => Number(new RegExp(`^${arm} .*TCP \\[\\S+ \\S+ (\\S+)\\]`, 'm').exec(text)?.[1] ?? NaN));
  if (!heights.every(Number.isFinite)) throw new Error('두 팔의 높이를 읽지 못했습니다');
  return heights;
}

/** 초기 자세 → 판 잡기 → 들기 → run_real → 내리기 → 놓기. 한 번에 하나만 돈다. */
export function createRobot({ config, busy = busyProgram, logDir = `${repo}runs/dashboard` }) {
  const problems = Object.fromEntries(Object.entries(config.policies).map(([algo, policy]) => [algo, policyProblem(policy)]));
  const program = resolve(repo, config.program);
  const plateProgram = resolve(repo, config.plate_program);
  // { algo, episodes, stage, stopping, error, seat: 받침에서의 높이, held: 판을 잡고 있는지, real, sent, process, placed }
  let session = null;

  const running = () => session !== null && !['done', 'fail'].includes(session.stage);

  async function withPlate(current, work) {
    const plate = await openPlate(plateProgram, `${logDir}/plate_ctl.log`);
    current.process = plate.process;
    try {
      return await work(plate);
    } finally {
      await plate.close();
    }
  }

  /** 받침에서 얼마나 올라와 있는지 [mm]. 두 팔이 다르면 판이 기울어 있으므로 움직이지 않는다. */
  async function lifted(current, plate) {
    const [left, right] = readHeights(await plate.run('status')).map((height, arm) => height - current.seat[arm]);
    if (Math.abs(left - right) > HEIGHT_TOL_MM) throw new Error(`두 팔의 높이가 다릅니다 (왼쪽 ${left.toFixed(1)}, 오른쪽 ${right.toFixed(1)} mm). 판이 기울어 있을 수 있어 움직이지 않습니다`);
    return (left + right) / 2;
  }

  async function lift(current, plate) {
    const moves = Math.ceil(config.lift_mm / MAX_MOVE_MM);
    for (let k = 0; k < moves && !current.stopping; k++) await plate.run(`move --dz-mm ${config.lift_mm / moves}`);
    const height = await lifted(current, plate);
    if (!current.stopping && Math.abs(height - config.lift_mm) > HEIGHT_TOL_MM) throw new Error(`판이 ${height.toFixed(1)} mm 올라왔습니다 (목표 ${config.lift_mm} mm)`);
  }

  async function lowerAndRelease(current) {
    current.stage = current.lowering || current.stopping ? 'lower' : 'hold';
    await withPlate(current, async (plate) => {
      // 사람이 공을 꺼내고 누를 때까지 판을 든 채 기다린다. 연결해 두어 라이브 트윈이 끊기지 않는다
      while (!current.lowering && !current.stopping && !plate.process.ended) await sleep(50);
      current.stage = 'lower';
      const height = await lifted(current, plate);
      if (height > config.lift_mm + HEIGHT_TOL_MM) throw new Error(`판이 예상보다 높습니다 (${height.toFixed(1)} mm)`);
      const moves = Math.ceil(height / MAX_MOVE_MM);
      if (height >= MIN_MOVE_MM) for (let k = 0; k < moves; k++) await plate.run(`move --dz-mm ${(-height / moves).toFixed(2)}`);
      await plate.run('release'); // 받침 높이가 아니면 plate_ctl이 열지 않는다
      current.held = false;
    });
  }

  async function sequence(current) {
    current.stage = 'home';
    await withPlate(current, async (plate) => {
      for (const arm of ['l', 'r']) if (!current.stopping) await plate.run(`start --arm ${arm} --go 1 --vel ${config.home_vel_percent}`);
      if (!current.stopping) await plate.run('release');
      if (current.stopping) return;
      current.stage = 'place';
      while (!current.placed && !current.stopping && !plate.process.ended) await sleep(50);
      if (current.stopping) return;
      current.stage = 'grip';
      current.seat = readHeights(await plate.run('status'));
      current.held = true; // 한쪽만 잡고 실패해도 놓는 버튼을 보여 준다
      await plate.run('grip');
      await lift(current, plate);
    });
    if (current.held && !current.stopping) {
      current.stage = 'real';
      const real = launch(program, ['go', '--policy', resolve(repo, config.policies[current.algo].path), '--episodes', String(current.episodes), ...config.args], `${logDir}/run_real.log`);
      current.real = current.process = real;
      await real.exited;
      const { error } = readLog(real.read());
      // 이상으로 멈췄으면 판이 기울어 있을 수 있다. 사람이 확인하기 전에는 움직이지 않는다
      if (error || real.code !== 0) throw new Error(error ?? `run_real이 비정상 종료했습니다 (${real.code ?? '신호'})`);
    }
    if (current.held) await lowerAndRelease(current);
  }

  /** work가 끝날 때까지 지켜본다. 대시보드를 Ctrl+C로 꺼도 로봇이 계속 움직이지 않게 먼저 멈추라고 알린다. */
  function watch(current, work) {
    session = current;
    const onExit = (signal) => {
      stop();
      process.exit(signal === 'SIGINT' ? 130 : 143);
    };
    EXIT_SIGNALS.forEach((signal) => process.on(signal, onExit));
    work(current)
      .then(() => { current.stage = 'done'; })
      .catch((error) => {
        current.error = error.message;
        current.stage = 'fail';
      })
      .finally(() => EXIT_SIGNALS.forEach((signal) => process.off(signal, onExit)));
  }

  function checkFree() {
    if (running()) throw new Error('이미 실행 중입니다');
    const other = busy();
    if (other) throw new Error(`${other}이(가) 실행 중입니다. 끝난 뒤에 시작하세요`);
  }

  function start({ algo, episodes, confirmed } = {}) {
    if (confirmed !== true) throw new Error('시작 전 확인을 먼저 하세요');
    if (!Object.hasOwn(config.policies, algo)) throw new Error('모르는 정책입니다');
    if (!Number.isInteger(episodes) || episodes < 1 || episodes > MAX_EPISODES) throw new Error(`횟수는 1~${MAX_EPISODES}이어야 합니다`);
    for (const path of [program, plateProgram]) if (!existsSync(path)) throw new Error(`${path}이 없습니다. C++을 먼저 빌드하세요`);
    // 대시보드를 켠 뒤 파일이 바뀌었을 수 있어 다시 본다
    const problem = policyProblem(config.policies[algo]);
    if (problem) throw new Error(problem);
    checkFree();
    watch({ algo, episodes, stage: 'home', stopping: false, placed: false, lowering: false, held: false, seat: null, real: null, sent: 0, process: null, error: null }, sequence);
  }

  /** 판을 내려놓고 끝낸다. 다 푼 뒤, 판과 판 사이, 이상으로 멈춘 뒤(사람이 확인하고)에 누른다. */
  function lower() {
    if (session?.stage === 'hold') {
      session.lowering = true;
      return;
    }
    if (session?.stage === 'real') {
      answer('q', ['ball', 'far']); // 남은 판을 하지 않고 run_real을 끝낸다
      session.lowering = true;
      return;
    }
    if (session?.stage !== 'fail' || !session.held) throw new Error('내려놓을 판이 없습니다');
    checkFree();
    watch(Object.assign(session, { error: null, stopping: false, lowering: true }), lowerAndRelease);
  }

  function placed() {
    if (session?.stage !== 'place' || session.stopping) throw new Error('지금은 판을 잡을 수 없습니다');
    session.placed = true;
  }

  /** 사람에게 묻고 있을 때만 키를 보낸다. 미리 보낸 Enter가 다음 판을 저절로 시작시키지 않게 한다. */
  function answer(key, phases) {
    if (session?.stage !== 'real' || session.stopping || !session.real) throw new Error('지금은 시작할 수 없습니다');
    const text = session.real.read();
    if (!phases.includes(readLog(text, session.sent).phase)) throw new Error('지금은 시작할 수 없습니다. 화면의 안내를 확인하세요');
    session.sent = text.length;
    session.real.write(key);
  }

  /** 정책을 돌리는 중이면 바로 수평으로 되돌리고, 그 밖에는 지금 하는 동작을 마친다. 그 뒤 판을 내려놓고 끝낸다. */
  function stop() {
    if (!running()) return;
    session.stopping = true;
    if (session.stage !== 'real' || session.real.ended) return;
    // 준비 중에는 run_real이 Ctrl+C를 받으면 판을 돌리다가 그대로 죽는다. q만 넣어 두면 준비가 끝나자마자 되돌리고 끝낸다
    if (session.real.read().includes('[에피소드 ')) session.real.child.kill('SIGINT');
    session.real.write('q');
  }

  function status() {
    const base = { policies: Object.fromEntries(Object.entries(problems).map(([algo, error]) => [algo, { error }])), maxEpisodes: MAX_EPISODES };
    if (!session) return { ...base, session: null };
    const { algo, episodes, stage, stopping, held, error, real, sent } = session;
    const { phase, ...read } = readLog(real ? real.read() : '', sent);
    return {
      ...base,
      session: {
        ...read,
        algo,
        episodes,
        phase: stage === 'real' ? phase : stage,
        stopping: stopping && running(),
        held,
        warnings: stage === 'real' ? read.warnings : [],
        error,
        log: session.process ? lastLines(session.process.read()) : [],
      },
    };
  }

  return { start, placed, ball: () => answer('', ['ball', 'far']), anyway: () => answer('g', ['far']), stop, lower, status };
}

export default function realApi() {
  let robot = null;
  // 다른 PC의 로봇을 보는 화면이면 이 PC에서 로봇을 시작하지 않는다
  const remote = process.env.TWINTILT_LIVE_FROM;
  const getRobot = () => (robot ??= createRobot({ config: loadConfig(process.env.TWINTILT_REAL_PLAY || `${repo}configs/real_play.yaml`) }));

  async function handle(request, response) {
    const send = (status, body) => {
      response.statusCode = status;
      response.setHeader('Content-Type', 'application/json; charset=utf-8');
      response.setHeader('Cache-Control', 'no-store');
      response.end(JSON.stringify(body));
    };
    try {
      if (remote) return send(request.method === 'GET' ? 200 : 400, { policies: {}, maxEpisodes: 0, session: null, error: `${remote}의 로봇을 보는 중입니다. 시작은 그 PC에서 하세요` });
      if (request.method === 'GET') return send(200, getRobot().status());
      if (request.method !== 'POST' || !allowed(request.headers)) return send(403, { error: '허용하지 않는 요청입니다' });
      const { action, request: options } = await readBody(request);
      if (!['start', 'placed', 'ball', 'anyway', 'stop', 'lower'].includes(action)) throw new Error('모르는 동작입니다');
      getRobot()[action](options);
      return send(200, getRobot().status());
    } catch (error) {
      return send(400, { error: error.message });
    }
  }

  const attach = (server) => {
    server.middlewares.use('/api/real', handle);
    server.httpServer?.on('close', () => robot?.stop());
  };
  return { name: 'twintilt-real-api', configureServer: attach, configurePreviewServer: attach };
}
