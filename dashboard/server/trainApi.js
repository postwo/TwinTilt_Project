// 개발·미리보기 서버에 /api/train을 붙인다. GET은 상태, POST는 {action: start|stop|resume, request}.
// 실제 일은 scripts/train_job.py가 한다. 학습은 이 서버와 따로 돌아 대시보드를 꺼도 계속된다.
import { spawn } from 'node:child_process';
import { repo, python, pythonEnv } from './python.js';

const script = `${repo}scripts/train_job.py`;
const ACTIONS = ['start', 'stop', 'resume'];
const LOCAL_HOST = /^(127\.0\.0\.1|localhost|\[::1\])(:\d+)?$/;
const MAX_BODY = 10_000;

/** 반환: { ok, body } — body는 train_job.py가 쓴 JSON 글자. */
function run(action, input = '') {
  return new Promise((resolve) => {
    const child = spawn(python, [script, action], { env: pythonEnv, stdio: ['pipe', 'pipe', 'pipe'] });
    let stdout = '';
    let stderr = '';
    child.stdout.on('data', (data) => { stdout += data; });
    child.stderr.on('data', (data) => { stderr += data; });
    child.on('error', (error) => resolve({ ok: false, body: JSON.stringify({ error: error.message }) }));
    child.on('close', (code) => {
      const error = stderr.trim().split('\n').pop() || '학습 관리 프로그램이 답하지 않았습니다';
      resolve({ ok: code === 0, body: stdout.trim() || JSON.stringify({ error }) });
    });
    child.stdin.on('error', () => {});
    child.stdin.end(input);
  });
}

export async function readBody(request) {
  let body = '';
  for await (const chunk of request) {
    body += chunk;
    if (body.length > MAX_BODY) throw new Error('요청이 너무 깁니다');
  }
  return JSON.parse(body);
}

/** 다른 웹 페이지가 이 PC에서 학습을 띄우지 못하게, 이 대시보드가 보낸 JSON만 받는다. */
export function allowed({ host = '', origin, 'content-type': type = '' }) {
  return LOCAL_HOST.test(host) && origin === `http://${host}` && type.startsWith('application/json');
}

export async function handle(request, response) {
  const send = (status, body) => {
    response.statusCode = status;
    response.setHeader('Content-Type', 'application/json; charset=utf-8');
    response.setHeader('Cache-Control', 'no-store');
    response.end(body);
  };
  if (request.method === 'GET') {
    const { ok, body } = await run('status');
    return send(ok ? 200 : 500, body);
  }
  if (request.method !== 'POST' || !allowed(request.headers)) return send(403, JSON.stringify({ error: '허용하지 않는 요청입니다' }));
  try {
    const { action, request: job } = await readBody(request);
    if (!ACTIONS.includes(action)) throw new Error('모르는 동작입니다');
    const { ok, body } = await run(action, JSON.stringify(job ?? {}));
    return send(ok ? 200 : 400, body);
  } catch (error) {
    return send(400, JSON.stringify({ error: error.message }));
  }
}

export default function trainApi() {
  const attach = (server) => {
    server.middlewares.use('/api/train', handle);
  };
  return { name: 'twintilt-train-api', configureServer: attach, configurePreviewServer: attach };
}
