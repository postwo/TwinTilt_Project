import { SERVER_URL } from './constants';
import { CAMERA_PRESETS, type CameraKey } from './OrbitCamera';

export const MODES = {
  mirror: { label: 'mirror · mj_forward' },
  shadow: { label: 'shadow · mj_step 비교' },
};

export const CONNECTIONS = {
  connected: { detail: SERVER_URL },
  reconnecting: { detail: '3번째 시도 · 4초 뒤 다시 연결' },
  disconnected: { detail: `${SERVER_URL} 응답 없음` },
};

export const SOURCES = { real: {}, sim: {}, mock: {} };

export type ModeKey = keyof typeof MODES;
export type ConnectionKey = keyof typeof CONNECTIONS;

/** 주소의 query로 화면 상태를 고른다. 모르는 값은 기본값으로 바꾼다. */
export class LiveOptions {
  /** real: 실물의 지금 상태 (기본), sim: 학습한 정책의 시뮬레이션, mock: 모의 데이터 */
  readonly source: keyof typeof SOURCES;
  /** 시뮬레이션에서 바로 시작할 실행 (runs/ 아래 경로) */
  readonly run: string | null;
  readonly mode: ModeKey;
  readonly connectionKey: ConnectionKey;
  readonly camera: CameraKey;
  readonly showArms: boolean;
  readonly animate: boolean;

  constructor(search = '') {
    const query = new URLSearchParams(search);
    const pick = <T extends object>(name: string, table: T, fallback: keyof T): keyof T => {
      const value = query.get(name) ?? '';
      return Object.hasOwn(table, value) ? (value as keyof T) : fallback;
    };
    this.source = pick('source', SOURCES, 'real');
    this.run = query.get('run');
    this.mode = pick('mode', MODES, 'mirror');
    this.connectionKey = pick('conn', CONNECTIONS, 'connected');
    this.camera = pick('camera', CAMERA_PRESETS, 'oblique');
    this.showArms = query.get('arms') !== '0';
    this.animate = query.get('animate') !== '0';
  }

  get connection() {
    return CONNECTIONS[this.connectionKey];
  }

  get online() {
    return this.connectionKey === 'connected';
  }

  get shadow() {
    return this.mode === 'shadow';
  }
}
