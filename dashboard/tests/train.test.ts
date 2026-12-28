import { describe, expect, it } from 'vitest';
import { allowed } from '../server/trainApi.js';
import { policyLabel } from '../src/domain/sim';
import { newForm, toRequest } from '../src/domain/train';

describe('train', () => {
  it('빈칸은 보내지 않고, 숫자가 아닌 값은 서버가 거절하게 null로 보낸다', () => {
    const form = newForm(new Date(2026, 11, 27, 9, 5));
    expect(form.name).toBe('1227-0905');
    const request = toRequest({ ...form, seed: '', settings: { lr: '0.001', ent_coef: ' ' }, reward: { smooth_coef: 'abc' } });
    expect(JSON.parse(JSON.stringify(request))).toMatchObject({ seed: null, totalSteps: 3_000_000, settings: { lr: 0.001 }, reward: { smooth_coef: null } });
    expect(Object.keys(request.settings)).toEqual(['lr']);
  });

  it('이 대시보드가 보낸 JSON만 학습을 시작할 수 있다', () => {
    const headers = { host: '127.0.0.1:8080', origin: 'http://127.0.0.1:8080', 'content-type': 'application/json' };
    expect(allowed(headers)).toBe(true);
    expect(allowed({ ...headers, origin: 'http://evil.example' })).toBe(false);
    expect(allowed({ ...headers, origin: undefined })).toBe(false);
    expect(allowed({ ...headers, 'content-type': 'text/plain' })).toBe(false);
    expect(allowed({ ...headers, host: 'evil.example', origin: 'http://evil.example' })).toBe(false);
  });

  it('실행 경로는 폴더 이름만 보여 준다', () => {
    expect([policyLabel('ppo'), policyLabel('ppo/env-v3/dash-a_s0')]).toEqual(['PPO', 'dash-a_s0']);
  });
});
