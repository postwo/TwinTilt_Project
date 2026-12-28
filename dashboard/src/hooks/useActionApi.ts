import { useEffect, useState } from 'react';
import { startPolling } from '../domain/polling';

/** 상태를 되풀이해 가져오고 {action, request}를 보낸다. send는 성공하면 새 상태를, 실패하면 null을 준다. */
export function useActionApi<State, Action extends string>(url: string, periodMs: number) {
  const [state, setState] = useState<State | null>(null);
  const [online, setOnline] = useState(false);
  const [error, setError] = useState<string | null>(null);
  const [busy, setBusy] = useState(false);
  useEffect(
    () =>
      startPolling<State>({
        url,
        periodMs,
        onData: (data) => {
          setState(data);
          setOnline(true);
        },
        onError: () => setOnline(false),
      }),
    [url, periodMs],
  );

  const send = async (action: Action, request?: object): Promise<State | null> => {
    setBusy(true);
    setError(null);
    try {
      const response = await fetch(url, {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({ action, request }),
      });
      const body = await response.json();
      if (!response.ok) throw new Error(body.error ?? `HTTP ${response.status}`);
      setState(body);
      return body;
    } catch (reason) {
      setError(reason instanceof Error ? reason.message : String(reason));
      return null;
    } finally {
      setBusy(false);
    }
  };
  return { state, online, error, busy, send };
}
