import type { Plugin } from 'vite';
import type { RealState } from '../src/domain/real';

export interface RobotConfig {
  program: string;
  plate_program: string;
  home_vel_percent: number;
  lift_mm: number;
  args: string[];
  policies: Record<string, { path: string; sha256: string }>;
}
export interface Robot {
  start(options?: { algo?: string; episodes?: number; confirmed?: boolean }): void;
  placed(): void;
  ball(): void;
  anyway(): void;
  stop(): void;
  lower(): void;
  status(): RealState;
}
export function busyProgram(): string | null;
export function readLog(raw: string, sent?: number): Omit<NonNullable<RealState['session']>, 'algo' | 'episodes' | 'stopping' | 'held'>;
export function readHeights(text: string): number[];
export function createRobot(options: { config: RobotConfig; busy?: () => string | null; logDir?: string }): Robot;
export default function realApi(): Plugin;
