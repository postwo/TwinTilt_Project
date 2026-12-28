import react from '@vitejs/plugin-react';
import { defineConfig } from 'vite';
import historyApi from './server/historyApi.js';
import mujocoApi from './server/mujocoApi.js';
import realApi from './server/realApi.js';
import trainApi from './server/trainApi.js';

const local = { host: '127.0.0.1', port: 8080, strictPort: true };

export default defineConfig({
  plugins: [react(), historyApi(), mujocoApi(), trainApi(), realApi()],
  base: './',
  server: local,
  preview: local,
  build: { rollupOptions: { input: { live: 'index.html', replay: 'replay.html', history: 'history.html' } } },
});
