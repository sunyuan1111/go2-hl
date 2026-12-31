let worker = null;
let seq = 0;
const pending = new Map();

function getWorker() {
  if (!worker) {
    worker = new Worker(new URL('./sim-worker.js', import.meta.url), { type: 'module' });
    worker.onmessage = (ev) => {
      const msg = ev.data;
      const job = pending.get(msg.id);
      if (!job) return;
      if (msg.status) {
        if (job.onStatus) job.onStatus(msg.status);
        return;
      }
      pending.delete(msg.id);
      if (msg.ok) job.resolve({ meta: msg.meta, buffer: msg.buffer });
      else job.reject(new Error(msg.error || 'WASM simulation failed'));
    };
    worker.onerror = (err) => {
      for (const job of pending.values()) job.reject(err);
      pending.clear();
      worker = null;
    };
  }
  return worker;
}

export function runWasm(type, payload, onStatus) {
  const id = ++seq;
  return new Promise((resolve, reject) => {
    pending.set(id, { resolve, reject, onStatus });
    getWorker().postMessage({ id, type, payload });
  });
}
