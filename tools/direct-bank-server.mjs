import { execFile } from 'node:child_process';
import { access, readFile } from 'node:fs/promises';
import { homedir } from 'node:os';
import { join, isAbsolute } from 'node:path';
import { fileURLToPath } from 'node:url';

const script = fileURLToPath(new URL('./direct-bank/serve.py', import.meta.url));
const failure = (status, message) => Object.assign(new Error(message), {status});

// The operator controls the interpreter. No client-supplied paths or commands.
// A short-lived process releases all tensors after a run and can be cancelled.
export async function inferDirectBank(packet, signal, predict = false) {
  const config = join(homedir(), '.config', 'echomap', 'direct-python');
  const python = process.env.ECHOMAP_DIRECT_PYTHON ||
    (await readFile(config, 'utf8').catch(() => '')).trim() || 'python3';
  const awake = join(homedir(), '.local', 'bin', 'research-awake');
  const guarded = process.platform === 'darwin' && await access(awake).then(() => true, () => false);
  const args = [python, '-B', script];
  if (predict) args.push('--forecast');
  const command = guarded ? awake : args.shift();
  if (python !== 'python3' && !isAbsolute(python)) throw failure(503, 'Set an absolute ECHOMAP_DIRECT_PYTHON path.');
  return new Promise((resolve, reject) => {
    const child = execFile(command, args, { signal, timeout: 150000, maxBuffer: 1024 * 1024 },
      (error, stdout) => {
        if (error?.code === 2) return reject(failure(400, 'Check the Direct measurement packet.'));
        if (error) return reject(failure(503, 'Check the EchoMap Python environment with PyTorch and NumPy, then retry.'));
        try { resolve(JSON.parse(stdout)); }
        catch { reject(failure(502, 'The Direct receiver returned an incomplete response.')); }
      });
    child.stdin.on('error', () => {}); // Process exit is handled by execFile.
    child.stdin.end(JSON.stringify(packet));
  });
}

export function validBankPacket(packet) {
  if (!packet || Object.keys(packet).sort().join(',') !== 'anchor,d,heading,n,r') return false;
  const {n,anchor,heading,d,r} = packet, pairs = n * (n - 1) / 2;
  const finite = v => Number.isFinite(v) && Math.abs(v) <= 1e6;
  const row = (a, length) => Array.isArray(a) && a.length === length;
  return [3, 10].includes(n) && row(anchor, 2) && anchor.every(finite) &&
    finite(heading) && Math.abs(heading) <= Math.PI &&
    Array.isArray(d) && d.length >= 1 && d.length <= 100 && row(r, d.length) &&
    d.every(a => row(a, pairs) && a.every(finite)) &&
    r.every(a => row(a, pairs) && a.every(list => Array.isArray(list) &&
      list.every(v => finite(v) && v > 0)));
}
