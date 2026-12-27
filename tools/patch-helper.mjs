import { spawnSync } from 'node:child_process';
import { readFileSync } from 'node:fs';
import path from 'node:path';

// Keep the native implementation and the caller's existing OS sandbox.
const helper = process.env.TOWER_CODEX_BIN || 'codex';
const args = process.argv.slice(2);
const fail = message => { console.error(`apply_patch: ${message}`); process.exit(1); };
if (args.length > 1) fail('Pass one patch argument, or supply the patch on stdin.');
const patch = args[0] ?? readFileSync(0, 'utf8');
const cwd = process.cwd();

// Reject explicit targets outside this workspace before invoking the helper.
// The inherited OS sandbox remains responsible for resolved symlink boundaries.
for (const match of patch.matchAll(/^\*\*\* (?:Add File|Delete File|Update File|Move to): (.+)$/gm)) {
  const target = match[1].replace(/\r$/, '');
  if (/^[a-z][a-z0-9+.-]*:/i.test(target)) fail('Use a filesystem path, not a URI.');
  const relative = path.relative(cwd, path.resolve(cwd, target));
  if (!relative || relative === '..' || relative.startsWith(`..${path.sep}`) || path.isAbsolute(relative)) {
    fail(`Target must stay inside the current directory: ${target}`);
  }
}

const result = spawnSync(helper, ['--codex-run-as-apply-patch', patch], { cwd, stdio: 'inherit' });
if (result.error) fail(result.error.message);
process.exitCode = result.status ?? 1;
