// Check the untimed collection and recompute scores without executing submissions.
import {readmeResults} from './readme.mjs';
import {derive} from "./derive.mjs";
// Run with Node.js 22 or newer. No installation, network or browser is needed.
import {readFileSync,readdirSync} from 'node:fs';
import {createHash} from 'node:crypto';
import assert from 'node:assert/strict';
import {createRequire} from 'node:module';
import {fileURLToPath} from 'node:url';
import {join} from 'node:path';
import {compileFunction} from 'node:vm';
const root=fileURLToPath(new URL('../',import.meta.url));
const get=p=>readFileSync(join(root,p));
const sha=bytes=>createHash('sha256').update(bytes).digest('hex');
const json=p=>JSON.parse(get(p));
const list=(p='')=>readdirSync(join(root,p),{withFileTypes:true}).flatMap(e=>{
  if ((!p && e.name==='.git') || ['.DS_Store','Thumbs.db'].includes(e.name)) return [];
  const rel=[p,e.name].filter(Boolean).join('/');
  assert(!e.isSymbolicLink(),'Unexpected symlink '+rel);
  return e.isDirectory()?list(rel):[rel];
});
const checksum='SHA256SUMS.txt';
const seen=new Set();
for(const line of get(checksum).toString().trim().split(/\r?\n/)){
  const m=line.match(/^([a-f0-9]{64})  ([a-zA-Z0-9_.\/-]+)$/);
  assert(m&&!m[2].startsWith('/')&&!m[2].split('/').includes('..')&&!seen.has(m[2]),'Invalid manifest');
  assert.equal(sha(get(m[2])),m[1],m[2]+' differs from the manifest');
  seen.add(m[2]);
}
assert.deepEqual(list().sort(),[...seen,checksum].sort(),'File list differs from manifest');
const data=json('data.json');
const main=data.rows;
const efforts=['low','medium','high','xhigh','max'];
const allowed=new Map([
  ['claude-opus-5-6',efforts],['claude-fable-5-2',efforts],['gpt-6.3-astra',[...efforts,'persistent']],
  ['claude-fable-5-1',efforts],['claude-sonnet-5-5',efforts],['gpt-6.2-astra',efforts],
  ['particle-ai/particle-1',['low','high','max']],['gpt-6.2-sol',efforts]
]);
assert.equal(main.length,39);
assert.equal(data.summary.completed,main.length);
assert.equal(data.summary.eligibleAttempts,47);
assert.equal(data.method.eligibleAttempts,main.reduce((n,r)=>n+r.eligibleAttempts,0));
assert.equal(data.method.eligibleAttempts,47);
assert.equal(data.summary.comparisonRuns,39);
assert.equal(data.method.settings,39);
assert.equal(main.filter(r=>r.comparison).length,39);
assert.deepEqual(data.models.map(m=>m.model),[...allowed.keys()]);
assert.equal(new Set(main.map(r=>r.id)).size,main.length);
assert.equal(new Set(main.map(r=>r.sourceSha256)).size,main.length);
assert.equal(sha(get('verification/formatter.cjs')),data.method.formatterSha256);
assert.equal(sha(get('benchmark/reference.png')),data.method.imageSha256);
assert.equal(sha(get('benchmark/SPEC.md')),data.method.specSha256);
assert.equal(data.method.promptSha256,'d994b5566d6ec047ab24b1db55f5a92e5b7aecdcfe03fe19c3846d1aa2a3e22f');
assert.equal(sha(get('benchmark/PROMPT.md')),data.method.promptSha256);
const shared=data.method.sharedInputSha256;
assert.equal(Object.keys(shared).length,14);
assert.equal(shared['PROMPT.md'],data.method.promptSha256);
for(const [path,hash] of Object.entries(shared)){
  const input=path==='kernel.mjs'?'benchmark/blank-kernel.mjs':
    ['PROMPT.md','SPEC.md','reference.png'].includes(path)?'benchmark/'+path:'viewer/runtime/'+path;
  assert.equal(sha(get(input)),hash,'Starter file changed: '+path);
}
for(const m of data.models){
  const group=main.filter(r=>r.model===m.model);
  assert.deepEqual(group.filter(r=>r.comparison).map(r=>r.effort),allowed.get(m.model));
  assert.equal(group.length,m.efforts.length);
  for (const r of group) {
    const repeated=m.model==='gpt-6.2-astra'||(m.model==='claude-fable-5-1'&&['low','medium'].includes(r.effort))
      ||(m.model==='gpt-6.3-astra'&&r.effort==='persistent');
    assert.equal(r.eligibleAttempts,repeated?2:1);
    assert(r.repetition>=1 && r.repetition<=r.eligibleAttempts);
  }
  assert.deepEqual(m.efforts,allowed.get(m.model));
  for (const r of group) assert.equal(r.modelName,m.modelName);
}
for (const c of data.method.cohorts) assert.equal(c.included,main.filter(r=>r.cohort===c.id).length,c.id);
assert.equal(data.method.cohorts.reduce((n,c)=>n+c.included,0),main.length);
for (const [file,body] of Object.entries(await derive(root,data))){
  assert.equal(sha(Buffer.from(body)),sha(get(file)),file+' is inconsistent with source files');
}
// The pinned bundle looks up the Playwright JSX import directory even for
// plain JS. No submission contains JSX. Resolve that optional path locally.
const require=createRequire(import.meta.url);
const formatter=join(root,'verification/formatter.cjs');
const load=(name)=>require(name);
load.resolve=(name,...args)=>name==='playwright'?formatter:require.resolve(name,...args);
const mod={exports:{}};
compileFunction(get('verification/formatter.cjs').toString(),['exports','require','module','__filename','__dirname'],{filename:formatter})(mod.exports,load,mod,formatter,join(root,'verification'));
const babel=mod.exports;
const args=process.argv.slice(2);
const exportId=args[1];
if(args.length && (args.length!==2 || args[0]!=='--formatted' || !main.some(r=>r.id===exportId))){
  console.error('Usage: node verification/verify.mjs [--formatted <submission-id>]');
  process.exit(2);
}
let formatted;
const sources=new Set();
function check(r){
  assert(seen.has(r.source));assert(!sources.has(r.source));sources.add(r.source);
  const source=get(r.source);
  assert.equal(sha(source),r.sourceSha256,r.id);
  assert.equal(source.length,r.bytes,r.id);
  const text=source.toString('utf8');
  assert(Buffer.from(text).equals(source));
  const ast=babel.babelParse(text,'kernel.mjs',true);
  const raw=(ast.comments||[]).sort((a,b)=>b.start-a.start)
    .reduce((s,c)=>s.slice(0,c.start)+' '+s.slice(c.end),text);
  const canonical=babel.babelTransform(raw,'kernel.mjs',true,[],[]).code
    .replace(/^\/\/# sourceMappingURL=.*(?:\r?\n)?/gm,'').trim();
  const lines=canonical.split(/\r?\n/).filter(s=>s.trim());
  const normalized=lines.reduce((sum,s)=>sum+Math.max(1,Math.ceil(Buffer.byteLength(s)/100)),0);
  const chars=lines.reduce((sum,s)=>sum+Array.from(s).length,0);
  assert.equal(lines.length,r.canonicalLoC,r.id+' canonical lines');
  assert.equal(normalized,r.loc,r.id+' normalized lines');
  assert.equal(chars,r.canonicalCharacters,r.id+' characters');
  assert.equal(chars/lines.length,r.averageLineLength,r.id+' mean line length');
  assert.equal(Buffer.byteLength(canonical),r.canonicalBytes,r.id+' canonical bytes');
  if(r.id===exportId) formatted=canonical;
  assert.equal(sha(get(r.promptFile)),r.promptSha256,r.id+' prompt');
}
for(const r of main){
  assert(allowed.get(r.model)?.includes(r.effort),r.id);
  assert(r.available && r.metrics.status==='measured');
  assert.equal(r.promptVariant,'untimed');
  assert.equal(r.promptFile,'benchmark/PROMPT.md');
  assert.equal(r.promptSha256,data.method.promptSha256);
  assert.equal(r.starterPromptSha256,r.promptSha256);
  assert.equal(r.wallBudgetMs,null);
  assert.equal(r.canonicalBits,8*r.canonicalBytes);
  assert.equal(r.sourceBits,8*r.bytes);
  assert.equal(r.metrics.normalizedLoC,r.loc);
  assert.equal(r.metrics.canonicalLoC,r.canonicalLoC);
  const slug=r.modelName.toLowerCase().replaceAll(' ','-');
  const folder=r.effort;
  assert.equal(r.source,'submissions/'+slug+'/'+folder+'/kernel.mjs');
  assert.equal(r.id,slug+'-'+folder);
  check(r);
  assert.equal(r.status,'completed');
  assert(r.terminal&&r.identityVerified);
  assert.equal(r.usage.output_tokens,r.phases.reduce((n,p)=>n+p.outputTokens,0));
  assert.equal(r.usage.reasoning_output_tokens,r.phases.reduce((n,p)=>n+p.reasoningTokens,0));
  const time=r.timing,ms=n=>Math.round(n*1000);
  assert.equal(ms(time.elapsedSeconds),ms(r.durationSeconds));
  assert.equal(ms(time.activeSeconds)+ms(time.interruptionSeconds),ms(time.elapsedSeconds));
  assert.equal(time.phaseCount,r.phases.length);
  const pause=r.recovery?.pause;
  if(pause)assert.equal(Date.parse(pause.endedAt)-Date.parse(pause.startedAt),ms(time.pausedSeconds));
  assert.equal(r.phases.reduce((n,p)=>n+(p.transportOnly?0:ms(p.durationSeconds)),0)-ms(time.pausedSeconds??0),ms(time.activeSeconds));
  if(r.harness==='Claude Code')assert.equal(r.phases.reduce((n,p)=>n+p.apiRetryEvents,0),time.apiRetryEvents);
}
assert.deepEqual(list('submissions').sort(),[...sources].sort());
const results=readmeResults(main);
const readme=get('README.md').toString('utf8');
assert(readme.includes(results.summary+'\n'),'README summary differs from the measured submissions');
assert(readme.includes(results.all+'\n'),'README results differ from the measured submissions');
assert.equal(get('media/build-effort.svg').toString('utf8'),results.chart,'Build effort chart differs from the measured submissions');
if(exportId){
  // A trailing newline would change the byte count.
  process.stdout.write(formatted);
}else{
  console.log('Verified '+seen.size+' file checksums and '+main.length+' untimed submissions from '+allowed.size+' models.');
  console.log('Offline modules, CSV, README tables, effort chart, scores, bytes, bits, token totals and times match.');
}
