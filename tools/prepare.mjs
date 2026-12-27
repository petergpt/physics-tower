// Prepare an isolated set of challenge inputs. No model is started by this tool.
import {homedir} from 'node:os';
import {createHash} from 'node:crypto';
import {mkdir, readFile, writeFile, stat, realpath} from 'node:fs/promises';
import {dirname, join, resolve} from 'node:path';
import {fileURLToPath, pathToFileURL} from 'node:url';
import assert from 'node:assert/strict';

const root=fileURLToPath(new URL('../',import.meta.url));
const sha=bytes=>createHash('sha256').update(bytes).digest('hex');
const isDirectory=async path=>(await stat(path).catch(e=>{if(e.code!=='ENOENT')throw e;}))?.isDirectory();
const shared=['app.mjs','index.html','scene.mjs','smoke.mjs','styles.css',
  'vendor/OrbitControls.js','vendor/RoundedBoxGeometry.js','vendor/three.core.js',
  'vendor/three.module.js','vendor/THREE-LICENSE.txt'];

// Every shared input is fixed. The native patch helper adapts to the local executable.
const frozen={
  "PROMPT.md": "d994b5566d6ec047ab24b1db55f5a92e5b7aecdcfe03fe19c3846d1aa2a3e22f",
  "SPEC.md": "932cc9d10a494b6bb3b734cc1193b0e60fd7233e388358ac86afe8c6b9222abc",
  "app.mjs": "12b58f6e518772f4eff9a65ece7c0b44f4a6cd256b3ef8454db8f7ea46f9a5f1",
  "index.html": "b16f571af9d5b9141d44dc17fc85fdc141fc50336d5c80749db483dddadf1d67",
  "kernel.mjs": "e68db49675e70cb31afbed2910e7a768422265d63c7e9f8afbb7d68cd58ce9df",
  "reference.png": "48d83570b4dbe3d73434247da2b0e09ca22cb4248541e8f757836b726ace4445",
  "scene.mjs": "bc3d581a3ff33cb63775dfed76d026a6928d793a315c6ff5178e4904aea4d2b6",
  "smoke.mjs": "4e5fc74f40abf5622e929a97c862a933565352ecc496359248e5b5926d79413a",
  "styles.css": "40dc15c85ed5d9794edc0e595149f46230c82562f60d57c94bb97a530166dbd5",
  "vendor/OrbitControls.js": "b97879c748170baadeb3fb84cea1ffdf4674e283dc06042f34e2acb95a76042c",
  "vendor/RoundedBoxGeometry.js": "c1b7c9bd2cddff2e3f3a0723f618a3d364a47450e3d25771d21faed88410bec8",
  "vendor/THREE-LICENSE.txt": "bfe119ea4fd413f5f7ca3fcd63adb0c4a073ed39daa2fe7d3e6b769e21272601",
  "vendor/three.core.js": "eb077d2417f61d3e6d9264c317cabc4ea35769ed6b0ab533067292a550784c20",
  "vendor/three.module.js": "c8211c69345d2e9949dc7a8ac969380497aa0600a5a8ac6a459c8cd02dd9cb8a"
};

export const runPolicy=Object.freeze({
  promptVariant:'untimed',wallBudgetMs:null,tokenBudget:null,turnBudget:null
});

// Both the file and the launch text come from this same versioned source.
export async function inputs(){
  const packaged=await isDirectory(join(root,'benchmark'));
  const task=packaged?'benchmark':'starter';
  const runtime=packaged?'viewer/runtime':'starter';
  const promptFile=packaged?'benchmark/PROMPT.md':'PROMPT.md';
  const from=file=>readFile(join(root,file));
  const prompt=await from(promptFile);
  const files=new Map([['PROMPT.md',prompt],
    ['SPEC.md',await from(task+'/SPEC.md')],['reference.png',await from(task+'/reference.png')],
    ['kernel.mjs',await from(task+'/'+(packaged?'blank-kernel.mjs':'kernel.mjs'))]]);
  for(const name of shared)files.set(name,await from(runtime+'/'+name));
  // Use the current standalone executable if present, with a portable PATH fallback.
  const cli=await realpath(join(homedir(),'.codex/packages/standalone/current/bin/codex'))
    .catch(error=>{if(error.code!=='ENOENT' && error.code!=='EACCES')throw error;});
  let helper=(await from('tools/patch-helper.mjs')).toString('utf8');
  if(cli){
    const literal=/^[a-zA-Z0-9_./ -]+$/.test(cli)?"'"+cli+"'":JSON.stringify(cli);
    helper=helper.replace("process.env.TOWER_CODEX_BIN || 'codex'",()=>literal);
  }
  files.set('apply_patch.mjs',Buffer.from(helper));
  const hashes=Object.fromEntries([...files].map(([name,body])=>[name,sha(body)]));
  for(const [name,expected] of Object.entries(frozen)){
    assert.equal(hashes[name],expected,'Unexpected change to benchmark input '+name);
  }
  return {files,hashes,prompt:prompt.toString('utf8')};
}

export async function prepareRun(target){
  if(!target)throw Error('Provide a fresh directory for this attempt.');
  const directory=resolve(target);
  const {files,hashes,prompt}=await inputs();
  await mkdir(dirname(directory),{recursive:true});
  await mkdir(directory); // A second invocation must never replace prior work.
  for(const [name,bytes] of files){
    const path=join(directory,name);
    await mkdir(dirname(path),{recursive:true});
    await writeFile(path,bytes,{flag:'wx'});
    assert.equal(sha(await readFile(path)),hashes[name],name);
  }
  return {...runPolicy,directory,prompt,imagePath:join(directory,'reference.png'),
    promptSha256:hashes['PROMPT.md'],imageSha256:hashes['reference.png'],starterHashes:hashes};
}

export async function cli(argv=process.argv.slice(2)){
  if(argv.length!==1||argv[0].startsWith('-')){
    console.log('Usage: node tools/prepare.mjs <new-directory>');
    if(argv[0]!=='--help')process.exitCode=2;
    return;
  }
  const {prompt,...receipt}=await prepareRun(argv[0]);
  console.log(JSON.stringify(receipt,null,2));
}
if(process.argv[1] && pathToFileURL(resolve(process.argv[1])).href===import.meta.url)await cli();

