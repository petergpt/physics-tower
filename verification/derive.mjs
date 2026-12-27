// Return all generated files in memory. Never import or execute a submission.
import assert from 'node:assert/strict';
import {readFile} from 'node:fs/promises';
import {join} from 'node:path';

function replace(text,search,value){
  assert.equal(text.split(search).length,2,'Expected one match for '+search);
  return text.replace(search,()=>value);
}
const moduleURL=text=>'data:text/javascript;base64,'+Buffer.from(text).toString('base64');
const binding=(name,value)=>'const '+name+'='+JSON.stringify(value)+';\n';
export async function derive(target,data){
  const files={};
  const put=(p,v)=>{files[p]=v;};
  const local=p=>readFile(join(target,'viewer',p),'utf8');
  const vendor=p=>local('runtime/vendor/'+p);
  const runtime={
    common:{
      three:moduleURL((await vendor('three.module.js')).replaceAll("'./three.core.js'","'three-core'")),
      'three-core':moduleURL(await vendor('three.core.js')),
      'orbit-controls':moduleURL(await vendor('OrbitControls.js')),
      rounded:moduleURL(await vendor('RoundedBoxGeometry.js'))
    },kernels:{}
  };
  for(const row of data.rows.filter(r=>r.available)){
    runtime.kernels[row.id]=moduleURL(await readFile(join(target,row.source)));
  }
  for(const ref of [false,true]){
    const base=ref?'reference/':'runtime/';
    const phys=ref?'physics.mjs':'scene.mjs';
    const html=(await local(base+'index.html'))
      .replace(/<script type="importmap">.*?<\/script>/,'')
      .replace('<script type="module" src="app.mjs"></script>','')
      .replace('<head>',"<head>\n<meta http-equiv=\"Content-Security-Policy\" content=\"default-src 'none'; style-src 'unsafe-inline'; script-src 'unsafe-inline' data: 'wasm-unsafe-eval'; img-src data: blob:; connect-src 'none'; base-uri 'none'; form-action 'none'\">");
    const app=(await local(base+'app.mjs'))
      .replace("'./vendor/OrbitControls.js'","'orbit-controls'")
      .replace("'./vendor/RoundedBoxGeometry.js'","'rounded'")
      .replace("'./"+phys+"'","'physics'");
    const physics=(await local(base+phys))
      .replace("'./kernel.mjs'","'kernel'").replace("'./vendor/rapier.mjs'","'rapier'");
    const imports={app:moduleURL(app),physics:moduleURL(physics)};
    if(ref)imports.rapier=moduleURL((await local(base+'vendor/rapier.mjs')).replace(/\/\/# sourceMappingURL=.*$/m,''));
    runtime[ref?'reference':'model']={html:replace(html,'<link rel="stylesheet" href="styles.css">','<style>'+await local(base+'styles.css')+'</style>'),imports};
  }
  await put('viewer/runtime.js',binding('RUNTIME',runtime));
  await put('viewer/data.js',binding('GALLERY',data));
  const csvFields={
    id:r=>r.id,model:r=>r.modelName,model_id:r=>r.model,effort:r=>r.effort,attempt_number:r=>r.repetition,eligible_attempts:r=>r.eligibleAttempts,
    harness:r=>r.harness,provider:r=>r.provider,cohort:r=>r.cohort,status:r=>r.status,comparison:r=>r.comparison,
    normalized_loc:r=>r.loc,canonical_loc:r=>r.canonicalLoC,avg_chars_per_line:r=>r.averageLineLength,
    canonical_characters:r=>r.canonicalCharacters,canonical_bytes:r=>r.canonicalBytes,canonical_bits:r=>r.canonicalBits,source_bytes:r=>r.bytes,source_bits:r=>r.sourceBits,
    elapsed_seconds:r=>r.durationSeconds,active_seconds:r=>r.timing?.activeSeconds,interruption_seconds:r=>r.timing?.interruptionSeconds,
    api_retry_events:r=>r.timing?.apiRetryEvents,phases:r=>r.timing?.phaseCount,stalled_tool_seconds_estimate:r=>r.timing?.stalledToolSecondsEstimate,
    output_tokens:r=>r.usage?.output_tokens,reasoning_output_tokens:r=>r.usage?.reasoning_output_tokens,
    input_tokens:r=>r.usage?.input_tokens,cached_input_tokens:r=>r.usage?.cached_input_tokens,cache_write_input_tokens:r=>r.usage?.cache_write_input_tokens,
    usage_source:r=>r.usageAudit?.source??r.harness,started_at_utc:r=>r.startedAt,ended_at_utc:r=>r.endedAt,
    prompt_variant:r=>r.promptVariant,prompt_sha256:r=>r.promptSha256,starter_prompt_sha256:r=>r.starterPromptSha256,source:r=>r.source,source_sha256:r=>r.sourceSha256,
    identity_verified:r=>r.identityVerified,viewer:r=>'index.html?tab=renders#'+r.id
  };
  const csv=v=>/["\r\n,]/.test(v)?'"'+v.replaceAll('"','""')+'"':v;
  put('data.csv',[Object.keys(csvFields).join(','),...data.rows.map(r=>Object.values(csvFields).map(f=>csv(String(f(r)??''))).join(','))].join('\r\n')+'\r\n');
  return files;
}
