const id=location.hash.slice(1);
const $=id=>document.getElementById(id);
const reference=id==='reference';
const r=GALLERY.rows.find(r=>r.id===id);
if(reference||r?.available){
  const title=reference?'Original reference':r.modelName+' · '+r.effort[0].toUpperCase()+r.effort.slice(1);
  document.title='Source · '+title;
  $('title').textContent=title;
  $('metadata').textContent=reference?'Rapier reference · physics.mjs':r.loc+' normalized lines · '+r.canonicalBytes.toLocaleString()+' formatted bytes · '+r.canonicalBits.toLocaleString()+' formatted bits · '+r.bytes.toLocaleString()+' source bytes · '+r.source;
  $('play').href='index.html?tab=renders#'+id;
  $('download').href=reference?'viewer/reference/physics.mjs':r.source;
  $('download').download=reference?'physics.mjs':'kernel.mjs';
  if(!reference)$('sha').textContent='SHA-256  '+r.sourceSha256;
  const url=reference?RUNTIME.reference.imports.physics:RUNTIME.kernels[id];
  const code=new TextDecoder('utf-8',{ignoreBOM:true}).decode(Uint8Array.from(atob(url.split(',')[1]),c=>c.charCodeAt(0)));
  $('code').textContent=reference?code.replace("'rapier'","'./vendor/rapier.mjs'"):code;
}else{
  $('title').textContent='This submission is unavailable.';
  $('download').hidden=true;
}
