// Keep the five comparison slots (including aliases and unavailable settings).
// A supplementary effort is shown only for the model that actually ran it.
const standardEfforts = ['low', 'medium', 'high', 'xhigh', 'max'];
function displayEfforts(model) {
  return [...new Set([...standardEfforts, ...(model?.efforts ?? [])])];
}

// Keep repeat runs distinct without introducing another model or effort.
// Only charts and playback controls need slots for unsupported settings.
function effortRows(model, rows, placeholders = true) {
  const levels = placeholders ? displayEfforts(model) : model.efforts;
  const own = rows.filter(r => r.model === model?.model);
  return levels.flatMap(level => {
    const matches = own.filter(r => r.effort === level)
      .sort((a, b) => (a.repetition ?? 1) - (b.repetition ?? 1));
    if (!matches.length && placeholders) return [{level, name: level}];
    return matches.map(row => ({level, row, name: runLabel(row, matches)}));
  });
}

function orderedRuns(models, rows) {
  return models.flatMap(model => effortRows(model, rows, false).map(slot => slot.row));
}

function runLabel(row, rows) {
  const repeated = rows.some(other => other.model === row.model && other.effort === row.effort && other.id !== row.id);
  return repeated ? row.effort + ' ' + (row.repetition ?? 1) : row.effort;
}

// The URL holds chart preferences. The complete result set stays available
// to Renders, Data and the original exports.
function readModels(params, models) {
  const ids = models.map(m => m.model);
  if (!params.has('models')) return new Set(ids);
  const selected = new Set(params.getAll('models').flatMap(value => value.split(',')));
  return new Set(ids.filter(id => selected.has(id)));
}

function writeModels(params, models, selected) {
  const ids = models.map(m => m.model).filter(id => selected.has(id));
  if (ids.length === models.length) params.delete('models');
  else params.set('models', ids.join(','));
}

// Reordering a subset leaves the other models in the same slots. Only IDs
// whose positions changed need to be in the link, even with all models shown.
function placeInSlots(order, ids) {
  const slots = new Set(ids);
  let next = 0;
  return order.map(id => slots.has(id) ? ids[next++] : id);
}

function readOrder(params, models) {
  const ids = models.map(m => m.model);
  const requested = new Set(params.getAll('order').flatMap(value => value.split(',')));
  return placeInSlots(ids, [...requested].filter(id => ids.includes(id)));
}

function writeOrder(params, models, order) {
  const moved = order.filter((id, index) => id !== models[index].model);
  if (moved.length) params.set('order', moved.join(','));
  else params.delete('order');
}

function moveModel(order, selected, from, to) {
  const visible = order.filter(id => selected.has(id));
  const start = visible.indexOf(from), end = visible.indexOf(to);
  if (start < 0 || end < 0 || start === end) return order;
  visible.splice(start, 1);
  visible.splice(end, 0, from);
  return placeInSlots(order, visible);
}

// Use the fewest rows that fit, spreading any spare slots across them.
// Half-column offsets let a shorter row sit in the centre at the same scale.
function gridLayout(count, width, gap, minWidth) {
  if (!count) return {columns: 0, starts: []};
  const capacity = Math.max(1, Math.floor((width + gap) / (minWidth + gap)));
  const rows = Math.ceil(count / capacity);
  const columns = Math.ceil(count / rows);
  const starts = [];
  for (let row = 0; row < rows; row++) {
    const size = Math.ceil((count - starts.length) / (rows - row));
    const offset = columns - size;
    for (let i = 0; i < size; i++) starts.push(1 + offset + 2 * i);
  }
  return {columns, starts};
}

// Display time in minutes while plotting raw seconds. Keep the zero baseline
// and round up in increments of about 5–10% of the selected maximum.
function chartAxis(maximum, metric, requested = null) {
  const unit = metric === 'durationSeconds' ? 60 : 1;
  const precision = ['loc', 'canonicalBytes', 'outputTokens'].includes(metric) ? 1 : 10;
  const peak = maximum / unit;
  const minimum = Math.max(1, Math.ceil(peak * precision)) / precision;
  const base = 10 ** Math.floor(Math.log10(minimum));
  const step = Math.max(1 / precision, base * (minimum >= 5 * base ? .5 : minimum >= 2 * base ? .2 : .1));
  const autoMax = Number((Math.ceil(minimum / step) * step).toFixed(1));
  const customMax = Number.isFinite(requested) && requested >= minimum &&
    Number.isSafeInteger(requested * precision) ? requested : null;
  return {scale: (customMax ?? autoMax) * unit, autoMax, customMax, minimum, increment: 1 / precision};
}

// Count the terminal build once. Reasoning, where itemized, is already part of output.
function plottedValue(row, key) {
  if (key === 'outputTokens') {
    const value = row?.usage?.output_tokens;
    return row?.status === 'completed' && row.terminal !== false && row.available !== false &&
      Number.isSafeInteger(value) && value > 0 ? value : null;
  }
  return key === 'durationSeconds' && !row?.available ? null : row?.[key];
}

function chartData(data, selected, metric, order = data.models.map(m => m.model), limit = null) {
  const byId = new Map(data.models.map(m => [m.model, m]));
  const models = order.filter(id => selected.has(id)).map(id => byId.get(id));
  const rows = data.rows.filter(r => r.comparison && selected.has(r.model));
  const measured = rows.filter(r => Number.isFinite(plottedValue(r, metric)));
  const values = measured.map(r => plottedValue(r, metric)).sort((a, b) => a - b);
  const count = values.length;
  const partial = measured.filter(r => r.terminal && r.status !== 'completed').length;
  const maximum = values.at(-1) ?? 0;
  const axis = chartAxis(maximum, metric, limit);
  const guides = count ? [
    {key: 'lowest', label: 'Lowest', value: values[0]},
    {key: 'median', label: 'Median', value: (values[Math.floor((count - 1) / 2)] + values[Math.floor(count / 2)]) / 2},
    {key: 'highest', label: 'Highest', value: maximum}
  ] : [];
  return {models, rows, count, partial, axis, guides};
}


function makeScene(row){
  const variant=RUNTIME[row.reference?'reference':'model'];
  const imports={...RUNTIME.common,...variant.imports};
  if(!row.reference)imports.kernel=RUNTIME.kernels[row.id];
  const scripts='<script type="importmap">'+JSON.stringify({imports})+'<\/script><script type="module">import "app";<\/script>';
  return variant.html.replace('</head>',scripts+'</head>');
}
document.body.classList.toggle('standalone',new URLSearchParams(location.search).get('player')==='1');
const changeURL=url=>{
  try { history.replaceState(null,'',url); }
  catch { /* Some browsers restrict the History API on local files. */ }
};


const $=id=>document.getElementById(id);
const labels=Object.fromEntries(GALLERY.models.map(m=>[m.model,m.modelName]));
const harnessName = row => [row.harness || 'Codex', row.provider].filter(Boolean).join(' · ');
const label=m=>labels[m]||m,number=n=>n==null?'—':n.toLocaleString();
const decimal=n=>n==null?'—':n.toLocaleString(undefined,{minimumFractionDigits:1,maximumFractionDigits:1});
const compactTokens=n=>n==null?'—':n>=1e6?(n/1e6).toFixed(2)+'M':n>=1000?(n/1000).toFixed(1)+'k':number(n);
const duration=n=>{
  if (n==null) return '—';
  const seconds=Math.round(n);
  if(seconds>=3600)return Math.floor(seconds/3600)+'h '+Math.floor(seconds%3600/60)+'m '+seconds%60+'s';
  return seconds<60 ? seconds+'s' : Math.floor(seconds/60)+'m '+seconds%60+'s';
};
function timingDetail(t){
  if(!t)return 'Elapsed time includes thinking and tool use.';
  const parts=[(t.asOf?'Elapsed so far':'Elapsed')+' '+duration(t.elapsedSeconds),'Active '+duration(t.activeSeconds)];
  if(t.interruptionSeconds)parts.push('Interrupted '+duration(t.interruptionSeconds));
  if(t.apiRetryEvents!=null)parts.push(number(t.apiRetryEvents)+' API '+(t.apiRetryEvents===1?'retry':'retries'));
  if(t.stalledToolSecondsEstimate)parts.push('Includes about '+duration(t.stalledToolSecondsEstimate)+' in a stalled test');
  if(t.pausedSeconds)parts.push('Battery pause '+duration(t.pausedSeconds));
  if(t.asOf)parts.push((t.paused?'Paused at ':'Updated ')+t.asOf.slice(11,19)+' UTC');
  return parts.join(' · ');
}
function displayTime(row){
  const t=row.timing;
  $('duration').textContent=duration(t?.elapsedSeconds??row.durationSeconds);
  $('duration-metric').classList.toggle('long',(t?.elapsedSeconds??row.durationSeconds)>=3600);
  $('duration-label').textContent=t?.paused?'paused':t?.asOf?'elapsed so far':'elapsed time';
  $('duration-metric').title=timingDetail(t);
  $('duration').setAttribute('aria-label',timingDetail(t));
}
function displayTimeCells(tr,t){
  const cells={elapsed:duration(t?.elapsedSeconds),active:duration(t?.activeSeconds),
    interrupted:duration(t?.interruptionSeconds),retries:number(t?.apiRetryEvents)};
  for(const [key,value] of Object.entries(cells)){
    const cell=tr.querySelector('.'+key);
    cell.textContent=value;
    cell.title=timingDetail(t);
  }
  tr.classList.toggle('interrupted-run',!!t?.interruptionSeconds);
  tr.classList.toggle('affected',!!(t?.interruptionSeconds||t?.stalledToolSecondsEstimate||t?.apiRetryEvents));
  tr.dataset.pause=t?.interruptionSeconds??0;
  tr.dataset.retryCount=t?.apiRetryEvents??0;
}
function filterData(){
  const only=new URLSearchParams(location.search).get('interruptions')==='1';
  const rows=Array.from($('rows').children).sort((a,b)=>Number(a.dataset.order)-Number(b.dataset.order));
  if(only)rows.sort((a,b)=>Number(b.dataset.pause)-Number(a.dataset.pause)||Number(b.dataset.retryCount)-Number(a.dataset.retryCount));
  for(const tr of rows)tr.hidden=only&&!tr.classList.contains('affected');
  $('rows').append(...rows);
  $('rows').closest('.table-wrap').scrollTop=0;
  $('interruption-count').textContent=rows.filter(tr=>tr.classList.contains('affected')).length;
  $('interruption-filter').setAttribute('aria-pressed',String(only));
  $('data-title').textContent=only?'Affected runs':'Every run';
}
$('interruption-filter').onclick=()=>{
  const url=new URL(location);
  if(url.searchParams.has('interruptions'))url.searchParams.delete('interruptions');
  else url.searchParams.set('interruptions','1');
  changeURL(url);
  filterData();
};
const recoveryNote=r=>r.recovery?.kind==='same-session-provider-error-continuation'?'Resumed after provider error':r.interventions?.some(i=>i.kind==='terminated-infinite-loop-test')?'Stalled test interrupted':'';
const status=r=>recoveryNote(r)||'Completed';
const chartMetrics={
  loc:{title:'Lines of code',unit:'lines',format:number,bar:number,axis:number,range:scale=>`0–${number(scale)} lines of code`,describe:value=>value+' normalized lines of code'},
  canonicalBytes:{title:'Formatted bytes',unit:'bytes',format:number,bar:number,axis:number,range:scale=>'0–'+number(scale)+' formatted bytes',describe:value=>number(value)+' UTF-8 bytes after removing comments and formatting'},
  outputTokens:{title:'Reported output tokens',unit:'tokens',format:compactTokens,bar:compactTokens,axis:compactTokens,range:scale=>`0–${number(scale)} reported output tokens`,describe:value=>number(value)+' reported output tokens'},
  durationSeconds:{title:'Elapsed time',unit:'minutes',format:value=>(value/60).toFixed(1)+'m',bar:value=>(value/60).toFixed(1)+'m',axis:value=>number(value/60)+'m',range:scale=>`0–${number(scale/60)} minutes`,describe:duration},
  averageLineLength:{title:'Average line length',unit:'chars per line',format:decimal,bar:decimal,axis:number,range:scale=>`0–${number(scale)} chars per line`,describe:value=>decimal(value)+' characters per canonical line'}
};
const reference={id:'reference',model:'reference',reference:true,available:true};
let saved,selected=null,userSelected=!!location.hash,metric='loc',frameId=null,currentView=new URLSearchParams(location.search).get('tab')||'charts';
let chartModels = new Set(), chartOrder = [], pickerCatalog = '', axisMax = null;

function modelName(id) {
  const fragment = document.createDocumentFragment();
  const logo = id.startsWith('claude-') ? 'claude.png'
    : id.startsWith('particle-ai/') ? 'particle.png'
    : id.startsWith('gpt-') ? 'openai.svg' : null;
  if (logo) {
    const img = document.createElement('img');
    img.src = 'viewer/logos/' + logo;
    img.alt = '';
    img.draggable = false;
    img.width = img.height = 19;
    img.className = 'model-logo';
    img.addEventListener('error', () => img.remove(), {once: true});
    fragment.append(img);
  }
  fragment.append(label(id));
  return fragment;
}

function readChartState() {
  const params = new URLSearchParams(location.search);
  const requestedMetric = params.get('metric');
  metric = Object.hasOwn(chartMetrics, requestedMetric) ? requestedMetric : 'loc';
  chartModels = readModels(params, saved.models);
  chartOrder = readOrder(params, saved.models);
  axisMax = Number(params.get('axisMax')) || null;
}

function updateCharts() {
  charts();
  const url = new URL(location);
  writeModels(url.searchParams, saved.models, chartModels);
  writeOrder(url.searchParams, saved.models, chartOrder);
  if (axisMax === null) url.searchParams.delete('axisMax');
  else url.searchParams.set('axisMax', axisMax);
  if (metric === 'loc') url.searchParams.delete('metric');
  else url.searchParams.set('metric', metric);
  history.replaceState(null, '', url);
}

function setPanel(open, returnFocus = false) {
  $('model-panel').hidden = !open;
  $('model-picker').setAttribute('aria-expanded', String(open));
  if (open) positionItems($('model-options'));
  if (returnFocus) $('model-picker').focus({preventScroll: true});
}

function selectModels(ids) {
  chartModels = new Set(ids);
  axisMax = null;
  updateCharts();
}

function syncPicker() {
  const ids = chartOrder;
  const all = chartModels.size === ids.length;
  const count = chartModels.size + ' / ' + ids.length;
  $('model-picker').disabled = false;
  $('model-total').textContent = all ? ids.length : count;
  $('model-picker').classList.toggle('filtered', !all);
  $('model-all').disabled = all;
  $('model-clear').disabled = !chartModels.size;
  // Keep focus on the active checkbox while the picker is open.
  const key = JSON.stringify(ids);
  if (pickerCatalog !== key) {
    pickerCatalog = key;
    $('model-options').replaceChildren(...ids.map(id => {
      const option = document.createElement('div');
      option.className = 'model-option';
      const name = document.createElement('label');
      const input = document.createElement('input');
      input.type = 'checkbox';
      input.value = id;
      input.addEventListener('change', () => {
        const selected = new Set(chartModels);
        if (input.checked) selected.add(id);
        else selected.delete(id);
        selectModels(selected);
      });
      name.append(input, modelName(id));
      const only = document.createElement('button');
      only.className = 'model-only';
      only.textContent = 'Only';
      only.setAttribute('aria-label', 'Show only ' + label(id));
      only.onclick = () => selectModels([id]);
      option.append(name, only);
      return option;
    }));
  }
  for (const input of $('model-options').querySelectorAll('input')) {
    input.checked = chartModels.has(input.value);
  }
  positionItems($('model-options'));
}

$('model-picker').onclick = () => setPanel($('model-panel').hidden);
$('model-done').onclick = () => setPanel(false, true);
$('model-all').onclick = () => selectModels(saved.models.map(m => m.model));
$('model-clear').onclick = () => selectModels([]);
$('restore-models').onclick = () => {
  selectModels(saved.models.map(m => m.model));
  $('model-picker').focus();
};
function setAxisPanel(open, returnFocus = false) {
  $('axis-panel').hidden = !open;
  $('axis-toggle').setAttribute('aria-expanded', String(open));
  if (open) {
    $('axis-max').value = axisMax ?? $('axis-max').placeholder;
    $('axis-max').focus();
    $('axis-max').select();
  } else if (returnFocus) $('axis-toggle').focus({preventScroll: true});
}
function syncAxis(axis, count) {
  axisMax = count ? axis.customMax : null;
  $('axis-control').hidden = !count;
  const toggle = $('axis-toggle');
  const range = chartMetrics[metric].range(axis.scale);
  toggle.textContent = 'Axis ' + chartMetrics[metric].axis(axis.scale);
  toggle.classList.toggle('custom', axisMax !== null);
  toggle.title = 'Adjust the shared axis · ' + range + (axisMax === null ? ' · Auto' : ' · Custom');
  $('axis-unit').textContent = '(' + chartMetrics[metric].unit + ')';
  const input = $('axis-max');
  input.min = axis.minimum;
  input.step = axis.increment;
  input.placeholder = axis.autoMax;
  $('axis-help').textContent = 'Minimum ' + number(axis.minimum);
}
$('axis-toggle').onclick = () => setAxisPanel($('axis-panel').hidden);
$('axis-panel').onsubmit = event => {
  event.preventDefault();
  axisMax = $('axis-max').valueAsNumber;
  setAxisPanel(false, true);
  updateCharts();
};
$('axis-auto').onclick = () => {
  axisMax = null;
  setAxisPanel(false, true);
  updateCharts();
};
document.addEventListener('pointerdown', event => {
  if (!event.target.closest('#axis-panel, #axis-toggle')) setAxisPanel(false);
});
document.addEventListener('focusin', event => {
  if (!event.target.closest('#axis-panel, #axis-toggle')) setAxisPanel(false);
});
$('order-reset').onclick = () => {
  chartOrder = saved.models.map(m => m.model);
  updateCharts();
  $('model-picker').focus({preventScroll: true});
  $('order-status').textContent = 'Default model order restored.';
};
document.addEventListener('keydown', event => {
  if (event.key !== 'Escape') return;
  if (drag) endDrag();
  else if (!$('axis-panel').hidden) setAxisPanel(false, true);
  else if (!$('model-panel').hidden) setPanel(false, true);
});
const notRun=(model,level)=>saved.models.find(m=>m.model===model)?.supportedEfforts?.includes(level);
const effortAlias=(model,level)=>model==='particle-ai/particle-1'&&['medium','xhigh'].includes(level)?'high':null;
function button(text,active,action){const b=document.createElement('button');b.textContent=text;b.classList.toggle('active',active);b.setAttribute('aria-pressed',String(active));b.onclick=action;return b;}
function show(view){currentView=['renders','charts','data'].includes(view)?view:'renders';if(currentView!=='charts')setPanel(false);for(const name of ['renders','charts','data'])$(name).hidden=name!==currentView;document.querySelectorAll('[data-view]').forEach(b=>b.classList.toggle('active',b.dataset.view===currentView));const url=new URL(location);url.searchParams.set('tab',currentView);changeURL(url);if(currentView==='renders'&&selected)choose(selected,false);else if(frameId){$('demo').removeAttribute('srcdoc');frameId=null;}}
function choose(row,explicit=true){
  if(!row)return;selected=row;if(explicit)userSelected=true;
  const url=new URL(location);url.hash=row.id;changeURL(url);
  $('model-title').textContent=row.reference?'Original reference':label(row.model);
  $('model-title').title=row.reference?'Original unbenchmarked reference':`${harnessName(row)} · ${runLabel(row,saved.rows)}`;
  $('reference').classList.toggle('active',!!row.reference);$('reference').setAttribute('aria-pressed',String(!!row.reference));
  const primary=saved.rows.filter(r=>r.comparison);
  $('models').replaceChildren(...saved.models.map(m=>{
    const sameLevel=primary.find(r=>r.model===m.model && r.effort===row.effort);
    const first=primary.find(r=>r.model===m.model);
    return button(label(m.model),m.model===row.model,()=>choose(m.model===row.model?row:sameLevel||first));
  }));
  const items=row.reference?[]:primary.filter(r=>r.model===row.model);
  $('efforts').replaceChildren(...items.map(r=>{
    const active=r.effort===row.effort;
    const target=active?row:r;
    const b=button('',active,()=>choose(target));
    const name=document.createElement('span'),count=document.createElement('strong');
    name.className='effort-label';name.textContent=r.effort;
    count.className='effort-count';count.textContent=number(target.loc);
    b.append(name,count);b.dataset.level=r.effort;
    b.title=r.effort+' · '+number(target.loc)+' normalized lines';
    b.setAttribute('aria-label',b.title);
    return b;
  }));
  $('efforts').hidden=!!row.reference;$('loc-metric').hidden=!!row.reference;$('bytes-metric').hidden=!!row.reference;$('line-length-metric').hidden=!!row.reference;$('duration-metric').hidden=!!row.reference;$('tokens-metric').hidden=!!row.reference;$('reference-note').hidden=!row.reference;
  $('loc').textContent=number(row.loc);$('formatted-bytes').textContent=number(row.canonicalBytes);displayTime(row);$('tokens').textContent=compactTokens(row.usage?.output_tokens);
  $('line-length').textContent=decimal(row.averageLineLength);$('line-length-metric').title=saved.method.averageLineLength;
  const tokenDetail=row.usage?.output_tokens==null?'Output tokens not reported':number(row.usage.output_tokens)+' output tokens';
  $('tokens').setAttribute('aria-label',tokenDetail);$('tokens-metric').title=tokenDetail+'. Reported for the full build, including reasoning. Tokenization and tool use vary by model.';
  $('run-status').hidden=true;


  $('demo').hidden=!row.available;
  $('demo').title=row.reference?'Original interactive tower reference':'Interactive model-generated tower physics';
  if(row.available){$('open').href='index.html?tab=renders&player=1#'+row.id;$('source').href='source.html#'+row.id;if(frameId!==row.id&&currentView==='renders'){$('demo').srcdoc=makeScene(row);frameId=row.id;}}
  if(!row.reference&&currentView==='renders'){
    const strip=$('efforts'),active=strip.querySelector('.active');
    if(active){const left=active.offsetLeft-3,right=left+active.offsetWidth+6;if(left<strip.scrollLeft)strip.scrollLeft=left;else if(right>strip.scrollLeft+strip.clientWidth)strip.scrollLeft=right-strip.clientWidth;}
  }
}
function orderedRows(){return orderedRuns(saved.models,saved.rows);}
function tableStatus(row){
  if(row.status==='completed'&&row.recovery)return 'Resumed';
  if(row.status==='completed'&&row.interventions?.length)return 'Completed';
  return status(row);
}
function table(){
  $('rows').replaceChildren(...orderedRows().map((row,index)=>{const tr=document.createElement('tr');
    tr.dataset.order=index;
    tr.dataset.id=row.id;
    tr.dataset.comparison=String(row.comparison);
    const values=[label(row.model),runLabel(row,saved.rows),number(row.loc),number(row.canonicalBytes),decimal(row.averageLineLength),number(row.bytes),number(row.canonicalBits),'','','','',number(row.usage?.output_tokens),number(row.usage?.reasoning_output_tokens),tableStatus(row)];
    values.forEach((value,i)=>{const td=document.createElement('td');td.textContent=value;if(i>=2&&i<values.length-1)td.className='numeric';if(i===2)td.classList.add('code-column');tr.append(td);});
    for(const [i,key] of ['elapsed','active','interrupted','retries'].entries())tr.children[7+i].classList.add(key);
    displayTimeCells(tr,row.timing);
    tr.lastElementChild.title=status(row);
    if(row.interventions?.length)tr.lastElementChild.title='The build finished after a stalled test was stopped.';
    if(row.recovery)tr.lastElementChild.title='The build finished after the same session resumed.';

    const harness=document.createElement('td');harness.textContent=harnessName(row);tr.append(harness);
    const td=document.createElement('td'),b=button('View ↗',false,()=>{choose(row);show('renders');});b.disabled=!row.available;td.append(b);tr.append(td);
    return tr;
  }));
  filterData();
}
function reorder(from, to, direction) {
  const next = moveModel(chartOrder, chartModels, from, to);
  if (next === chartOrder) return;
  chartOrder = next;
  updateCharts();
  const cards = [...$('chart-grid').children];
  const index = cards.findIndex(card => card.dataset.model === from);
  $('order-status').textContent = label(from) + ' moved to position ' + (index + 1) + ' of ' + cards.length + '.';
  if (direction) {
    const card = cards[index];
    const nextButton = card.querySelector('.move-' + direction + ':enabled') || card.querySelector('.move-buttons button:enabled');
    nextButton.focus({preventScroll: true});
    card.scrollIntoView({block: 'nearest'});
  }
}

const grid = $('chart-grid');
function positionItems(container) {
  if (!container.clientWidth || !container.childElementCount) return;
  const style = getComputedStyle(container);
  const gap = parseFloat(style.columnGap);
  const min = parseFloat(style.getPropertyValue('--item-min'));
  const {columns, starts} = gridLayout(container.childElementCount, container.clientWidth, gap, min);
  container.style.setProperty('--tracks', columns * 2);
  container.dataset.columns = columns;
  starts.forEach((start, i) => container.children[i].style.gridColumn = start + ' / span 2');
}
const gridObserver = new ResizeObserver(entries => entries.forEach(entry => positionItems(entry.target)));
gridObserver.observe(grid);
gridObserver.observe($('model-options'));

let drag = null;
function endDrag(drop = false) {
  if (!drag) return;
  const {source, target, handle, pointer, ghost, frame} = drag;
  drag = null;
  cancelAnimationFrame(frame);
  if (handle.hasPointerCapture(pointer)) handle.releasePointerCapture(pointer);
  source.classList.remove('moving');
  target?.classList.remove('insert-before', 'insert-after');
  ghost?.remove();
  if (drop && target) reorder(source.dataset.model, target.dataset.model);
}
function dropTarget(x, y, source) {
  const hit = document.elementFromPoint(x, y)?.closest('.chart-card');
  if (hit) return hit;
  // A pointer in the gutter should insert between the cards it separates.
  const bounds = grid.getBoundingClientRect();
  if (x < bounds.left - 16 || x > bounds.right + 16 || y < bounds.top - 16 || y > bounds.bottom + 16) return null;
  const cards = [...grid.children];
  const boxes = cards.map(c => c.getBoundingClientRect());
  const origin = cards.indexOf(source);
  let closest, distance = Infinity;
  for (const [i, box] of boxes.entries()) {
    const next = boxes[i + 1];
    if (next?.top === box.top && y >= box.top && y <= box.bottom && x > box.right && x < next.left) {
      return cards[origin > i ? i + 1 : i];
    }
    const d = Math.hypot(Math.max(0, box.left - x, x - box.right), Math.max(0, box.top - y, y - box.bottom));
    if (d < distance) { closest = cards[i]; distance = d; }
  }
  return closest;
}
function dragOver() {
  const {x, y, source, ghost} = drag;
  ghost.style.transform = 'translate(' + Math.min(x + 10, innerWidth - ghost.offsetWidth - 8) + 'px,' + (y + 10) + 'px)';
  const card = dropTarget(x, y, source);
  if (card === drag.target) return;
  drag.target?.classList.remove('insert-before', 'insert-after');
  drag.target = card && card !== source ? card : null;
  if (drag.target) {
    const earlier = chartOrder.indexOf(card.dataset.model) < chartOrder.indexOf(source.dataset.model);
    card.classList.add(earlier ? 'insert-before' : 'insert-after');
  }
}
function scrollWhileDragging() {
  if (!drag?.ghost) return;
  const delta = drag.y < 40 ? -10 : drag.y > innerHeight - 40 ? 10 : 0;
  if (delta) {
    window.scrollBy(0, delta);
    dragOver();
  }
  drag.frame = requestAnimationFrame(scrollWhileDragging);
}
function makeDraggable(source, title) {
  title.title = 'Drag to reorder ' + label(source.dataset.model);
  source.classList.add('drag-handle');
  // Capture the original element so a click on a bar still opens that run.
  // Touch scrolling works over the plot. The heading also allows touch drags.
  let moved = false;
  source.onpointerdown = event => {
    if (drag || event.button !== 0 || !event.isPrimary) return;
    moved = false;
    const handle = event.target;
    if (handle.closest('.move-buttons') || (event.pointerType === 'touch' && !title.contains(handle))) return;
    handle.setPointerCapture(event.pointerId);
    drag = {handle, source, pointer: event.pointerId, x: event.clientX, y: event.clientY};
  };
  source.addEventListener('click', event => {
    if (moved && event.detail) {
      event.preventDefault();
      event.stopPropagation();
    }
  }, true);
  source.onpointermove = event => {
    if (event.pointerId !== drag?.pointer || drag.source !== source) return;
    if (!drag.ghost) {
      if (Math.hypot(event.clientX - drag.x, event.clientY - drag.y) < 5) return;
      moved = true;
      drag.ghost = document.createElement('div');
      drag.ghost.className = 'drag-ghost';
      drag.ghost.setAttribute('aria-hidden', 'true');
      drag.ghost.append(modelName(source.dataset.model));
      document.body.append(drag.ghost);
      source.classList.add('moving');
      drag.frame = requestAnimationFrame(scrollWhileDragging);
    }
    drag.x = event.clientX;
    drag.y = event.clientY;
    dragOver();
  };
  source.onpointerup = event => {
    if (event.pointerId !== drag?.pointer || drag.source !== source) return;
    if (drag.ghost) {
      drag.x = event.clientX;
      drag.y = event.clientY;
      dragOver();
    }
    endDrag(true);
  };
  source.onlostpointercapture = source.onpointercancel = event => {
    if (event.pointerId === drag?.pointer && drag.source === source) endDrag();
  };
}
window.addEventListener('blur', () => endDrag());

function cardHeader(card, models, index) {
  const id = card.dataset.model;
  const header = document.createElement('div'), title = document.createElement('h2');
  header.className = 'card-heading';
  title.append(modelName(id));
  header.append(title);
  if (models.length > 1) {
    makeDraggable(card, title);
    const controls = document.createElement('div');
    controls.className = 'move-buttons';
    for (const [direction, offset] of [['earlier', -1], ['later', 1]]) {
      const button = document.createElement('button');
      button.className = 'move-' + direction;
      button.title = 'Move ' + label(id) + ' ' + direction;
      button.setAttribute('aria-label', button.title);
      const neighbor = models[index + offset];
      button.disabled = !neighbor;
      if (neighbor) button.onclick = () => reorder(id, neighbor.model, direction);
      controls.append(button);
    }
    header.append(controls);
  }
  return header;
}

function charts(){
  endDrag();
  syncPicker();
  for (const b of document.querySelectorAll('[data-metric]')) {
    const active = b.dataset.metric === metric;
    b.classList.toggle('active', active);
    b.setAttribute('aria-pressed', String(active));
  }
  const config=chartMetrics[metric];
  const {models, rows, count, partial, axis, guides} = chartData(saved, chartModels, metric, chartOrder, axisMax);
  grid.dataset.unit = config.unit;
  const {scale} = axis;
  syncAxis(axis, count);
  $('chart-grid').hidden = !models.length;
  $('chart-empty').hidden = !!models.length;
  $('chart-summary').hidden = !count;
  $('order-reset').hidden = !models.length || chartOrder.every((id, index) => id === saved.models[index].model);
  $('chart-title').textContent=config.title;
  $('chart-status').textContent = count ? `${count} recorded · `+(partial?`${partial} partial (striped) · `:'')+config.range(scale) : 'No measurements available yet';
  $('chart-summary').title = $('chart-status').textContent;
  $('chart-summary').replaceChildren(...guides.map(guide=>{
    const item=document.createElement('span'),value=document.createElement('strong');item.className='guide-key';item.dataset.stat=guide.key;
    value.textContent=config.format(guide.value);
    if(metric==='durationSeconds'||metric==='outputTokens')item.title=guide.label+' · '+config.describe(guide.value);
    item.append(guide.label+' ',value);return item;
  }));
  $('chart-grid').replaceChildren(...models.map((model,index)=>{
    const card=document.createElement('section');
    card.className='chart-card';
    card.dataset.model=model.model;
    card.append(cardHeader(card, models, index));
    const plot=document.createElement('div'),guideLayer=document.createElement('div');plot.className='chart-plot';guideLayer.className='chart-guides';guideLayer.setAttribute('aria-hidden','true');
    for(const guide of guides){const line=document.createElement('span');line.className='chart-guide';line.dataset.stat=guide.key;line.dataset.value=guide.value;line.style.left=guide.value/scale*100+'%';guideLayer.append(line);}
    plot.append(guideLayer);card.append(plot);
    for(const {level,row,name} of effortRows(model,rows)){const value=plottedValue(row,metric),hasValue=typeof value==='number'&&Number.isFinite(value);
      const b=document.createElement('button');b.className='bar-row';b.dataset.level=level;if(row)b.dataset.run=row.repetition??1;b.disabled=!row?.available;b.title=row?`${label(row.model)} · ${name} · ${status(row)}${hasValue?' · '+config.describe(value):''}`:effortAlias(model.model,level)?'This level maps to High':notRun(model.model,level)?'No untimed submission':'Setting unavailable';b.onclick=()=>{choose(row);show('renders');};
      b.classList.toggle('incomplete',!!row?.terminal&&row.status!=='completed');
      if(metric==='durationSeconds'&&hasValue&&row.timing){
        b.title=[label(row.model),name,timingDetail(row.timing)].join(' · ');
        b.setAttribute('aria-label',b.title);
      }
      const lab=document.createElement('span');lab.className='bar-label';lab.textContent=name;
      const track=document.createElement('span');track.className='bar-track';const fill=document.createElement('span');fill.className='bar-fill';fill.style.display=hasValue?'block':'none';fill.style.width=hasValue?value/scale*100+'%':'0';fill.style.setProperty('--level','var(--'+level+')');track.append(fill);
      if(metric==='durationSeconds'&&hasValue&&row.timing?.interruptionSeconds>0){
        const gap=document.createElement('span');
        gap.className='bar-interruption';gap.setAttribute('aria-hidden','true');
        gap.style.width=row.timing.interruptionSeconds/value*100+'%';
        fill.append(gap);
      }
      const n=document.createElement('span');n.className='bar-value'+(hasValue?'':' empty');n.textContent=hasValue?config.bar(value):effortAlias(model.model,level)?'= High':!row&&!notRun(model.model,level)?'n/a':'—';b.append(lab,track,n);plot.append(b);
    }
    const axis=document.createElement('div');axis.className='axis';axis.dataset.maximum=scale;for(const fraction of [0,.5,1]){const tick=document.createElement('span');tick.style.left=fraction*100+'%';tick.textContent=config.axis(scale*fraction);axis.append(tick);}card.append(axis);return card;
  }));
  positionItems(grid);
}
function rowForLink(id) {
  if (id === 'reference') return reference;
  return saved.rows.find(row => row.id === id);
}
async function load(){try{
  const latest=GALLERY;
  saved=latest;
  const s=saved.summary;
  $('progress').parentElement.classList.toggle('complete',saved.complete);
  $('progress').textContent=s.completed+' runs';
  $('progress').title=s.completed+' selected submissions from '+s.eligibleAttempts+' eligible runs';
  $('progress').setAttribute('aria-label',$('progress').title);
  $('model-count').textContent=saved.models.length;
  let row=rowForLink(selected?.id||location.hash.slice(1));
  if(!userSelected&&!row?.available)row=saved.rows.find(r=>r.id==='claude-opus-5.6-max');
  readChartState();choose(row||orderedRows()[0],false);table();charts();$('error').hidden=true;
}catch(error){$('error').textContent=error.message;$('error').hidden=false;}}
document.querySelectorAll('[data-view]').forEach(b=>b.onclick=()=>show(b.dataset.view));
$('reference').onclick=()=>{choose(reference);show('renders');};
function followLocation(){if(!saved)return;readChartState();charts();filterData();const row=rowForLink(location.hash.slice(1));if(row)choose(row);show(new URLSearchParams(location.search).get('tab')||'renders');}
window.addEventListener('hashchange',followLocation);window.addEventListener('popstate',followLocation);
document.querySelectorAll('[data-metric]').forEach(b=>b.onclick=()=>{
  if (!saved || b.dataset.metric === metric) return;
  metric = b.dataset.metric;
  axisMax = null;
  updateCharts();
});
show(currentView);load();
