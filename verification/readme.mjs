// Rebuild the two README tables and the effort chart from the same measured runs.
const number = n => n.toLocaleString('en-US');
const label = r => r.effort[0].toUpperCase() + r.effort.slice(1);
const rank = (a, b) => a.loc - b.loc || a.canonicalBytes - b.canonicalBytes;
const characters = n => n.toLocaleString('en-US', {minimumFractionDigits: 1, maximumFractionDigits: 1});

function duration(seconds) {
  const hours = seconds >= 3600;
  const value = Math.round(hours ? seconds / 60 : seconds);
  return Math.floor(value / 60) + (hours ? 'h ' : 'm ') +
    String(value % 60).padStart(2, '0') + (hours ? 'm' : 's');
}

function table(rows) {
  return [
    '| Model | Effort | Lines | Bytes | Chars/line | Output tokens | Active time |',
    '| :--- | :--- | ---: | ---: | ---: | ---: | ---: |',
    ...rows.map(r => {
      const cells = ['[' + r.modelName + '](' + r.source + ')', label(r), r.loc,
        number(r.canonicalBytes), characters(r.averageLineLength),
        number(r.usage.output_tokens), duration(r.timing.activeSeconds)];
      return '| ' + cells.join(' | ') + ' |';
    })
  ].join('\n');
}

// A shared zero baseline and a fixed scale in each column keep all nine runs comparable.
function chart(groups) {
  const columns = [
    ['Formatted bytes', 304, 148, 534, 8000, '#268364', r => r.canonicalBytes, number],
    ['Output tokens', 572, 132, 816, 2250000, '#386bc1', r => r.usage.output_tokens, number],
    ['Active time', 854, 132, 1088, 72000, '#b15b25', r => r.timing.activeSeconds, duration]
  ];
  const xml = [
    '<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 1112 460" width="1112" height="460" role="img" aria-labelledby="title desc">',
    '  <title id="title">Code size and build effort from High to Max</title>',
    '  <desc id="desc">For Opus 5.6, Fable 5.2 and GPT-6.3-Astra, bars start at zero and use one scale per column. Opus spent the most tokens and time at Max and produced the fewest formatted bytes. Fable and Astra both used fewer bytes at Xhigh than at Max.</desc>',
    '  <rect width="1112" height="460" rx="12" fill="#fff"/>',
    '  <g font-family="Arial, Helvetica, sans-serif" font-size="20" fill="#1f302c" style="font-variant-numeric:tabular-nums">'
  ];
  function text(x, y, value, attrs = '') {
    const s = String(value).replaceAll('&', '&amp;').replaceAll('<', '&lt;');
    xml.push(`    <text x="${x}" y="${y}"${attrs}>${s}</text>`);
  }
  for (const [name, x] of [['Model', 22], ['Effort', 203], ...columns]) {
    text(x, 34, name, ' font-weight="700"');
  }
  for (const [index, group] of groups.entries()) {
    const top = 54 + index * 134;
    xml.push(`    <path d="M22 ${top}H1090" stroke="#d7e1dd" stroke-width="1.5"/>`);
    text(22, top + 30, group[0].modelName, ' font-weight="700"');
    for (const [i, r] of group.entries()) {
      const y = top + 30 + i * 39;
      text(203, y, label(r), ' fill="#455952"');
      for (const [, x, width, end, max, color, metric, format] of columns) {
        const value = metric(r);
        if (!(value >= 0 && value <= max)) throw new RangeError('Chart scale for ' + r.id);
        const pixels = (value / max * width).toFixed(2);
        xml.push(`    <rect x="${x}" y="${y - 14}" width="${width}" height="13" rx="2" fill="#ebefee"/>`);
        xml.push(`    <rect x="${x}" y="${y - 14}" width="${pixels}" height="13" rx="2" fill="${color}"/>`);
        text(end, y, format(value), ' text-anchor="end"');
      }
    }
  }
  return [...xml, '  </g>', '</svg>', ''].join('\n');
}

export function readmeResults(rows) {
  const groups = new Map();
  for (const r of rows) {
    if (!groups.has(r.model)) groups.set(r.model, []);
    groups.get(r.model).push(r);
  }
  const best = Array.from(groups.values(), g => g.slice().sort(rank)[0]).sort(rank);
  const comparison = ['claude-opus-5-6', 'claude-fable-5-2', 'gpt-6.3-astra'].map(model =>
    ['high', 'xhigh', 'max'].map(level => groups.get(model).find(r => r.effort === level)));
  return {summary: table(best), all: table(best.flatMap(r => groups.get(r.model))), chart: chart(comparison)};
}
