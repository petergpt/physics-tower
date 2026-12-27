const rows = new Map(GALLERY.rows.map(row => [row.id, row]));
const measurements = {
  loc: {
    name: 'normalized lines',
    description: 'We remove comments, format the code and count one line per 100 UTF-8 bytes or part thereof on each nonblank line.',
    value: row => row.loc
  },
  canonicalBytes: {
    name: 'formatted bytes',
    description: 'UTF-8 bytes of the same formatted code, including indentation and internal line breaks. Comments are removed.',
    value: row => row.canonicalBytes
  },
  outputTokens: {
    name: 'output tokens',
    description: 'Output tokens reported for the full build, including reasoning. Tokenizers and tool accounting vary by model.',
    value: row => row.usage.output_tokens
  }
};

function showMeasurement(key) {
  const {name, description, value} = measurements[key];
  for (const button of document.querySelectorAll('#result-metrics button')) {
    button.setAttribute('aria-pressed', String(button.dataset.key === key));
  }
  for (const link of document.querySelectorAll('#results tbody a')) {
    const row = rows.get(link.hash.slice(1));
    const count = value(row).toLocaleString();
    link.textContent = count;
    link.setAttribute('aria-label', row.modelName + ' ' + row.effort + ', ' + count + ' ' + name);
  }
  const table = document.querySelector('#results table');
  table.setAttribute('aria-label', 'Results by model and effort in ' + name);
  table.dataset.metric = key;
  document.getElementById('measurement').textContent = description;
}

for (const button of document.querySelectorAll('#result-metrics button')) {
  button.addEventListener('click', () => showMeasurement(button.dataset.key));
}
showMeasurement('loc');

// Keep captions available even when the page is opened from disk.
const films = document.querySelectorAll('video');
for (const film of films) {
  if (!film.textTracks.length) {
    const track = document.createElement('track');
    track.kind = 'captions';
    track.srclang = 'en';
    track.label = 'English';
    const cues = film.parentElement.querySelector('script[type="text/vtt"]').textContent.trim();
    track.src = 'data:text/vtt;charset=utf-8,' + encodeURIComponent(cues);
    film.append(track);
  }
  film.addEventListener('play', () => {
    for (const other of films) if (other !== film && !other.paused) other.pause();
  });
}
