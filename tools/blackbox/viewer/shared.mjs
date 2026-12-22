// The data behind a shared copy (export_matches.py): the server's answers, from inside the page.
// Each run is gzipped JSON in base64: {overview, playback: channel names, problems, series:
// {channel: [microseconds since the sample before, values]}}.
async function unpack(text) {
  const bytes = Uint8Array.from(atob(text), character => character.charCodeAt(0));
  return new Response(new Blob([bytes]).stream().pipeThrough(new DecompressionStream('gzip'))).json();
}

function samples(run, name) {
  const [steps, values] = run.series[name] ?? [[], []];
  let at = 0;
  return steps.map((step, i) => [(at += step) / 1e6, values[i]]);
}

const channels = (run, names) => Object.fromEntries(names.map(name => [name, samples(run, name)]));

export function sharedApi({logs, labels}, packedRun) {
  const runs = new Map();
  return async path => {
    const url = new URL(path, 'http://shared'), id = url.searchParams.get('id');
    if (url.pathname === '/api/logs') return logs;
    if (url.pathname === '/api/labels') return {revision: 'shared', labels};
    if (!runs.has(id)) runs.set(id, unpack(packedRun(id)));
    const run = await runs.get(id);
    if (url.pathname === '/api/problems') return run.problems;
    if (url.pathname === '/api/series') return channels(run, url.searchParams.getAll('channel'));
    return {...run.overview, playback: channels(run, run.playback)};
  };
}
