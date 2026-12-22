// Runs the Python simulator (Pyodide) off the main thread.
import { loadPyodide } from "./pyodide/pyodide.mjs";

let bridge = null;

async function text(url) {
  const r = await fetch(url);
  if (!r.ok) throw new Error(url + ": HTTP " + r.status);
  return r.text();
}

const ready = (async () => {
  const py = await loadPyodide({ indexURL: new URL("./pyodide/", import.meta.url).href });
  const names = JSON.parse(await text("./py/manifest.json"));
  py.FS.mkdirTree("/app/runs");
  await Promise.all(names.map(async (n) => py.FS.writeFile("/app/" + n, await text("./py/" + n))));
  py.runPython('import sys; sys.path.insert(0, "/app")');
  bridge = py.pyimport("bridge");
})();

ready.then(
  () => postMessage({ type: "ready" }),
  (e) => postMessage({ type: "failed", error: String(e) })
);

onmessage = async (ev) => {
  const { id, fn, args } = ev.data;
  try {
    await ready;
    postMessage({ id, result: JSON.parse(bridge[fn](JSON.stringify(args))) });
  } catch (e) {
    postMessage({ id, result: { error: String(e) } });
  }
};
