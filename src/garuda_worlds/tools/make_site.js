#!/usr/bin/env node
/*
 * Build the site basemap (roads, buildings, river, flood, trees, collapsed building) for the
 * GARUDA disaster scenario, using the same generator the command center uses, so the Gazebo
 * world, the dashboard map and the synthetic camera views all show the same place.
 *
 * Usage: node make_site.js <dashboard index.html> <scenario.json> <out site.json>
 */
const fs = require('fs');
const vm = require('vm');
const [html, scenarioPath, outPath] = process.argv.slice(2);
if (!outPath) { console.error('usage: node make_site.js <index.html> <scenario.json> <site.json>'); process.exit(2); }

const src = fs.readFileSync(html, 'utf8').match(/<script>([\s\S]*)<\/script>/)[1];
const cut = src.indexOf('class SimSource');
if (cut < 0) throw new Error('generator not found in ' + html);
const ctx = { location: { search: '' }, performance: { now: () => 0 }, URLSearchParams, console, Math, JSON };
vm.createContext(ctx);
vm.runInContext(src.slice(0, cut) + '\n;this.buildSite = buildSite;', ctx);

const sc = JSON.parse(fs.readFileSync(scenarioPath, 'utf8'));
const person = (id) => sc.persons.find((p) => p.id === id).pos;
const gap = sc.gaps[0].pos;
const plan = {
  home: sc.launch,
  fire: sc.fire.pos,
  s01: person('S-01'),
  s03: person('S-03'),
  rubble: [gap[0], gap[1] + 1.5],   // generator places the collapsed block 1.5 m south of this point
  tree: sc.tree.pos
};
const features = ctx.buildSite(plan).map((f) => {
  const g = Object.assign({}, f);
  if (g.big) { g.r_m = sc.tree.r_m; g.h_m = sc.tree.h_m; }
  return g;
});
fs.writeFileSync(outPath, JSON.stringify({ frame: 'site metres, x east, y north of scenario origin', features }, null, 0));
console.log('site features:', features.length, '->', outPath);
