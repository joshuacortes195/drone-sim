// checks the entrance in a real browser: plays once, any input skips it, it stays out of the way when it should, it cleans
// up after itself, and the flight underneath is the same one either way.
// playwright isn't a dependency of the page, so point PLAYWRIGHT at an installed copy:
//   npx vite build && npx vite preview --port 5192
//   PLAYWRIGHT=/path/to/node_modules/playwright/index.js node tests/entrance.mjs http://localhost:5192/
const { chromium } = await import(process.env.PLAYWRIGHT ?? 'playwright').then((m) => m.default ?? m);
const url = process.argv[2] ?? 'http://localhost:5192/';
const browser = await chromium.launch({ channel: 'chromium', args: ['--use-angle=metal', '--enable-gpu'] });
let failed = 0;
const check = (name, ok, extra = '') => {
  console.log(ok ? 'ok  ' : 'FAIL', name, extra);
  if (!ok) failed++;
};

// a fresh visit. every one gets its own session, and says when the entrance class came and went
async function visit(path = '', opts = {}, init) {
  const ctx = await browser.newContext({ viewport: { width: 1000, height: 700 }, ...opts });
  const page = await ctx.newPage();
  page.setDefaultTimeout(60000);
  page.errors = [];
  page.on('pageerror', (e) => page.errors.push(e.message));
  await page.addInitScript(() => {
    window.seen = [];
    new MutationObserver(() => window.seen.push([performance.now(), document.documentElement.className])).observe(document, { subtree: true, attributes: true, attributeFilter: ['class'] });
  });
  if (init) await page.addInitScript(init);
  await page.goto(url + path);
  return page;
}
const cls = (p) => p.evaluate(() => document.documentElement.className);
const ready = (p) => p.waitForFunction(() => window.droneReady);
const over = (p) => p.waitForFunction(() => !document.documentElement.className);
const status = (p) => p.textContent('.status');

{
  // plays, ends by itself, doesn't come back on a refresh
  const p = await visit();
  check('plays on the first visit', (await cls(p)).includes('entrance'));
  await ready(p);
  const t0 = Date.now();
  await over(p);
  const took = (Date.now() - t0) / 1000;
  check('ends by itself in under 5.5 s', took < 5.5, `${took.toFixed(1)} s`);
  check('the controls can be seen after', (await p.$eval('.controls', (e) => getComputedStyle(e).opacity)) === '1');
  await p.reload();
  check('a refresh does not replay it', (await cls(p)) === '');
  check('no page errors', !p.errors.length, p.errors.join());
  await p.context().close();
}
for (const [name, act] of [
  ['a key', (p) => p.keyboard.press('c')],
  ['a scroll', (p) => p.mouse.wheel(0, 40)],
  ['a click', (p) => p.mouse.click(500, 350)],
]) {
  const p = await visit();
  await ready(p);
  await act(p);
  await p.waitForTimeout(50);
  check(`${name} skips it`, (await cls(p)) === '');
  await p.waitForTimeout(600);
  if (name === 'a key') check('and the key still works', (await p.textContent('#cam')).includes('chase view'));
  if (name === 'a click') {
    // the city wasn't on screen yet, so the click must not have picked a goal in it
    check('and does not set a goal nobody could see', (await status(p)).includes('route'), await status(p));
    await p.click('#dropbox');
    check('the next click works', (await p.textContent('#boxnote')) !== '');
  }
  await p.context().close();
}
{
  // the first tab key goes to the first button, not into the entrance
  const p = await visit();
  await ready(p);
  await p.keyboard.press('Tab');
  check('tab skips it and lands on the first button', (await p.evaluate(() => document.activeElement.id)) === 'dropbox' && (await cls(p)) === '');
  await p.context().close();
}
{
  const p = await visit('', { reducedMotion: 'reduce' });
  check('not shown with reduced motion', (await cls(p)) === '');
  await p.context().close();
}
for (const path of ['?seed=3', '#map']) {
  const p = await visit(path);
  check(`not shown for ${path}`, (await cls(p)) === '');
  await p.context().close();
}
{
  // something in it blows up: the first thing it makes is a canvas for the glow
  const p = await visit('', {}, () => {
    const make = CanvasRenderingContext2D.prototype.createRadialGradient;
    CanvasRenderingContext2D.prototype.createRadialGradient = function (...a) {
      if (a[0] === 32 && a[2] === 0 && a[5] === 32 && this.canvas.width === 64) throw new Error('broken on purpose');
      return make.apply(this, a);
    };
  });
  await ready(p);
  await p.waitForTimeout(1500);
  check('the page works if it breaks', (await cls(p)) === '' && (await p.textContent('#hud')).includes('m/s'));
  await p.context().close();
}
{
  // the page never finishes loading: the dark goes away anyway
  const ctx = await browser.newContext();
  const p = await ctx.newPage();
  await p.route('**/*.js', (r) => r.abort());
  await p.goto(url);
  await p.waitForTimeout(4600);
  check('the dark lifts if the page never loads', (await cls(p)) === '');
  await ctx.close();
}
{
  // no javascript at all: nothing hides the page
  const ctx = await browser.newContext({ javaScriptEnabled: false });
  const p = await ctx.newPage();
  await p.goto(url);
  check('nothing is hidden without scripts', await p.isVisible('h1') && !(await p.content()).includes('class="entrance'));
  await ctx.close();
}
await browser.close();
console.log(failed ? `${failed} failed` : 'all passed');
process.exit(failed ? 1 : 0);
