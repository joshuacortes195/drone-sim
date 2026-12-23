import * as THREE from 'three';

// all the surface pictures are painted on canvases at load, so the page ships no image files

// a canvas of the given size and its 2d pen
function canvas(w: number, h: number) {
  const c = document.createElement('canvas');
  c.width = w;
  c.height = h;
  return [c, c.getContext('2d')!] as const;
}

// a small repeatable random generator, so the painted city looks the same on every load
function rng(seed: number) {
  let s = seed >>> 0;
  return () => {
    s = (s * 1664525 + 1013904223) >>> 0;
    return s / 4294967296;
  };
}

// sprinkles light and dark speckle over everything already painted, so flat colors read as asphalt or concrete
function grain(ctx: CanvasRenderingContext2D, w: number, h: number, amount: number, seed: number) {
  const img = ctx.getImageData(0, 0, w, h);
  const r = rng(seed);
  for (let i = 0; i < img.data.length; i += 4) {
    const n = (r() - 0.5) * amount;
    img.data[i] += n;
    img.data[i + 1] += n;
    img.data[i + 2] += n;
  }
  ctx.putImageData(img, 0, 0);
}

// drops soft round stains at random spots, each a random size up to big, so a flat fill gets slow uneven changes
function blotches(
  ctx: CanvasRenderingContext2D, x: number, y: number, w: number, h: number,
  count: number, big: number, colors: string[], alpha: number, seed: number,
) {
  const r = rng(seed);
  for (let i = 0; i < count; i++) {
    const cx = x + r() * w, cy = y + r() * h, rad = big * (0.3 + r());
    const g = ctx.createRadialGradient(cx, cy, 0, cx, cy, rad);
    const color = colors[Math.floor(r() * colors.length)];
    g.addColorStop(0, `rgba(${color}, ${alpha * r()})`);
    g.addColorStop(1, `rgba(${color}, 0)`);
    ctx.fillStyle = g;
    ctx.fillRect(cx - rad, cy - rad, 2 * rad, 2 * rad);
  }
}

// a gray tile of fine speckle, multiplied over the ground up close so it stays crisp when the drone flies low.
// middle gray means no change
export function detail() {
  const [c, ctx] = canvas(512, 512);
  ctx.fillStyle = '#808080';
  ctx.fillRect(0, 0, 512, 512);
  grain(ctx, 512, 512, 84, 17);
  return toTexture(c, false);
}

// turns a painted canvas into a texture, color ones get marked srgb so the lighting math gets real colors
function toTexture(c: HTMLCanvasElement, color: boolean) {
  const t = new THREE.CanvasTexture(c);
  if (color) t.colorSpace = THREE.SRGBColorSpace;
  t.wrapS = t.wrapT = THREE.RepeatWrapping;
  t.anisotropy = 8;
  return t;
}

// city layout from core/map.cpp: lots 8 m wide on a 12 m grid, 4 m streets between them
const LOT = 12, HALF_LOT = 4;
// meters of ground the city picture covers, centered on home
export const CITY_M = 72;

// the city floor: streets with lane marks and crosswalks, sidewalks round every lot, a pad at home and grass where a lot
// has no building. boxes is the building list (6 numbers each) so it knows which lots are empty
export function cityGround(boxes: Float64Array) {
  const PX = 2048;
  const s = PX / CITY_M;
  const [c, ctx] = canvas(PX, PX);
  // world meters to canvas pixels, north up
  const X = (x: number) => (x + CITY_M / 2) * s;
  const Y = (y: number) => (CITY_M / 2 - y) * s;
  const rect = (x0: number, y0: number, x1: number, y1: number) => ctx.fillRect(X(x0), Y(y1), (x1 - x0) * s, (y1 - y0) * s);

  // asphalt over the whole city out to the far side of the outer streets. the rest stays see through, the grass is under it
  ctx.fillStyle = '#45433f';
  rect(-32, -32, 32, 32);
  // worn patches and darker repairs in the asphalt, big and soft, so the streets aren't one flat gray
  blotches(ctx, X(-32), Y(32), 64 * s, 64 * s, 260, 1.6 * s, ['30, 29, 27', '96, 92, 84'], 0.13, 21);
  // two darker bands along every street where the wheels run
  ctx.fillStyle = 'rgba(24, 23, 22, 0.16)';
  for (const c0 of [-30, -18, -6, 6, 18, 30])
    for (const lane of [-1.45, -0.6, 0.6, 1.45]) {
      rect(-32, c0 + lane - 0.17, 32, c0 + lane + 0.17);
      rect(c0 + lane - 0.17, -32, c0 + lane + 0.17, 32);
    }

  // street center lines, dashed, skipping the crossings
  const streets = [-30, -18, -6, 6, 18, 30];
  ctx.fillStyle = '#cfae4c';
  for (const c0 of streets)
    for (let a = -32; a < 32; a += 3) {
      if (streets.some((c1) => Math.abs(a + 0.75 - c1) < 2.6)) continue;
      rect(a, c0 - 0.06, a + 1.5, c0 + 0.06);
      rect(c0 - 0.06, a, c0 + 0.06, a + 1.5);
    }

  // zebra crosswalks on each side of every crossing
  ctx.fillStyle = '#d8d8d2';
  for (const cx of streets)
    for (const cy of streets)
      for (const side of [-1, 1])
        for (let k = -1.6; k <= 1.4; k += 0.6) {
          // the outer crossings have no street past them, so no crosswalk out on the grass
          if (Math.abs(cy + side * 2.3) < 31) rect(cx + k, cy + side * 2.3 - 0.4, cx + k + 0.3, cy + side * 2.3 + 0.4);
          if (Math.abs(cx + side * 2.3) < 31) rect(cx + side * 2.3 - 0.4, cy + k, cx + side * 2.3 + 0.4, cy + k + 0.3);
        }

  // which lots have a building, by where each building's middle falls
  const built = new Set<string>();
  for (let b = 0; b < boxes.length; b += 6) {
    const i = Math.round((boxes[b] + boxes[b + 3]) / 2 / LOT), j = Math.round((boxes[b + 1] + boxes[b + 4]) / 2 / LOT);
    built.add(`${i},${j}`);
  }

  // every lot: a sidewalk edge with a curb, then a plaza, a little park or the home pad inside it
  for (let i = -2; i <= 2; i++)
    for (let j = -2; j <= 2; j++) {
      const cx = LOT * i, cy = LOT * j;
      ctx.fillStyle = '#8e8d88';
      rect(cx - HALF_LOT - 0.15, cy - HALF_LOT - 0.15, cx + HALF_LOT + 0.15, cy + HALF_LOT + 0.15);
      ctx.fillStyle = '#b4b1a8';
      rect(cx - HALF_LOT, cy - HALF_LOT, cx + HALF_LOT, cy + HALF_LOT);
      if (i === 0 && j === 0) {
        homePad(ctx, X(cx), Y(cy), s);
      } else if (!built.has(`${i},${j}`)) {
        // grass with a path across it
        ctx.fillStyle = '#5f7a3c';
        rect(cx - 3, cy - 3, cx + 3, cy + 3);
        ctx.fillStyle = '#a99f86';
        rect(cx - 3, cy - 0.4, cx + 3, cy + 0.4);
      } else {
        // plaza paving: a grid of slab joints
        ctx.strokeStyle = 'rgba(70, 68, 62, 0.35)';
        ctx.lineWidth = 1;
        for (let k = -HALF_LOT; k <= HALF_LOT; k += 1) {
          ctx.beginPath();
          ctx.moveTo(X(cx + k), Y(cy - HALF_LOT));
          ctx.lineTo(X(cx + k), Y(cy + HALF_LOT));
          ctx.moveTo(X(cx - HALF_LOT), Y(cy + k));
          ctx.lineTo(X(cx + HALF_LOT), Y(cy + k));
          ctx.stroke();
        }
      }
    }

  // light stains over sidewalks and paving too, then a fine grain. the close up grain comes from detail() in the shader
  blotches(ctx, X(-32), Y(32), 64 * s, 64 * s, 160, 1.1 * s, ['58, 52, 42'], 0.07, 5);
  grain(ctx, PX, PX, 9, 7);
  return toTexture(c, true);
}

// the takeoff pad at home: dark square, white ring and an h
function homePad(ctx: CanvasRenderingContext2D, cx: number, cy: number, s: number) {
  ctx.fillStyle = '#2e3236';
  ctx.fillRect(cx - 3.2 * s, cy - 3.2 * s, 6.4 * s, 6.4 * s);
  ctx.strokeStyle = '#e8e6df';
  ctx.lineWidth = 0.18 * s;
  ctx.beginPath();
  ctx.arc(cx, cy, 2.6 * s, 0, Math.PI * 2);
  ctx.stroke();
  ctx.fillStyle = '#e8e6df';
  ctx.fillRect(cx - 1.1 * s, cy - 1.4 * s, 0.4 * s, 2.8 * s);
  ctx.fillRect(cx + 0.7 * s, cy - 1.4 * s, 0.4 * s, 2.8 * s);
  ctx.fillRect(cx - 0.7 * s, cy - 0.2 * s, 1.4 * s, 0.4 * s);
}

// plain grass for the land outside the city, tiled
export function grass() {
  const [c, ctx] = canvas(256, 256);
  ctx.fillStyle = '#66733f';
  ctx.fillRect(0, 0, 256, 256);
  // thousands of tiny strokes in a few greens, so up close it reads as blades and not as paint
  const r = rng(3);
  for (let i = 0; i < 9000; i++) {
    ctx.strokeStyle = ['rgba(120, 132, 70, 0.35)', 'rgba(62, 78, 34, 0.4)', 'rgba(150, 146, 92, 0.22)'][Math.floor(r() * 3)];
    const x = r() * 256, y = r() * 256;
    ctx.beginPath();
    ctx.moveTo(x, y);
    ctx.lineTo(x + (r() - 0.5) * 4, y - 2 - r() * 4);
    ctx.stroke();
  }
  return toTexture(c, true);
}

// gravel roof, tiled every 4 m
export function roof() {
  const [c, ctx] = canvas(256, 256);
  ctx.fillStyle = '#7a756c';
  ctx.fillRect(0, 0, 256, 256);
  blotches(ctx, 0, 0, 256, 256, 14, 60, ['50, 47, 42'], 0.22, 9);
  grain(ctx, 256, 256, 34, 11);
  return toTexture(c, true);
}

// one building look: how the wall and the windows are painted
type Style = {
  wall: string;
  glass: string;
  frame: string;
  // window size and spot inside one 3 m wide, 3 m tall bay, in meters
  win: [number, number, number, number];
  brick?: boolean;
  // how rough and how metal the glass is (0 to 1), walls are always rough and not metal
  glassRough: number;
  glassMetal: number;
};

export const STYLES: Style[] = [
  // glass office tower: thin mullions, nearly all glass
  { wall: '#33383d', glass: '#5d7486', frame: '#23272b', win: [0.12, 0.25, 2.88, 2.95], glassRough: 0.08, glassMetal: 0.7 },
  // concrete block with punched windows
  { wall: '#b3a48c', glass: '#46525c', frame: '#4a4742', win: [0.75, 0.9, 2.25, 2.55], glassRough: 0.12, glassMetal: 0.55 },
  // brick walk up with tall windows
  { wall: '#94523b', glass: '#3f4a53', frame: '#d9d2c2', win: [0.9, 0.8, 2.1, 2.6], glassRough: 0.12, glassMetal: 0.55, brick: true },
];

// a facade picture covering 2 bays across and 2 floors up (6 m x 6 m), plus a second picture holding roughness in
// green and metalness in blue the way three.js reads them, and a third with heights so the light catches window edges.
// the blinds and the rooms behind the glass are drawn by the wall's shader, a different one for every window
export function facade(st: Style, seed: number) {
  const PX = 512, s = PX / 6;
  const [c, ctx] = canvas(PX, PX);
  const [m, mtx] = canvas(PX, PX);
  const [b, btx] = canvas(PX, PX);

  // the wall, and walls are rough and not metal
  ctx.fillStyle = st.wall;
  ctx.fillRect(0, 0, PX, PX);
  mtx.fillStyle = 'rgb(0, 230, 0)';
  mtx.fillRect(0, 0, PX, PX);
  btx.fillStyle = '#909090';
  btx.fillRect(0, 0, PX, PX);
  // rain streaks and dirt, faint, running down the wall
  blotches(ctx, 0, 0, PX, PX, 40, 1.2 * s, ['40, 34, 26', '255, 246, 226'], 0.1, seed);

  // brick courses: a darker mortar line every 7.5 cm with offset joints
  if (st.brick) {
    ctx.fillStyle = 'rgba(60, 40, 32, 0.45)';
    for (let row = 0, y = 0; y < PX; row++, y += 0.075 * s) {
      ctx.fillRect(0, y, PX, 1.2);
      for (let x = (row % 2) * 0.11 * s; x < PX; x += 0.22 * s) ctx.fillRect(x, y, 1.2, 0.075 * s);
      btx.fillStyle = '#787878';
      btx.fillRect(0, y, PX, 1.2);
    }
  }

  for (let bx = 0; bx < 2; bx++)
    for (let fy = 0; fy < 2; fy++) {
      // canvas y runs down, the floor slab line sits along the bottom of each floor
      const x0 = bx * 3 * s, top = (1 - fy) * 3 * s;
      ctx.fillStyle = 'rgba(0, 0, 0, 0.18)';
      ctx.fillRect(0, top + 3 * s - 0.12 * s, PX, 0.12 * s);
      btx.fillStyle = '#c0c0c0';
      btx.fillRect(0, top + 3 * s - 0.12 * s, PX, 0.12 * s);

      // the frame, standing a little out from the wall, with a sill under it that leaves a stain
      const [wx0, wy0, wx1, wy1] = st.win;
      const px = x0 + wx0 * s, py = top + (3 - wy1) * s, pw = (wx1 - wx0) * s, ph = (wy1 - wy0) * s;
      ctx.fillStyle = st.frame;
      ctx.fillRect(px - 4, py - 4, pw + 8, ph + 8);
      btx.fillStyle = '#b8b8b8';
      btx.fillRect(px - 4, py - 4, pw + 8, ph + 8);
      const stain = ctx.createLinearGradient(0, py + ph + 4, 0, py + ph + 4 + 0.5 * s);
      stain.addColorStop(0, 'rgba(30, 26, 20, 0.3)');
      stain.addColorStop(1, 'rgba(30, 26, 20, 0)');
      ctx.fillStyle = stain;
      ctx.fillRect(px, py + ph + 4, pw, 0.5 * s);

      // the glass, set back into the wall, smooth and a bit metal so it picks up the sky
      ctx.fillStyle = st.glass;
      ctx.fillRect(px, py, pw, ph);
      btx.fillStyle = '#303030';
      btx.fillRect(px, py, pw, ph);
      mtx.fillStyle = `rgb(0, ${Math.round(st.glassRough * 255)}, ${Math.round(st.glassMetal * 255)})`;
      mtx.fillRect(px, py, pw, ph);

      // a mullion down the middle of the glass, painted like the frame and not shiny
      ctx.fillStyle = st.frame;
      ctx.fillRect(px + pw / 2 - 2.5, py, 5, ph);
      btx.fillStyle = '#b8b8b8';
      btx.fillRect(px + pw / 2 - 2.5, py, 5, ph);
      mtx.fillStyle = 'rgb(0, 130, 0)';
      mtx.fillRect(px + pw / 2 - 2.5, py, 5, ph);
    }

  grain(ctx, PX, PX, 14, seed);
  return { map: toTexture(c, true), rm: toTexture(m, false), bump: toTexture(b, false) };
}

// a clump of leaves on a see through background, the picture on every leaf card of a tree
export function leaves() {
  const [c, ctx] = canvas(256, 256);
  const r = rng(29);
  for (let i = 0; i < 420; i++) {
    // more leaves toward the middle, so the clump has a ragged edge
    const a = r() * Math.PI * 2, d = 112 * Math.sqrt(r()) * (0.75 + 0.25 * r());
    ctx.save();
    ctx.translate(128 + Math.cos(a) * d, 128 + Math.sin(a) * d);
    ctx.rotate(r() * Math.PI);
    const g = 0.65 + 0.35 * r();
    ctx.fillStyle = `rgb(${Math.round((96 + 40 * r()) * g)}, ${Math.round(128 * g)}, ${Math.round(58 * g)})`;
    ctx.beginPath();
    ctx.ellipse(0, 0, 10, 4.5, 0, 0, Math.PI * 2);
    ctx.fill();
    ctx.restore();
  }
  return toTexture(c, true);
}

// a white round dot, so points draw as circles instead of squares
export function dot() {
  const [c, ctx] = canvas(32, 32);
  ctx.fillStyle = '#fff';
  ctx.beginPath();
  ctx.arc(16, 16, 14, 0, Math.PI * 2);
  ctx.fill();
  return toTexture(c, false);
}
