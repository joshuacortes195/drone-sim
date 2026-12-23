import * as THREE from 'three';
import { mergeGeometries } from 'three/addons/utils/BufferGeometryUtils.js';
import { STYLES, detail, facade, leaves } from './textures';

// everything here is only a picture: the physics, the planner and the lidar never see it. so nothing in it may stand where
// the drone can fly. inside the city it all stays under 0.4 m off the ground or a roof (the planner keeps 0.79 m away from
// both), and anything taller stands past the edge of the flying area, 30 m out from home
const LOW = 0.38;
const OUTSIDE = 34;

// a small repeatable random generator, so the trees stand in the same spots on every load
function rng(seed: number) {
  let s = seed >>> 0;
  return () => {
    s = (s * 1664525 + 1013904223) >>> 0;
    return s / 4294967296;
  };
}

// adds the rooms behind the windows to a wall material. each pixel of glass works out where its line of sight would hit the
// walls, floor or ceiling of a made up room behind it (interior mapping), so rooms shift as the drone flies past without
// any real geometry. some windows get a blind, some have the light on, picked from the window's spot in the city
export function addRooms(mat: THREE.MeshStandardMaterial, win: readonly number[]) {
  mat.onBeforeCompile = (shader) => {
    shader.uniforms.win = { value: new THREE.Vector4(...win) };
    // the wall's place and facing in the world, handed on to every pixel
    shader.vertexShader = shader.vertexShader
      .replace('#include <common>', '#include <common>\nvarying vec3 vAt;\nvarying vec3 vOut;\nvarying vec3 vMid;')
      .replace(
        '#include <begin_vertex>',
        `#include <begin_vertex>
        vAt = (modelMatrix * vec4(position, 1.0)).xyz;
        vOut = normal;
        vMid = modelMatrix[3].xyz;`,
      );
    shader.fragmentShader = shader.fragmentShader
      .replace(
        '#include <common>',
        `#include <common>
        uniform vec4 win;
        varying vec3 vAt;
        varying vec3 vOut;
        varying vec3 vMid;
        // one repeatable random number from a window's spot
        float pick(vec3 p) {
          p = fract(p * 0.1031);
          p += dot(p, p.zyx + 31.32);
          return fract((p.x + p.y) * p.z);
        }`,
      )
      .replace(
        '#include <metalnessmap_fragment>',
        `#include <metalnessmap_fragment>
        // only the glass is metal in the picture, so that's how a pixel knows it's a window
        float glass = smoothstep(0.15, 0.4, metalnessFactor);
        if (glass > 0.0) {
          // which 3 m bay this is, and where in it, in meters
          vec2 bay = vMapUv * 2.0;
          vec2 at = fract(bay) * 3.0;
          vec3 id = vec3(floor(bay), dot(vOut, vec3(3.0, 7.0, 11.0))) + floor(vMid * 7.0);
          float a = pick(id), b = pick(id + 5.3), c = pick(id + 9.1);

          // the line of sight in the room's own axes: across, up and in
          vec3 across = cross(vec3(0.0, 0.0, 1.0), vOut);
          vec3 look = normalize(vAt - cameraPosition);
          vec3 d = vec3(dot(look, across), look.z, max(-dot(look, vOut), 0.02));
          // how far along it reaches a side wall, the floor or ceiling, and the back wall. the nearest one is what you see
          const float DEEP = 4.0;
          vec2 side = (step(vec2(0.0), d.xy) * 3.0 - at) / (abs(d.xy) + 1e-4) * sign(d.xy);
          float back = DEEP / d.z;
          float t = min(back, min(side.x, side.y));
          vec3 hit = vec3(at, 0.0) + d * t;

          // room colors: warm walls, a darker floor and a pale ceiling, dimmer the deeper in it is
          vec3 paint = mix(vec3(0.42, 0.36, 0.29), vec3(0.3, 0.34, 0.38), a);
          vec3 room = t == side.y ? (d.y > 0.0 ? vec3(0.5) : vec3(0.17, 0.12, 0.08)) : t == side.x ? paint * 0.75 : paint;
          // something standing against the back wall, a shelf or a desk
          if (t == back && hit.y < 0.7 + 1.2 * b && abs(hit.x - 1.5) < 0.4 + 0.8 * c) room *= 0.35;
          float lit = step(0.72, c);
          vec3 inside = room * (0.1 + 0.3 * exp(-0.8 * hit.z)) * mix(vec3(0.8, 0.95, 1.1), vec3(3.4, 2.4, 1.4), lit);
          // a ceiling lamp in the rooms with the light on
          if (t == side.y && d.y > 0.0 && lit > 0.5 && abs(hit.x - 1.5) < 0.5 && abs(hit.z - 1.8) < 0.18) inside = vec3(2.2, 1.8, 1.2);
          // far off a room is smaller than a pixel, so it settles into one dark color instead of flickering
          float far = smoothstep(30.0, 80.0, distance(vAt, cameraPosition));
          inside = mix(inside, vec3(0.05, 0.06, 0.07) + 0.12 * lit * vec3(1.0, 0.7, 0.4), far);
          // the wall is thick, so the frame shades the top and one side of the glass
          float shade = smoothstep(0.0, 0.3, win.w - at.y) * smoothstep(0.0, 0.16, at.x - win.x);
          inside *= mix(0.35, 1.0, shade);
          totalEmissiveRadiance += inside * glass;
          diffuseColor.rgb *= mix(1.0, mix(0.55, 1.0, shade), glass);

          // a blind pulled part way down in about a third of them, cloth instead of glass
          float down = b < 0.36 ? 0.2 + 1.9 * b : 0.0;
          float cloth = step(win.w - down * (win.w - win.y), at.y) * glass;
          float slat = 0.86 + 0.14 * sin(at.y * 70.0) * (1.0 - far);
          totalEmissiveRadiance *= 1.0 - cloth;
          diffuseColor.rgb = mix(diffuseColor.rgb, vec3(0.6, 0.55, 0.46) * slat * mix(0.6, 1.0, shade), cloth);
          roughnessFactor = mix(roughnessFactor, 0.55, cloth);
          metalnessFactor = mix(metalnessFactor, 0.0, cloth);
        }`,
      );
  };
}

// multiplies fine speckle and slow uneven patches over a ground material, so it stays sharp up close and never looks tiled
// from above. size is how many meters one speckle tile covers. fade makes far ground melt into the sky behind it
export function addGroundDetail(mat: THREE.MeshStandardMaterial, size: number, fade: boolean) {
  const speckle = detail();
  // three.js reuses a compiled shader when two materials look alike to it, and it can't see the size and fade inside this one
  mat.customProgramCacheKey = () => `ground ${size} ${fade}`;
  mat.onBeforeCompile = (shader) => {
    shader.uniforms.speckle = { value: speckle };
    shader.vertexShader = shader.vertexShader
      .replace('#include <common>', '#include <common>\nvarying vec3 vAt;')
      .replace('#include <begin_vertex>', '#include <begin_vertex>\nvAt = (modelMatrix * vec4(position, 1.0)).xyz;');
    shader.fragmentShader = shader.fragmentShader
      .replace('#include <common>', '#include <common>\nvarying vec3 vAt;\nuniform sampler2D speckle;')
      .replace(
        '#include <map_fragment>',
        `#include <map_fragment>
        float fine = texture2D(speckle, vAt.xy / ${size.toFixed(1)}).g;
        // the same tile stretched very wide and blurred by its mip levels, for patches a few meters across
        float slow = texture2D(speckle, vAt.xy / 900.0, 1.0).g + texture2D(speckle, vAt.yx / 2300.0, 1.0).g;
        diffuseColor.rgb *= (0.45 + 1.1 * fine) * (0.55 + 0.45 * slow);
        ${fade ? 'diffuseColor.a = 1.0 - smoothstep(120.0, 420.0, distance(vAt.xy, cameraPosition.xy));' : ''}`,
      );
  };
}

// puts many copies of one shape in the scene with a single draw call
function copies(geo: THREE.BufferGeometry, mat: THREE.Material, spots: THREE.Matrix4[]) {
  const mesh = new THREE.InstancedMesh(geo, mat, spots.length);
  spots.forEach((m, i) => mesh.setMatrixAt(i, m));
  mesh.castShadow = mesh.receiveShadow = true;
  return mesh;
}

// a ball of leaf cards. every card is lit as if it were part of a round crown (normals point out from the middle), which is
// what makes flat cards read as one soft tree
function crown(r: () => number, cards: number, wide: number, tall: number) {
  const parts: THREE.BufferGeometry[] = [];
  const dir = new THREE.Vector3();
  for (let i = 0; i < cards; i++) {
    // a random spot in the crown, kept away from the center where nobody would see it
    dir.set(r() - 0.5, r() - 0.5, r() - 0.5).normalize();
    const d = 0.55 + 0.4 * r();
    const card = new THREE.PlaneGeometry(0.75 * wide, 0.75 * wide);
    card.rotateX(r() * Math.PI);
    card.rotateY(r() * Math.PI);
    card.rotateZ(r() * Math.PI * 2);
    card.translate(dir.x * d * wide * 0.62, dir.y * d * wide * 0.62, dir.z * d * tall * 0.5);
    const pos = card.getAttribute('position'), nrm = card.getAttribute('normal');
    for (let k = 0; k < pos.count; k++) {
      dir.set(pos.getX(k) / wide, pos.getY(k) / wide, pos.getZ(k) / tall + 0.12).normalize();
      nrm.setXYZ(k, dir.x, dir.y, dir.z);
    }
    parts.push(card);
  }
  return mergeGeometries(parts);
}

// trees, hedges, curbs, roof edges and a skyline. hands back the leafy meshes, which the shading pass has to skip because it
// can't see through the gaps between leaves
export function buildScenery(scene: THREE.Scene, boxes: Float64Array, phone: boolean) {
  const r = rng(77);
  const spot = (x: number, y: number, z: number, sx: number, sy: number, sz: number, turn = 0) =>
    new THREE.Matrix4().compose(
      new THREE.Vector3(x, y, z),
      new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(0, 0, 1), turn),
      new THREE.Vector3(sx, sy, sz),
    );
  const cube = new THREE.BoxGeometry(1, 1, 1);

  // a low wall round the edge of every roof and a few flat vents on it, all under the height the drone keeps clear of
  const ledges: THREE.Matrix4[] = [], vents: THREE.Matrix4[] = [];
  const built = new Set<string>();
  for (let i = 0; i < boxes.length; i += 6) {
    const [x0, y0, , x1, y1, z1] = boxes.subarray(i, i + 6);
    built.add(`${Math.round((x0 + x1) / 24)},${Math.round((y0 + y1) / 24)}`);
    const cx = (x0 + x1) / 2, cy = (y0 + y1) / 2, w = x1 - x0, d = y1 - y0, h = 0.32, thick = 0.22;
    // sits 5 cm proud of the wall, so it throws a thin line of shadow under the roof
    for (const side of [-1, 1]) {
      ledges.push(spot(cx, cy + side * (d / 2 - thick / 2 + 0.05), z1 + h / 2 - 0.12, w + 0.1, thick, h + 0.24));
      ledges.push(spot(cx + side * (w / 2 - thick / 2 + 0.05), cy, z1 + h / 2 - 0.12, thick, d + 0.1 - 2 * thick, h + 0.24));
    }
    for (let k = 0; k < 3; k++)
      vents.push(spot(cx + (r() - 0.5) * (w - 2.2), cy + (r() - 0.5) * (d - 2.2), z1 + LOW / 2, 0.6 + 0.8 * r(), 0.5 + 0.6 * r(), LOW));
  }
  scene.add(copies(cube, new THREE.MeshStandardMaterial({ color: 0xa89c88, roughness: 0.9 }), ledges));
  scene.add(copies(cube, new THREE.MeshStandardMaterial({ color: 0x8f9396, roughness: 0.45, metalness: 0.6 }), vents));

  // raised curbs round every lot, 10 cm, and hedges round the empty ones that are parks
  const curbs: THREE.Matrix4[] = [], bushes: THREE.Matrix4[] = [];
  for (let i = -2; i <= 2; i++)
    for (let j = -2; j <= 2; j++) {
      const cx = 12 * i, cy = 12 * j;
      for (const side of [-1, 1]) {
        curbs.push(spot(cx, cy + side * 4.08, 0.05, 8.3, 0.15, 0.1), spot(cx + side * 4.08, cy, 0.05, 0.15, 8.0, 0.1));
        if (built.has(`${i},${j}`) || (i === 0 && j === 0)) continue;
        for (let k = -2.8; k <= 2.8; k += 0.4) {
          bushes.push(spot(cx + k, cy + side * 2.85, 0.07, 0.34, 0.34, 0.3, r() * 6));
          // a gap where the path comes through
          if (Math.abs(k) > 0.6) bushes.push(spot(cx + side * 2.85, cy + k, 0.07, 0.34, 0.34, 0.3, r() * 6));
        }
      }
    }
  scene.add(copies(cube, new THREE.MeshStandardMaterial({ color: 0xb9b4a8, roughness: 0.9 }), curbs));

  // two tree shapes scattered on the grass outside the flying area, thick near the city and thinning out
  // no shine on the leaves, at a low angle it turned the crowns white
  const leaf = new THREE.MeshPhysicalMaterial({ map: leaves(), alphaTest: 0.45, side: THREE.DoubleSide, roughness: 1, specularIntensity: 0 });
  leaf.alphaToCoverage = !phone;
  // both sides of a card keep the crown's round shading, three.js would flip it on the back and make every second leaf pale
  leaf.onBeforeCompile = (shader) => {
    shader.fragmentShader = shader.fragmentShader.replace(
      '#include <normal_fragment_begin>',
      'float faceDirection = 1.0;\nvec3 normal = normalize(vNormal);\nvec3 nonPerturbedNormal = normal;',
    );
  };
  const spots: THREE.Matrix4[][] = [[], []], trunks: THREE.Matrix4[] = [];
  const want = phone ? 90 : 240;
  for (let i = 0; i < want; i++) {
    const a = r() * Math.PI * 2, far = OUTSIDE + 4 + 110 * r() ** 1.7;
    // laid out on a square ring, the city is square
    const k = far / Math.max(Math.abs(Math.cos(a)), Math.abs(Math.sin(a)));
    const x = Math.cos(a) * k, y = Math.sin(a) * k, size = 0.75 + 0.6 * r();
    spots[i % 2].push(spot(x, y, 3.9 * size, size, size, size, r() * 6));
    trunks.push(spot(x, y, 1.5 * size, size, size, size));
  }
  const cards = phone ? 34 : 60;
  const leafy = [
    copies(crown(r, cards, 3.6, 4.4), leaf, spots[0]),
    copies(crown(r, cards, 2.9, 5.4), leaf, spots[1]),
    copies(crown(r, 9, 1.5, 1), leaf, bushes),
  ];
  // each tree a slightly different green, a few turning yellow
  const tint = new THREE.Color();
  for (const mesh of leafy) for (let i = 0; i < mesh.count; i++) mesh.setColorAt(i, tint.setHSL(0.19 + 0.1 * r(), 0.45, 0.42 + 0.22 * r()));
  scene.add(...leafy);
  const trunk = new THREE.CylinderGeometry(0.1, 0.17, 3, 7).rotateX(Math.PI / 2);
  scene.add(copies(trunk, new THREE.MeshStandardMaterial({ color: 0x5b4a39, roughness: 1 }), trunks));

  // more city in the distance, far past where the drone can go, fading into the haze
  const towers: THREE.BufferGeometry[][] = STYLES.map(() => []);
  for (let i = 0; i < 90; i++) {
    const a = r() * Math.PI * 2, far = 150 + 150 * r(), w = 12 + 14 * r(), d = 12 + 14 * r();
    const h = 3 * Math.round(4 + 14 * r() ** 2);
    const geo = new THREE.BoxGeometry(w, d, h);
    // windows every 3 m like the near buildings
    const uv = geo.getAttribute('uv'), nrm = geo.getAttribute('normal');
    for (let k = 0; k < uv.count; k++) {
      const flat = Math.abs(nrm.getZ(k)) > 0.5;
      const along = Math.abs(nrm.getX(k)) > 0.5 ? d : w;
      const up = geo.getAttribute('position').getZ(k) + h / 2;
      if (flat) uv.setXY(k, 0.02, 0.01);
      else uv.setXY(k, Math.sign(geo.getAttribute('position').getX(k) + geo.getAttribute('position').getY(k)) * (along / 12), up / 6);
    }
    geo.translate(Math.cos(a) * far, Math.sin(a) * far, h / 2);
    towers[i % STYLES.length].push(geo);
  }
  towers.forEach((parts, k) => {
    const { map, rm } = facade(STYLES[k], 100 + k);
    scene.add(new THREE.Mesh(mergeGeometries(parts), new THREE.MeshStandardMaterial({ map, roughnessMap: rm, metalnessMap: rm, roughness: 1, metalness: 1 })));
  });
  return leafy as THREE.Object3D[];
}
