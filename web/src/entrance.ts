import * as THREE from 'three';
import { dot } from './textures';

// the entrance: the drone sits on the pad in the dark, its lights come on, the rotors spin up, one lidar turn sweeps out and
// the city shows up behind the laser, then it lifts off and the camera drops back into the normal chase view.
// it only changes how things are drawn. the flight underneath takes the same steps with or without it

// when each part starts and ends, in seconds
const LIGHTS = [0, 0.18], SPIN = [0.15, 1], SWEEP = [0.55, 1.95], DAY = [0.95, 2.3], LIFT = [1.75, 3.1];
// the panels are bright, so they wait for the city to be lit. they and the flight start while the drone is still rising, so
// nothing stops and waits
const FLY_AT = 2.35, PANELS_AT = 2.1;
const END = LIFT[1];
// gone after this long no matter what
const HARD_LIMIT_MS = 5000;
// where the drone's middle is with its skids on the pad (kSkid in core/route.h), and a rough hover speed for the rotors
const ON_PAD_Z = 0.115, HOVER = 660;
// the lidar's top and bottom beams, 15 degrees
const BEAM = (15 * Math.PI) / 180;

export interface Stage {
  scene: THREE.Scene;
  camera: THREE.PerspectiveCamera;
  drone: THREE.Group;
  ghost: THREE.Group;
  // the first lidar turn, x y z per hit
  scan: Float32Array;
  // things the corner shading pass has to leave out
  skip: THREE.Object3D[];
}

export interface Entrance {
  // moves it on, and says how many seconds the flight gets this frame
  tick(frameS: number): number;
  // rotor speeds to draw while the flight is on hold
  rotors(real: ArrayLike<number>): ArrayLike<number>;
  // puts the drone and camera where the entrance wants them, after the page has placed them
  place(): void;
  finish(): void;
  done: boolean;
  // true while it's dark and the drone sits still, when the page can skip its corner shading and most shadow redraws
  readonly cheap: boolean;
}

const part = ([a, b]: number[], t: number) => Math.min(1, Math.max(0, (t - a) / (b - a)));
const smooth = (x: number) => x * x * (3 - 2 * x);
const smoother = (x: number) => x * x * x * (x * (6 * x - 15) + 10);

// a soft round glow for the drone's lights
function glow() {
  const c = document.createElement('canvas');
  c.width = c.height = 64;
  const g = c.getContext('2d')!;
  const r = g.createRadialGradient(32, 32, 0, 32, 32, 32);
  r.addColorStop(0, 'rgba(255,255,255,1)');
  r.addColorStop(0.08, 'rgba(255,255,255,0.7)');
  r.addColorStop(0.25, 'rgba(255,255,255,0.18)');
  r.addColorStop(0.55, 'rgba(255,255,255,0.04)');
  r.addColorStop(1, 'rgba(255,255,255,0)');
  g.fillStyle = r;
  g.fillRect(0, 0, 64, 64);
  return new THREE.CanvasTexture(c);
}

// index.html decides before the first paint whether this visit gets it, and marks the page with a class
export const wantsEntrance = () => document.documentElement.classList.contains('entrance');

export function startEntrance({ scene, camera, drone, ghost, scan: hits, skip }: Stage): Entrance {
  // the angle each hit was found at, 0 straight ahead and going round to the left, and the hits lined up in that order.
  // noise can put the first few just short of 0, which would leave them at the front with the biggest angle
  const count = hits.length / 3;
  const at = Array.from({ length: count }, (_, i) => (Math.atan2(hits[3 * i + 1], hits[3 * i]) + 2 * Math.PI) % (2 * Math.PI));
  const order = at.map((_, i) => i).sort((a, b) => at[a] - at[b]);
  const angle = order.map((i) => at[i]);
  const scan = Float32Array.from(order.flatMap((i) => [hits[3 * i], hits[3 * i + 1], hits[3 * i + 2]]));

  const root = document.documentElement;
  const made: (THREE.Mesh | THREE.Points | THREE.LineSegments)[] = [];
  const sun = scene.children.find((o): o is THREE.DirectionalLight => o instanceof THREE.DirectionalLight)!;
  const sunFull = sun.intensity, skyFull = scene.environmentIntensity;
  const ghostMat = (ghost.children[0] as THREE.Mesh).material as THREE.Material;
  const ghostFull = ghostMat.opacity;
  const leds = drone.userData.leds as THREE.Mesh[];

  // the dark: a shell around the camera, just past the drone. each spot clears once the laser has gone by, first the band
  // the beams really cover, then up and down from there
  const veil = new THREE.Mesh(
    new THREE.SphereGeometry(1, 48, 24),
    new THREE.ShaderMaterial({
      uniforms: { sweep: { value: 0 }, night: { value: 1 }, gone: { value: 0 } },
      vertexShader: 'varying vec3 dir; void main() { dir = position; gl_Position = projectionMatrix * modelViewMatrix * vec4(position, 1.0); }',
      fragmentShader: `
        uniform float sweep, night, gone; varying vec3 dir;
        void main() {
          vec3 d = normalize(dir);
          float az = atan(d.y, d.x); if (az < 0.0) az += 6.2831853;
          // how far behind the laser this spot is, and how far that lets the light spread up and down
          float age = sweep - az;
          float reach = ${BEAM.toFixed(4)} + max(age, 0.0) * 0.7;
          float seen = smoothstep(0.0, 0.9, age) * (1.0 - smoothstep(reach * 0.6, reach * 1.3, abs(asin(d.z))));
          float dark = max(1.0 - seen, night * 0.85) * (1.0 - gone);
          gl_FragColor = vec4(0.0015, 0.0025, 0.005, dark);
          #include <tonemapping_fragment>
          #include <colorspace_fragment>
        }`,
      side: THREE.BackSide, transparent: true, depthWrite: false,
    }),
  );
  veil.renderOrder = 10;
  veil.frustumCulled = false;

  // the hits of the flight's first lidar turn, drawn over the dark in the order the laser found them
  const dotGeo = new THREE.BufferGeometry();
  dotGeo.setAttribute('position', new THREE.BufferAttribute(scan, 3));
  const dotMat = new THREE.PointsMaterial({ color: 0xff4f8b, size: 6, sizeAttenuation: false, map: dot(), transparent: true, depthWrite: false, blending: THREE.AdditiveBlending });
  const dots = new THREE.Points(dotGeo, dotMat);
  dots.renderOrder = 11;
  dots.frustumCulled = false;

  // the beams reaching out to the newest hits
  const BEAMS = 48;
  const rayGeo = new THREE.BufferGeometry();
  rayGeo.setAttribute('position', new THREE.BufferAttribute(new Float32Array(BEAMS * 6), 3));
  const rayMat = new THREE.LineBasicMaterial({ color: 0xff4f8b, transparent: true, opacity: 0.35, depthWrite: false, blending: THREE.AdditiveBlending });
  const rays = new THREE.LineSegments(rayGeo, rayMat);
  rays.renderOrder = 12;
  rays.frustumCulled = false;

  // a glow on each of the four lights
  const lightGeo = new THREE.BufferGeometry().setFromPoints(leds.map((l) => l.position));
  lightGeo.setAttribute('color', new THREE.Float32BufferAttribute(new Float32Array(12), 3));
  const lights = new THREE.Points(lightGeo, new THREE.PointsMaterial({ size: 0.34, map: glow(), vertexColors: true, transparent: true, depthWrite: false, blending: THREE.AdditiveBlending }));
  lights.renderOrder = 13;
  lights.frustumCulled = false;
  drone.add(lights);

  scene.add(veil, dots, rays);
  made.push(veil, dots, rays, lights);
  skip.push(veil);

  let t = 0, frames = 0, slow = 0;
  const follow = camera.position.clone(), close = new THREE.Vector3();
  const spun = [0, 0, 0, 0];

  const it: Entrance = {
    done: false,
    get cheap() {
      return !it.done && t < FLY_AT;
    },
    tick(frameS) {
      // the first few frames are slow on any machine, the page is still setting up. after that, one that can't keep up gets
      // the page instead of a slide show
      slow = ++frames > 6 && frameS > 0.09 ? slow + 1 : Math.max(0, slow - 0.5);
      if (slow >= 4) {
        it.finish();
        return frameS;
      }
      const before = t;
      t += frameS;
      if (t >= PANELS_AT) root.classList.remove('entering');
      if (t >= END) {
        it.finish();
        return frameS;
      }
      return before >= FLY_AT ? frameS : 0;
    },
    rotors(real) {
      if (it.done || t >= FLY_AT) return real;
      // each motor winds up a moment after the one before
      for (let i = 0; i < 4; i++) spun[i] = HOVER * smooth(part([SPIN[0] + i * 0.05, SPIN[1]], t));
      return spun;
    },
    place() {
      if (it.done) return;
      const day = smooth(part(DAY, t)), up = smoother(part(LIFT, t));
      // on the pad, then up to where the flight really is
      const sink = (drone.position.z - ON_PAD_Z) * (1 - up);
      drone.position.z -= sink;
      ghost.position.z -= sink;
      ghostMat.opacity = ghostFull * smooth(part([FLY_AT, END], t));

      // the lights: front pair, then back pair
      const color = lightGeo.getAttribute('color') as THREE.BufferAttribute;
      leds.forEach((led, i) => {
        const front = led.position.x > 0;
        const on = smooth(part([LIGHTS[front ? 0 : 1], LIGHTS[front ? 0 : 1] + 0.15], t));
        led.visible = on > 0.05;
        const k = on * (1 - day);
        color.setXYZ(i, k, front ? k : k * 0.12, front ? k : k * 0.1);
      });
      color.needsUpdate = true;

      // daylight comes up as the city gets found
      sun.intensity = sunFull * day;
      // a little sky light on the drone and the pad right away, so it's not just black to begin with
      const first = 0.06 + 0.16 * smooth(part([0, 0.4], t));
      scene.environmentIntensity = skyFull * (first + (1 - first) * day);

      // the laser's angle, slow at first so you see it cross the view
      const sweep = 2 * Math.PI * part(SWEEP, t) ** 1.6;
      const u = (veil.material as THREE.ShaderMaterial).uniforms;
      u.sweep.value = sweep * 1.25;
      u.night.value = 1 - day;
      u.gone.value = smooth(part([SWEEP[1] - 0.2, SWEEP[1] + 0.5], t));

      // hits found so far, and beams to the newest ones
      let found = 0;
      while (found < count && angle[found] <= sweep) found++;
      if (sweep >= 2 * Math.PI) found = count;
      dotGeo.setDrawRange(0, found);
      dotMat.opacity = 1 - smooth(part([DAY[1] - 0.5, DAY[1] + 0.3], t));
      const pos = rayGeo.getAttribute('position') as THREE.BufferAttribute;
      const n = sweep > 0 && sweep < 2 * Math.PI ? Math.min(BEAMS, found) : 0;
      for (let i = 0; i < n; i++) {
        const h = 3 * (found - 1 - i);
        pos.setXYZ(2 * i, drone.position.x, drone.position.y, drone.position.z + 0.045);
        pos.setXYZ(2 * i + 1, scan[h], scan[h + 1], scan[h + 2]);
      }
      pos.needsUpdate = true;
      rayGeo.setDrawRange(0, 2 * n);

      // the camera: close in on the right rear of the drone, then back and round to where the chase view has it.
      // further out on a narrow screen so the whole drone fits
      follow.copy(camera.position);
      const far = Math.max(1, 0.95 / camera.aspect);
      const drift = 1 + 0.12 * smooth(part([0, LIFT[0] + 0.4], t));
      close.set(-0.5, -0.52, 0.2).multiplyScalar(far * drift).add(drone.position);
      camera.position.lerpVectors(close, follow, up);
      camera.lookAt(drone.position);
      veil.position.copy(camera.position);
      veil.scale.setScalar(camera.position.distanceTo(drone.position) + 0.7);
    },
    finish() {
      if (it.done) return;
      it.done = true;
      // everything back the way the page had it, and everything made here gone
      sun.intensity = sunFull;
      scene.environmentIntensity = skyFull;
      ghostMat.opacity = ghostFull;
      camera.position.copy(follow);
      for (const l of leds) l.visible = true;
      for (const o of made) {
        o.removeFromParent();
        o.geometry.dispose();
        const m = o.material as THREE.PointsMaterial;
        m.map?.dispose();
        m.dispose();
      }
      skip.splice(skip.indexOf(veil), 1);
      root.classList.remove('entering', 'entrance');
      clearTimeout(limit);
      for (const e of ['pointerdown', 'wheel', 'keydown', 'touchmove']) removeEventListener(e, onInput, true);
      document.removeEventListener('visibilitychange', it.finish);
    },
  };

  // any input skips it on the spot. keys carry on to the page. a press that lands before the panels are up was only
  // meant to skip, so its click stops here instead of hitting something nobody could see
  function onInput(e: Event) {
    const hidden = root.classList.contains('entering');
    it.finish();
    if (e.type !== 'pointerdown' || !hidden) return;
    const stop = (c: Event) => {
      c.stopPropagation();
      c.preventDefault();
    };
    addEventListener('click', stop, { capture: true, once: true });
    addEventListener('pointerup', () => setTimeout(() => removeEventListener('click', stop, true), 400), { once: true });
  }
  for (const e of ['pointerdown', 'wheel', 'keydown', 'touchmove']) addEventListener(e, onInput, { capture: true, passive: true });
  document.addEventListener('visibilitychange', it.finish);
  const limit = setTimeout(it.finish, HARD_LIMIT_MS);
  return it;
}
