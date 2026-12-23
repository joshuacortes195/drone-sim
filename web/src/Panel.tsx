import { useEffect, useRef, useState, useSyncExternalStore, type ReactNode } from 'react';
import { getReadout, subscribe, type Mission } from './store';
import { GlidePill, HoldButton, IconSwap, Slider } from './ui';

// what a tap on the 3d view does
export type TapMode = 'goal' | 'box';

// what the panel can ask the sim to do, handed in by main.ts
export interface Actions {
  setWind(breeze: number, gusts: number): void;
  setNoisyGps(on: boolean): void;
  setTruth(on: boolean): void;
  setTapMode(mode: TapMode): void;
  reset(): void;
  startMission(m: Mission): void;
}

// one tap winds, breeze and gusts in m/s, with how many of 200 test flights got to their goal in that wind
// (results/limits.md). the gale is where it starts to struggle
const WINDS = [
  { name: 'calm', breeze: 0, gusts: 0, made: 200 },
  { name: 'breeze', breeze: 4, gusts: 1.5, made: 200 },
  { name: 'gale', breeze: 20, gusts: 7.5, made: 185 },
];
const FLOWN = 200;

// slider ranges, up to the strongest preset
const BREEZE_MAX = 20, GUSTS_MAX = 7.5;

// phones and narrow windows start with the panel folded up so the sim gets the whole screen
const FOLDED = window.matchMedia('(pointer: coarse), (max-width: 700px)').matches;

// false on the first render, true after mount. the glide pill reads its row in a layout effect, and the row isn't attached until after that, so the pill waits one effect
function useMounted() {
  const [mounted, setMounted] = useState(false);
  useEffect(() => {
    setMounted(true);
  }, []);
  return mounted;
}

// a row of pick buttons with the glide pill sliding behind the picked one
function PickRow({ activeKey, children }: { activeKey: string | number; children: ReactNode }) {
  const row = useRef<HTMLDivElement>(null);
  const mounted = useMounted();
  return (
    <div className="glide-host glide-row" ref={row}>
      {/* the pill slides to whichever button is picked */}
      {mounted && <GlidePill hostRef={row} activeKey={activeKey} />}
      {children}
    </div>
  );
}

// the wind right now: speed plus an arrow pointing the way it blows, north up like the map view
function WindReadout() {
  const r = useSyncExternalStore(subscribe, getReadout);
  const speed = Math.hypot(r.windX, r.windY, r.windZ);
  // svg y points down, so north (+y) needs the angle flipped
  const deg = (-Math.atan2(r.windY, r.windX) * 180) / Math.PI;
  return (
    <div className="wind">
      <svg width="22" height="22" viewBox="-11 -11 22 22" aria-hidden="true">
        <circle r="10" className="ring" />
        {speed > 0.05 ? <path d="M7 0 L-2 -5 L0 0 L-2 5 Z" transform={`rotate(${deg})`} /> : null}
      </svg>
      <span>wind {speed.toFixed(1)} m/s</span>
    </div>
  );
}

// what the status line says for each mission while flying and once it's done
const FLYING: Record<Mission, string> = {
  route: 'flying the waypoint route',
  search: 'searching the city row by row, then home',
  home: 'heading back to the home pad',
  goal: 'flying to your goal',
};
const DONE: Record<Mission, string> = {
  // the route loops, so it's never done. same text in case that changes
  route: 'flying the waypoint route',
  search: 'search done, holding over home',
  home: 'landed on the home pad',
  goal: 'holding at your goal',
};

// the preset buttons, the one it's flying filled in
const PRESETS: [Mission, string][] = [
  ['route', 'route'],
  ['search', 'search'],
  ['home', 'go home'],
];
function Presets({ onStart }: { onStart: (m: Mission) => void }) {
  const mission = useSyncExternalStore(subscribe, () => getReadout().mission);
  return (
    <fieldset className="tap">
      <legend>mission</legend>
      <PickRow activeKey={mission}>
        {PRESETS.map(([m, label]) => (
          <button key={m} aria-pressed={mission === m} onClick={() => onStart(m)}>
            {label}
          </button>
        ))}
      </PickRow>
    </fieldset>
  );
}

// what the drone is up to, or why the last tap didn't do anything
function Status() {
  const r = useSyncExternalStore(subscribe, getReadout);
  const text = r.note || (r.done ? DONE[r.mission] : FLYING[r.mission]);
  return <p className="status" aria-live="polite">{text}</p>;
}

// big banner across the top once the drone hits something, only re-renders when that flips
export function CrashBanner({ onReset }: { onReset: () => void }) {
  const crashed = useSyncExternalStore(subscribe, () => getReadout().crashed);
  return crashed ? (
    <div className="crash" role="alert">
      crashed <button onClick={onReset}>reset</button>
    </div>
  ) : null;
}

// the control panel in the top right corner: wind sliders, sensor toggles, what a tap does, reset
export function Panel({ actions }: { actions: Actions }) {
  const [open, setOpen] = useState(!FOLDED);
  const [breeze, setBreeze] = useState(0);
  const [gusts, setGusts] = useState(0);
  const [noisyGps, setNoisyGps] = useState(false);
  const [truth, setTruth] = useState(false);
  const [tapMode, setTapMode] = useState<TapMode>('goal');

  // moves the breeze slider and tells the sim
  function changeBreeze(v: number) {
    setBreeze(v);
    actions.setWind(v, gusts);
  }

  // moves the gusts slider and tells the sim
  function changeGusts(v: number) {
    setGusts(v);
    actions.setWind(breeze, v);
  }

  // sets both sliders from a preset
  function pickWind(w: (typeof WINDS)[number]) {
    setBreeze(w.breeze);
    setGusts(w.gusts);
    actions.setWind(w.breeze, w.gusts);
  }
  // the preset the sliders are sitting on, none once they've been moved
  const wind = WINDS.find((w) => w.breeze === breeze && w.gusts === gusts);

  // flips the everyday gps on or off
  function toggleGps() {
    setNoisyGps(!noisyGps);
    actions.setNoisyGps(!noisyGps);
  }

  // flips between flying on the estimate and flying on the real state
  function toggleTruth() {
    setTruth(!truth);
    actions.setTruth(!truth);
  }

  // picks what the next tap does
  function pickTap(mode: TapMode) {
    setTapMode(mode);
    actions.setTapMode(mode);
  }

  return (
    <>
      <CrashBanner onReset={actions.reset} />
      <section className="controls">
        <header>
          <h2>controls</h2>
          {/* the show and hide label fades when the panel folds */}
          <button onClick={() => setOpen(!open)} aria-expanded={open}>
            <IconSwap swapKey={open ? 'hide' : 'show'}>{open ? 'hide' : 'show'}</IconSwap>
          </button>
        </header>
        {open ? (
          <div className="body">
            <Presets onStart={actions.startMission} />
            <fieldset className="tap">
              <legend>tap the city to</legend>
              <PickRow activeKey={tapMode}>
                <button aria-pressed={tapMode === 'goal'} onClick={() => pickTap('goal')}>
                  set a goal
                </button>
                <button aria-pressed={tapMode === 'box'} onClick={() => pickTap('box')}>
                  drop a box
                </button>
              </PickRow>
            </fieldset>
            {/* wind presets, with how often the drone made it through that wind */}
            <fieldset className="tap">
              <legend>wind</legend>
              <PickRow activeKey={wind?.name ?? 'custom'}>
                {WINDS.map((w) => (
                  <button key={w.name} aria-pressed={w === wind} onClick={() => pickWind(w)}>
                    {w.name}
                  </button>
                ))}
              </PickRow>
              <p className="measured" aria-live="polite">
                {wind ? `${wind.made} of ${FLOWN} test flights reached the goal` : 'your own mix'}
              </p>
            </fieldset>
            {/* rubber band sliders, they update live while dragged */}
            <div className="slider-row">
              <span>breeze from the west {breeze.toFixed(1)} m/s</span>
              <Slider value={breeze} min={0} max={BREEZE_MAX} step={0.5} onChange={changeBreeze} label="breeze from the west" valueText={`${breeze.toFixed(1)} m/s`} />
            </div>
            <div className="slider-row">
              <span>gusts {gusts.toFixed(2)} m/s</span>
              <Slider value={gusts} min={0} max={GUSTS_MAX} step={0.25} onChange={changeGusts} label="gusts" valueText={`${gusts.toFixed(2)} m/s`} />
            </div>
            <WindReadout />
            <label className="check">
              <input type="checkbox" checked={noisyGps} onChange={toggleGps} />
              everyday gps (meters off) instead of rtk
            </label>
            <label className="check">
              <input type="checkbox" checked={truth} onChange={toggleTruth} />
              fly on the real position (truth)
            </label>
            {/* hold to reset, so a stray tap doesn't wipe the flight */}
            <HoldButton className="reset" label="hold to reset" onConfirm={actions.reset}>
              reset
            </HoldButton>
          </div>
        ) : null}
        <Status />
      </section>
    </>
  );
}
