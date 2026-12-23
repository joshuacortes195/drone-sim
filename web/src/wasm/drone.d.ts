// what the compiled drone module hands back to the page
export interface Drone {
  HEAPF64: Float64Array;
  _reset(x: number, y: number, z: number, yaw: number): void;
  _set_target(x: number, y: number, z: number, yaw: number): void;
  _advance(steps: number): void;
  _state_now(): number;
  _state_prev(): number;
  _rotor_pos(i: number, axis: number): number;
  _step_size(): number;
  _new_city(seed: number): number;
  _boxes_ptr(): number;
  _fly_to(x: number, y: number, z: number): number;
  _path_ptr(): number;
  _path_done(): number;
  _add_box(x0: number, y0: number, z0: number, x1: number, y1: number, z1: number): number;
  _path_len(): number;
  _replan_count(): number;
  _is_stuck(): number;
  _est_now(): number;
  _est_prev(): number;
  _hits_ptr(): number;
  _hits_len(): number;
  _sim_tick(): number;
  _set_wind(breeze: number, gusts: number): void;
  _wind_now(): number;
  _set_noisy_gps(on: number): void;
  _set_truth(on: number): void;
  _is_crashed(): number;
  _land(x: number, y: number): void;
  _is_landed(): number;
  _lawnmower_route(x0: number, y0: number, x1: number, y1: number, z: number, spacing: number): number;
  _route_ptr(): number;
}

// loads the .wasm file and resolves once the module is ready
export default function createDrone(): Promise<Drone>;
