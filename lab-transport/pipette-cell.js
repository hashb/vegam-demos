import { BENCH, LAB_OBSTACLES } from './cell.js';

export const PIPETTE = {
  capacity: 20,    // mL
  glassLength: 0.435,
  nozzle: 0.080,  // flange to the visible glass at the controller nose
  barrelRadius: 0.0064,
  boreRadius: 0.0048,
  taperLength: 0.045,
};
export const TIP_OFFSET = PIPETTE.nozzle + PIPETTE.glassLength;
export const BEAKER = { radius: 0.024, height: 0.0706, bottom: 0.0025, sourceVolume: 75 };
export const SOURCE = [0.40, 0.46, BENCH.top];
export const DESTINATION = [0.42, -0.45, BENCH.top];
export const ASPIRATE_SECONDS = 2.3;
export const DISPENSE_SECONDS = 2.8;
export const PIPETTE_OBSTACLES = LAB_OBSTACLES;
