// World-space layout, Z up, in metres. The stainless bench is stretched in
// depth for the two instruments and lowered to place its top at BENCH.top.
export const BENCH = { x: 0.715, top: 0.870, width: 1.8, depth: 0.91 };
export const DOCK_HEIGHT = 0.010;
export const STATIONS = {
  rack: [0.39, 0.47, BENCH.top + DOCK_HEIGHT],
  bypass: [0.61, 0.13, 1.08],
  analyzer: [0.42, -0.44, BENCH.top + DOCK_HEIGHT],
};
export const INSTRUMENTS = {
  centrifuge: [0.93, 0.23, BENCH.top],
  analyzer: [0.93, -0.47, BENCH.top],
  washBottle: [0.96, 0.63, BENCH.top],
};
export const RACK = { width: 0.140, depth: 0.050, rimHeight: 0.155, tubePitch: 0.022, tubes: 6 };

export const LAB_OBSTACLES = [
  { name: 'bench top', c: [BENCH.x, 0, BENCH.top - 0.020], h: [BENCH.depth / 2, BENCH.width / 2, 0.020] },
  { name: 'centrifuge body', c: [INSTRUMENTS.centrifuge[0], INSTRUMENTS.centrifuge[1], BENCH.top + 0.080], h: [0.153, 0.116, 0.080] },
  { name: 'centrifuge lid', c: [INSTRUMENTS.centrifuge[0] + 0.119, INSTRUMENTS.centrifuge[1], BENCH.top + 0.278], h: [0.048, 0.107, 0.115] },
  { name: 'spectrophotometer', c: [INSTRUMENTS.analyzer[0], INSTRUMENTS.analyzer[1], BENCH.top + 0.101], h: [0.168, 0.137, 0.102] },
  { name: 'wash bottle', c: [INSTRUMENTS.washBottle[0], INSTRUMENTS.washBottle[1] - 0.017, BENCH.top + 0.137], h: [0.039, 0.055, 0.137] },
];
