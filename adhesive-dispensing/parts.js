import flange from '../assets/workpieces/flange.js';
import glass from '../assets/workpieces/glass.js';

export const table = { x:1.86, y:-.12, z:.88 };
export const parts = {
  glass: {
    title:'2010 Toyota Yaris windshield', height:1.08, area:40, gap:.012,
    patterns:{ perimeter:'Windshield bond', inset:'Inset seal' },
  },
  gearbox: {
    title:'Open reduction gearbox', height:.963, area:8, gap:.004,
    patterns:{ perimeter:'Cover seal', inner:'Inner seal' },
  },
};

// Smooth height and derivatives of the NCAC pane, in the fixture frame.
// Coefficients were fitted in mm using x/500 and y/500 as polynomial variables.
export function glassSurface(x,y) {
  const u = [1], v = [1];
  let z = 0, dx = 0, dy = 0, k = 0;
  for (let degree=0; degree<=10; degree++) {
    if (degree) {
      u.push(u[degree-1]*2*x);
      v.push(v[degree-1]*2*y);
    }
    for (let i=0; i<=degree; i++) {
      const j = degree-i, c = glass.coefficients[k++]/1000;
      z += c*u[i]*v[j];
      if (i) dx += 2*c*i*u[i-1]*v[j];
      if (j) dy += 2*c*j*u[i]*v[j-1];
    }
  }
  const norm = Math.hypot(dx,dy,1);
  return { z, normal:[-dx/norm,-dy/norm,1/norm] };
}

export function normalAt(part,x,y) {
  if (part === 'gearbox') return [0,0,1];
  return glassSurface(x,y).normal;
}

export function surface(part, x,y) {
  const { height,gap } = parts[part];
  const { z,normal } = part === 'glass' ? glassSurface(x,y) : { z:0, normal:normalAt(part,x,y) };
  return { xyz:[table.x+x,table.y+y,height+z], normal, gap };
}

export function preset(part,name) {
  if (part === 'gearbox') return flange[name];
  // Start on the long edge, away from the corner bends.
  const loop = glass[name].slice(0,-1).reverse();
  const start = loop.findIndex(([x,y]) => x < .32 && y > .3);
  return loop.slice(start).concat(loop.slice(0,start+1));
}

// Clip sketch input to the actual glass inset, including the bowed top edge.
export function onGlass(x,y) {
  let inside = false, best = Infinity, closest;
  for (let i=1; i<glass.drawing.length; i++) {
    const [a,b] = glass.drawing[i-1], [c,d] = glass.drawing[i];
    const dx = c-a, dy = d-b;
    if ((b>y) !== (d>y) && x < a+dx*(y-b)/dy) inside = !inside;
    const t = Math.max(0,Math.min(1,((x-a)*dx+(y-b)*dy)/(dx*dx+dy*dy)));
    const u = a+t*dx, v = b+t*dy;
    const dist = (u-x)**2+(v-y)**2;
    if (dist < best) { best = dist; closest = [u,v]; }
  }
  return inside ? [x,y] : closest;
}
