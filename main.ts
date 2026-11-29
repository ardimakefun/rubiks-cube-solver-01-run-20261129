// Rubik's Cube solver — my own implementation of Kociemba's two-phase algorithm.
//
// Approach: phase 1 drives the cube into the subgroup <U, D, R2, F2, L2, B2>
// (all corners oriented, all edges oriented, middle-slice edges in the slice),
// phase 2 finishes inside that subgroup. Search is iterative deepening on the
// phase-1 depth, with pruning tables (slice/flip, slice/twist, slice+corner,
// slice+edge, parity) computed at runtime from scratch — nothing is shipped in
// the repository, so the repo stays tiny and the tables cost ~1.5 s to build.
//
// Determinism: every search is cut off by a fixed NODE count, never by the
// clock. The program reads no clock and no environment value for variation.
// Per cube: take the first solution (<= 22 moves), then keep searching for a
// strictly shorter one until a fixed node budget is spent; the best solution
// found is always written, so no cube is ever left unanswered.
//
// Move numbering: move m = face * 3 + power, faces U=0 R=1 F=2 D=3 L=4 B=5,
// power 0 = clockwise quarter, 1 = half, 2 = counter-clockwise quarter.
// Each move counts 1 in the half-turn metric.
//
// Coordinates (all standard Kociemba coordinates, computed from the cubie
// model below): flip (edge orientation, 2048), twist (corner orientation,
// 2187), FRtoBR (middle-slice edges, 11880 = 495 slice positions x 24
// orders), URFtoDLF (corners 0..5, 20160), URtoDF (edges 0..5, 20160),
// URtoUL (edges 0..2, 1320), UBtoDF (edges 3..5, 1320).

import { mkdirSync, readdirSync, readFileSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';

// ------------------------------------------------------------------ tuning
const FIRST_MAXLEN = 22; // first solution: at most this many moves
const FIRST_NODES = 40_000_000; // safety node cap for the first solution
const IMPROVE_NODES = 20_000_000; // node budget per cube for shorter solutions
const ORDER_MOVES = false; // order candidate moves by remaining distance
const PHASE2_ORDER = false; // order phase-2 moves by remaining distance

// ------------------------------------------------------------------ cubie model
// Corner slots: URF=0 UFL=1 ULB=2 UBR=3 DFR=4 DLF=5 DBL=6 DRB=7.
// Edge slots:   UR=0 UF=1 UL=2 UB=3 DR=4 DF=5 DL=6 DB=7 FR=8 FL=9 BL=10 BR=11.
const FACES = 'URFDLB';
const MOVE_NAME = (m: number): string => FACES[(m / 3) | 0] + ['', '2', "'"][m % 3];

// The six clockwise quarter turns, as cubie permutations + orientation deltas.
// cp[i]/ep[i]: which cubie moves INTO slot i. co/eo: orientation added at slot i.
const BASE: { cp: number[]; co: number[]; ep: number[]; eo: number[] }[] = [
  { cp: [3, 0, 1, 2, 4, 5, 6, 7], co: [0, 0, 0, 0, 0, 0, 0, 0], ep: [3, 0, 1, 2, 4, 5, 6, 7, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] }, // U
  { cp: [4, 1, 2, 0, 7, 5, 6, 3], co: [2, 0, 0, 1, 1, 0, 0, 2], ep: [8, 1, 2, 3, 11, 5, 6, 7, 4, 9, 10, 0], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] }, // R
  { cp: [1, 5, 2, 3, 0, 4, 6, 7], co: [1, 2, 0, 0, 2, 1, 0, 0], ep: [0, 9, 2, 3, 4, 8, 6, 7, 1, 5, 10, 11], eo: [0, 1, 0, 0, 0, 1, 0, 0, 1, 1, 0, 0] }, // F
  { cp: [0, 1, 2, 3, 5, 6, 7, 4], co: [0, 0, 0, 0, 0, 0, 0, 0], ep: [0, 1, 2, 3, 5, 6, 7, 4, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] }, // D
  { cp: [0, 2, 6, 3, 4, 1, 5, 7], co: [0, 1, 2, 0, 0, 2, 1, 0], ep: [0, 1, 10, 3, 4, 5, 9, 7, 8, 2, 6, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] }, // L
  { cp: [0, 1, 3, 7, 4, 5, 2, 6], co: [0, 0, 1, 2, 0, 0, 2, 1], ep: [0, 1, 2, 11, 4, 5, 6, 10, 8, 9, 3, 7], eo: [0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 1, 1] }, // B
];

class Cubie {
  cp: number[];
  co: number[];
  ep: number[];
  eo: number[];
  constructor() {
    this.cp = [0, 1, 2, 3, 4, 5, 6, 7];
    this.co = [0, 0, 0, 0, 0, 0, 0, 0];
    this.ep = [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11];
    this.eo = [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0];
  }
  reset(): void {
    for (let i = 0; i < 8; i++) { this.cp[i] = i; this.co[i] = 0; }
    for (let i = 0; i < 12; i++) { this.ep[i] = i; this.eo[i] = 0; }
  }
  // Multiply by one clockwise quarter turn of `face` (this = this * turn).
  quarter(face: number): void {
    const t = BASE[face];
    const cp = new Array(8);
    const co = new Array(8);
    const ep = new Array(12);
    const eo = new Array(12);
    for (let i = 0; i < 8; i++) { const s = t.cp[i]; cp[i] = this.cp[s]; co[i] = (this.co[s] + t.co[i]) % 3; }
    for (let i = 0; i < 12; i++) { const s = t.ep[i]; ep[i] = this.ep[s]; eo[i] = (this.eo[s] + t.eo[i]) % 2; }
    this.cp = cp; this.co = co; this.ep = ep; this.eo = eo;
  }
  // Apply move number m (face + power).
  turn(m: number): void {
    const n = (m % 3) + 1;
    for (let k = 0; k < n; k++) this.quarter((m / 3) | 0);
  }
}

// Facelet indices (0-based) of each cubie slot, in the 54-letter string
// (faces U,R,F,D,L,B, nine facelets each, row by row from outside).
const CORNER_FACELET: number[][] = [
  [8, 9, 20], [6, 18, 38], [0, 36, 47], [2, 45, 11],
  [29, 26, 15], [27, 44, 24], [33, 53, 42], [35, 17, 51],
];
const EDGE_FACELET: number[][] = [
  [5, 10], [7, 19], [3, 37], [1, 46],
  [32, 16], [28, 25], [30, 43], [34, 52],
  [23, 12], [21, 41], [50, 39], [48, 14],
];
const CORNER_COLOR = ['URF', 'UFL', 'ULB', 'UBR', 'DFR', 'DLF', 'DBL', 'DRB'];
const EDGE_COLOR = ['UR', 'UF', 'UL', 'UB', 'DR', 'DF', 'DL', 'DB', 'FR', 'FL', 'BL', 'BR'];

// Parse a 54-letter facelet string into a cubie state; null if invalid.
function parseFacelets(s: string): Cubie | null {
  if (typeof s !== 'string' || !/^[URFDLB]{54}$/.test(s)) return null;
  for (let i = 0; i < 6; i++) if (s[9 * i + 4] !== FACES[i]) return null;
  const c = new Cubie();
  const seenC = new Set<number>();
  for (let i = 0; i < 8; i++) {
    const fl = CORNER_FACELET[i];
    let ori = 0;
    while (ori < 3 && s[fl[ori]] !== 'U' && s[fl[ori]] !== 'D') ori++;
    if (ori === 3) return null;
    const a = s[fl[ori]];
    const b = s[fl[(ori + 1) % 3]];
    const d = s[fl[(ori + 2) % 3]];
    let j = -1;
    for (let k = 0; k < 8; k++) {
      const cc = CORNER_COLOR[k];
      if (cc[0] === a && cc[1] === b && cc[2] === d) { j = k; break; }
    }
    if (j < 0 || seenC.has(j)) return null;
    seenC.add(j);
    c.cp[i] = j;
    c.co[i] = ori;
  }
  const seenE = new Set<number>();
  for (let i = 0; i < 12; i++) {
    const fl = EDGE_FACELET[i];
    const a = s[fl[0]];
    const b = s[fl[1]];
    let j = -1;
    let o = 0;
    for (let k = 0; k < 12; k++) {
      const ec = EDGE_COLOR[k];
      if (ec[0] === a && ec[1] === b) { j = k; break; }
    }
    if (j < 0) {
      for (let k = 0; k < 12; k++) {
        const ec = EDGE_COLOR[k];
        if (ec[0] === b && ec[1] === a) { j = k; o = 1; break; }
      }
    }
    if (j < 0 || seenE.has(j)) return null;
    seenE.add(j);
    c.ep[i] = j;
    c.eo[i] = o;
  }
  return c;
}

// ------------------------------------------------------------------ combinatorics
function choose(n: number, k: number): number {
  if (k < 0 || k > n) return 0;
  if (k > n - k) k = n - k;
  let s = 1;
  for (let i = n, j = 1; i > n - k; i--, j++) { s *= i; s /= j; }
  return s;
}
function fact(n: number): number {
  let r = 1;
  for (let i = 2; i <= n; i++) r *= i;
  return r;
}
// Rotate arr[l..r] one step left / right.
function rotLeft(arr: number[], l: number, r: number): void {
  const t = arr[l];
  for (let i = l; i < r; i++) arr[i] = arr[i + 1];
  arr[r] = t;
}
function rotRight(arr: number[], l: number, r: number): void {
  const t = arr[r];
  for (let i = r; i > l; i--) arr[i] = arr[i - 1];
  arr[l] = t;
}

// ------------------------------------------------------------------ coordinate codecs
// A permutation coordinate for the cubies lo..hi (inclusive) of the corners
// (total 8) or the edges (total 12). Index = combination * (n+1)! + Lehmer
// code, where the combination says WHICH slots hold our cubies and the
// Lehmer code says in which ORDER. `fromEnd` counts combinations from the
// far end of the slot list (used for the slice edges, so that the slice
// position index is the high part of the FRtoBR coordinate).
interface PermCodec {
  size: number;
  encode: (perm: number[]) => number;
  decode: (idx: number, perm: number[]) => void;
}
function makePermCodec(isCorner: boolean, lo: number, hi: number, fromEnd: boolean): PermCodec {
  const n = hi - lo; // our cubies are n+1 in number
  const total = isCorner ? 8 : 12;
  const f = fact(n + 1);
  const size = choose(total, n + 1) * f;
  return {
    size,
    encode(perm: number[]): number {
      const ours: number[] = new Array(n + 1);
      let a = 0;
      let x = 0;
      if (!fromEnd) {
        for (let j = 0; j < total; j++) {
          if (perm[j] >= lo && perm[j] <= hi) { a += choose(j, x + 1); ours[x] = perm[j]; x++; }
        }
      } else {
        for (let j = total - 1; j >= 0; j--) {
          if (perm[j] >= lo && perm[j] <= hi) { a += choose(total - 1 - j, x + 1); ours[n - x] = perm[j]; x++; }
        }
      }
      let b = 0;
      for (let j = n; j >= 0; j--) {
        let k = 0;
        while (ours[j] !== lo + j) { rotLeft(ours, 0, j); k++; }
        b = (j + 1) * b + k;
      }
      return a * f + b;
    },
    decode(idx: number, perm: number[]): void {
      const ours: number[] = new Array(n + 1);
      for (let i = 0; i <= n; i++) ours[i] = lo + i;
      let b = idx % f;
      let a = (idx / f) | 0;
      for (let j = 1; j <= n; j++) {
        const k = b % (j + 1);
        b = (b / (j + 1)) | 0;
        for (let t = 0; t < k; t++) rotRight(ours, 0, j);
      }
      for (let j = 0; j < total; j++) perm[j] = -1;
      let x = n;
      if (!fromEnd) {
        for (let j = total - 1; j >= 0; j--) {
          const c = choose(j, x + 1);
          if (a >= c) { perm[j] = ours[x]; a -= c; x--; }
        }
      } else {
        for (let j = 0; j < total; j++) {
          const c = choose(total - 1 - j, x + 1);
          if (a >= c) { perm[j] = ours[n - x]; a -= c; x--; }
        }
      }
    },
  };
}

// Corner orientation (base 3 over the first 7 corners; the 8th is forced).
const twistCodec = {
  size: 2187,
  encode(c: Cubie): number {
    let v = 0;
    for (let i = 0; i < 7; i++) v = 3 * v + c.co[i];
    return v;
  },
  decode(v: number, c: Cubie): void {
    let parity = 0;
    for (let i = 6; i >= 0; i--) {
      const o = v % 3;
      v = (v / 3) | 0;
      c.co[i] = o;
      parity += o;
    }
    c.co[7] = (3 - (parity % 3)) % 3;
  },
};
// Edge orientation (base 2 over the first 11 edges; the 12th is forced).
const flipCodec = {
  size: 2048,
  encode(c: Cubie): number {
    let v = 0;
    for (let i = 0; i < 11; i++) v = 2 * v + c.eo[i];
    return v;
  },
  decode(v: number, c: Cubie): void {
    let parity = 0;
    for (let i = 10; i >= 0; i--) {
      const o = v % 2;
      v = (v / 2) | 0;
      c.eo[i] = o;
      parity += o;
    }
    c.eo[11] = (2 - (parity % 2)) % 2;
  },
};

const codecURFtoDLF = makePermCodec(true, 0, 5, false); // corners URF..DLF: 20160
const codecURtoUL = makePermCodec(false, 0, 2, false); // edges UR,UF,UL: 1320
const codecUBtoDF = makePermCodec(false, 3, 5, false); // edges UB,DR,DF: 1320
const codecURtoDF = makePermCodec(false, 0, 5, false); // edges UR..DF: 20160
const codecFRtoBR = makePermCodec(false, 8, 11, true); // slice edges: 11880

function cornerParity(c: Cubie): number {
  let s = 0;
  for (let i = 7; i >= 1; i--) for (let j = i - 1; j >= 0; j--) if (c.cp[j] > c.cp[i]) s++;
  return s % 2;
}

// ------------------------------------------------------------------ tables
const N_TWIST = 2187;
const N_FLIP = 2048;
const N_SLICE = 495; // slice positions
const N_SLICE_PERM = 24; // orders of the 4 slice edges
const N_FRTOBR = 11880;
const N_URFTODLF = 20160;
const N_URTODF = 20160;
const N_URTOUL = 1320;
const N_UBTODF = 1320;

// Phase-2 moves: U, U2, U', R2, F2, D, D2, D', L2, B2.
const MOVES2 = [0, 1, 2, 4, 7, 9, 10, 11, 13, 16];
const IN_MOVES2 = new Uint8Array(18);
for (const m of MOVES2) IN_MOVES2[m] = 1;

// Allowed next moves after a move of face `last` (6 = no previous move):
// never the same face twice, and opposite faces only in U-before-D,
// R-before-L, F-before-B order — this kills duplicate sequences.
function nextMoves(moves: number[]): Int8Array[] {
  const out: Int8Array[] = [];
  for (let last = 0; last < 7; last++) {
    const list: number[] = [];
    for (const m of moves) {
      const face = (m / 3) | 0;
      if (last === 6 || (face !== last && face !== last - 3)) list.push(m);
    }
    out.push(Int8Array.from(list));
  }
  return out;
}
const ALL_MOVES = Array.from({ length: 18 }, (_, m) => m);
const NEXT1 = nextMoves(ALL_MOVES);
const NEXT2 = nextMoves(MOVES2);

// A quarter turn flips corner parity; a half turn does not.
function parityAfter(parity: number, m: number): number {
  return (m % 3) === 1 ? parity : 1 - parity;
}

interface Tables {
  twist: Int32Array;
  flip: Int32Array;
  frtobr: Int32Array;
  urftodlf: Int32Array;
  urtodf: Int32Array;
  urtoul: Int32Array;
  ubtodf: Int32Array;
  merge: Int32Array; // 336 x 336: URtoUL x UBtoDF -> URtoDF (valid in G1 only)
  sliceFlip: Uint8Array; // flip * 495 + slice
  sliceTwist: Uint8Array; // twist * 495 + slice
  sliceCorner: Uint8Array; // (urf * 24 + slicePerm) * 2 + parity
  sliceEdge: Uint8Array; // (urtodf * 24 + slicePerm) * 2 + parity
}

// Move table for one coordinate: apply each of the 18 moves to a cube that
// carries only that coordinate and read the coordinate back.
function buildMoveTable(
  codec: PermCodec | null,
  size: number,
  isCorner: boolean,
  get: (c: Cubie) => number,
  set: (v: number, c: Cubie) => void,
): Int32Array {
  const table = new Int32Array(size * 18);
  const cube = new Cubie();
  for (let i = 0; i < size; i++) {
    cube.reset();
    set(i, cube);
    for (let face = 0; face < 6; face++) {
      for (let p = 0; p < 3; p++) {
        cube.quarter(face);
        table[i * 18 + face * 3 + p] = get(cube);
      }
      cube.quarter(face); // 4th quarter turn restores the face
    }
  }
  return table;
}

// Breadth-first pruning table: distance from 0 under the given moves.
function buildPruning(size: number, moves: number[], next: (i: number, m: number) => number): Uint8Array {
  const table = new Uint8Array(size).fill(255);
  table[0] = 0;
  const queue = new Int32Array(size);
  let head = 0;
  let tail = 0;
  queue[tail++] = 0;
  while (head < tail) {
    const i = queue[head++];
    const d = table[i] + 1;
    for (const m of moves) {
      const j = next(i, m);
      if (table[j] === 255) {
        table[j] = d;
        queue[tail++] = j;
      }
    }
  }
  return table;
}

function buildTables(): Tables {
  const twist = buildMoveTable(null, N_TWIST, true,
    (c) => twistCodec.encode(c), (v, c) => twistCodec.decode(v, c));
  const flip = buildMoveTable(null, N_FLIP, false,
    (c) => flipCodec.encode(c), (v, c) => flipCodec.decode(v, c));
  const frtobr = buildMoveTable(codecFRtoBR, N_FRTOBR, false,
    (c) => codecFRtoBR.encode(c.ep), (v, c) => codecFRtoBR.decode(v, c.ep));
  const urftodlf = buildMoveTable(codecURFtoDLF, N_URFTODLF, true,
    (c) => codecURFtoDLF.encode(c.cp), (v, c) => codecURFtoDLF.decode(v, c.cp));
  const urtodf = buildMoveTable(codecURtoDF, N_URTODF, false,
    (c) => codecURtoDF.encode(c.ep), (v, c) => codecURtoDF.decode(v, c.ep));
  const urtoul = buildMoveTable(codecURtoUL, N_URTOUL, false,
    (c) => codecURtoUL.encode(c.ep), (v, c) => codecURtoUL.decode(v, c.ep));
  const ubtodf = buildMoveTable(codecUBtoDF, N_UBTODF, false,
    (c) => codecUBtoDF.encode(c.ep), (v, c) => codecUBtoDF.decode(v, c.ep));

  // Merge table: in G1 the edges UR,UF,UL sit among the 8 non-slice slots
  // (336 orders) and so do UB,DR,DF; together they give URtoDF.
  const merge = new Int32Array(336 * 336);
  const a = new Cubie();
  const b = new Cubie();
  for (let x = 0; x < 336; x++) {
    for (let y = 0; y < 336; y++) {
      a.reset();
      b.reset();
      codecURtoUL.decode(x, a.ep);
      codecUBtoDF.decode(y, b.ep);
      let bad = false;
      for (let i = 0; i < 8; i++) {
        if (a.ep[i] !== -1) {
          if (b.ep[i] !== -1) { bad = true; break; }
          b.ep[i] = a.ep[i];
        }
      }
      merge[x * 336 + y] = bad ? -1 : codecURtoDF.encode(b.ep);
    }
  }

  // Phase-1 pruning: (flip, slice) and (twist, slice). The slice coordinate
  // is the high part of FRtoBR (index / 24).
  const sliceFlip = buildPruning(N_SLICE * N_FLIP, ALL_MOVES, (i, m) => {
    const slice = i % N_SLICE;
    const fl = (i / N_SLICE) | 0;
    return flip[fl * 18 + m] * N_SLICE + ((frtobr[slice * N_SLICE_PERM * 18 + m] / N_SLICE_PERM) | 0);
  });
  const sliceTwist = buildPruning(N_SLICE * N_TWIST, ALL_MOVES, (i, m) => {
    const slice = i % N_SLICE;
    const tw = (i / N_SLICE) | 0;
    return twist[tw * 18 + m] * N_SLICE + ((frtobr[slice * N_SLICE_PERM * 18 + m] / N_SLICE_PERM) | 0);
  });
  // Phase-2 pruning: (corner coord, slice order, parity) and (edge coord,
  // slice order, parity). Inside G1 the FRtoBR coordinate IS the slice order
  // (< 24), because the slice edges already sit in the slice slots.
  const sliceCorner = buildPruning(N_SLICE_PERM * N_URFTODLF * 2, MOVES2, (i, m) => {
    const parity = i % 2;
    const slice = ((i / 2) | 0) % N_SLICE_PERM;
    const c = ((i / 2 / N_SLICE_PERM) | 0);
    return (urftodlf[c * 18 + m] * N_SLICE_PERM + frtobr[slice * 18 + m]) * 2 + parityAfter(parity, m);
  });
  const sliceEdge = buildPruning(N_SLICE_PERM * N_URTODF * 2, MOVES2, (i, m) => {
    const parity = i % 2;
    const slice = ((i / 2) | 0) % N_SLICE_PERM;
    const c = ((i / 2 / N_SLICE_PERM) | 0);
    return (urtodf[c * 18 + m] * N_SLICE_PERM + frtobr[slice * 18 + m]) * 2 + parityAfter(parity, m);
  });
  return { twist, flip, frtobr, urftodlf, urtodf, urtoul, ubtodf, merge, sliceFlip, sliceTwist, sliceCorner, sliceEdge };
}

// ------------------------------------------------------------------ search
interface SolveResult {
  moves: number[] | null;
  nodes: number;
}

// Shortest solution found within maxLen moves and nodeBudget nodes.
// With firstOnly, stops at the first solution (the baseline behaviour);
// otherwise keeps searching for shorter ones until the budget is spent.
function solveCube(t: Tables, start: Cubie, maxLen: number, nodeBudget: number, firstOnly: boolean): SolveResult {
  const flip0 = flipCodec.encode(start);
  const twist0 = twistCodec.encode(start);
  const frtobr0 = codecFRtoBR.encode(start.ep);
  const slice0 = (frtobr0 / N_SLICE_PERM) | 0;
  const parity0 = cornerParity(start);
  const urftodlf0 = codecURFtoDLF.encode(start.cp);
  const urtoul0 = codecURtoUL.encode(start.ep);
  const ubtodf0 = codecUBtoDF.encode(start.ep);

  const path = new Int8Array(64);
  // Scratch space for move ordering, one row per search depth (recursion
  // would clobber a single shared row).
  const ordKey = new Int32Array(64 * 18);
  const ordMove = new Int8Array(64 * 18);
  let best: number[] | null = null;
  let bestLen = maxLen + 1;
  let spent = 0;
  let stop = false;

  const dist1 = (flip: number, twist: number, slice: number): number =>
    Math.max(t.sliceFlip[N_SLICE * flip + slice], t.sliceTwist[N_SLICE * twist + slice]);
  const dist2 = (urtodf: number, urftodlf: number, frtobr: number, parity: number): number =>
    Math.max(
      t.sliceEdge[(N_SLICE_PERM * urtodf + frtobr) * 2 + parity],
      t.sliceCorner[(N_SLICE_PERM * urftodlf + frtobr) * 2 + parity],
    );

  // Order the candidate moves at this node by the distance that remains
  // after each of them (then by move number, so the order is deterministic).
  // Writes the ordered moves into ordMove[depth*18 .. depth*18+n) and
  // returns n. Only used when the corresponding ORDER flag is on.
  function orderByDist1(depth: number, flip: number, twist: number, slice: number, last: number): number {
    const cand = NEXT1[last];
    const base = depth * 18;
    let n = 0;
    for (let k = 0; k < cand.length; k++) {
      const m = cand[k];
      const nf = t.flip[flip * 18 + m];
      const nt = t.twist[twist * 18 + m];
      const ns = (t.frtobr[slice * N_SLICE_PERM * 18 + m] / N_SLICE_PERM) | 0;
      ordKey[base + n] = dist1(nf, nt, ns);
      ordMove[base + n] = m;
      n++;
    }
    for (let i = 1; i < n; i++) {
      const kk = ordKey[base + i];
      const mm = ordMove[base + i];
      let j = i - 1;
      while (j >= 0 && (ordKey[base + j] > kk || (ordKey[base + j] === kk && ordMove[base + j] > mm))) {
        ordKey[base + j + 1] = ordKey[base + j];
        ordMove[base + j + 1] = ordMove[base + j];
        j--;
      }
      ordKey[base + j + 1] = kk;
      ordMove[base + j + 1] = mm;
    }
    return n;
  }

  function orderByDist2(depth: number, urtodf: number, urftodlf: number, frtobr: number, parity: number, last: number): number {
    const cand = NEXT2[last];
    const base = depth * 18;
    let n = 0;
    for (let k = 0; k < cand.length; k++) {
      const m = cand[k];
      ordKey[base + n] = dist2(
        t.urtodf[urtodf * 18 + m],
        t.urftodlf[urftodlf * 18 + m],
        t.frtobr[frtobr * 18 + m],
        parityAfter(parity, m),
      );
      ordMove[base + n] = m;
      n++;
    }
    for (let i = 1; i < n; i++) {
      const kk = ordKey[base + i];
      const mm = ordMove[base + i];
      let j = i - 1;
      while (j >= 0 && (ordKey[base + j] > kk || (ordKey[base + j] === kk && ordMove[base + j] > mm))) {
        ordKey[base + j + 1] = ordKey[base + j];
        ordMove[base + j + 1] = ordMove[base + j];
        j--;
      }
      ordKey[base + j + 1] = kk;
      ordMove[base + j + 1] = mm;
    }
    return n;
  }

  function phase2(depth: number, togo: number, urtodf: number, urftodlf: number, frtobr: number, parity: number, last: number): boolean {
    if (++spent > nodeBudget) {
      stop = true;
      return false;
    }
    if (togo === 0) return dist2(urtodf, urftodlf, frtobr, parity) === 0;
    if (dist2(urtodf, urftodlf, frtobr, parity) > togo) return false;
    if (PHASE2_ORDER) {
      const n = orderByDist2(depth, urtodf, urftodlf, frtobr, parity, last);
      const base = depth * 18;
      for (let i = 0; i < n; i++) {
        const m = ordMove[base + i];
        path[depth] = m;
        if (
          phase2(
            depth + 1, togo - 1,
            t.urtodf[urtodf * 18 + m], t.urftodlf[urftodlf * 18 + m],
            t.frtobr[frtobr * 18 + m], parityAfter(parity, m), (m / 3) | 0,
          )
        ) return true;
        if (stop) return false;
      }
      return false;
    }
    const next = NEXT2[last];
    for (let k = 0; k < next.length; k++) {
      const m = next[k];
      path[depth] = m;
      if (
        phase2(
          depth + 1, togo - 1,
          t.urtodf[urtodf * 18 + m], t.urftodlf[urftodlf * 18 + m],
          t.frtobr[frtobr * 18 + m], parityAfter(parity, m), (m / 3) | 0,
        )
      ) return true;
      if (stop) return false;
    }
    return false;
  }

  function runPhase2(d1: number): void {
    let urftodlf = urftodlf0;
    let frtobr = frtobr0;
    let parity = parity0;
    let urtoul = urtoul0;
    let ubtodf = ubtodf0;
    for (let i = 0; i < d1; i++) {
      const m = path[i];
      urftodlf = t.urftodlf[urftodlf * 18 + m];
      frtobr = t.frtobr[frtobr * 18 + m];
      parity = parityAfter(parity, m);
      urtoul = t.urtoul[urtoul * 18 + m];
      ubtodf = t.ubtodf[ubtodf * 18 + m];
    }
    const urtodf = t.merge[urtoul * 336 + ubtodf];
    const last = d1 === 0 ? 6 : (path[d1 - 1] / 3) | 0;
    const d2min = dist2(urtodf, urftodlf, frtobr, parity);
    for (let d2 = d2min; d1 + d2 < bestLen; d2++) {
      if (phase2(d1, d2, urtodf, urftodlf, frtobr, parity, last)) {
        best = Array.from(path.subarray(0, d1 + d2));
        bestLen = d1 + d2;
        if (firstOnly) stop = true;
        return;
      }
      if (stop) return;
    }
  }

  function phase1(depth: number, togo: number, flip: number, twist: number, slice: number, last: number): void {
    if (++spent > nodeBudget) {
      stop = true;
      return;
    }
    if (togo === 0) {
      // In G1. Skip when the last phase-1 move is itself a phase-2 move:
      // that same solution is found with a one-shorter phase 1 instead.
      if (dist1(flip, twist, slice) === 0 && (depth === 0 || !IN_MOVES2[path[depth - 1]])) runPhase2(depth);
      return;
    }
    if (dist1(flip, twist, slice) > togo) return;
    if (ORDER_MOVES) {
      const n = orderByDist1(depth, flip, twist, slice, last);
      const base = depth * 18;
      for (let i = 0; i < n; i++) {
        const m = ordMove[base + i];
        path[depth] = m;
        phase1(
          depth + 1, togo - 1,
          t.flip[flip * 18 + m], t.twist[twist * 18 + m],
          (t.frtobr[slice * N_SLICE_PERM * 18 + m] / N_SLICE_PERM) | 0, (m / 3) | 0,
        );
        if (stop) return;
      }
      return;
    }
    const next = NEXT1[last];
    for (let k = 0; k < next.length; k++) {
      const m = next[k];
      path[depth] = m;
      phase1(
        depth + 1, togo - 1,
        t.flip[flip * 18 + m], t.twist[twist * 18 + m],
        (t.frtobr[slice * N_SLICE_PERM * 18 + m] / N_SLICE_PERM) | 0, (m / 3) | 0,
      );
      if (stop) return;
    }
  }

  for (let d1 = 0; d1 < bestLen && !stop; d1++) phase1(0, d1, flip0, twist0, slice0, 6);
  return { moves: best, nodes: Math.min(spent, nodeBudget) };
}

// ------------------------------------------------------------------ driver
const INPUT_DIR = process.env.MAKEFUN_INPUT_DIR ?? '/input';
const OUTPUT_DIR = process.env.MAKEFUN_OUTPUT_DIR ?? '/output';

function solveOne(t: Tables, cube: Cubie): number[] | null {
  let r = solveCube(t, cube, FIRST_MAXLEN, FIRST_NODES, true);
  let best = r.moves;
  // Two-phase always finds a <= 22-move solution in practice; escalate the
  // length cap (same node cap) rather than ever leaving a cube unanswered.
  if (!best) {
    r = solveCube(t, cube, 26, FIRST_NODES, true);
    best = r.moves;
  }
  if (!best) {
    r = solveCube(t, cube, 30, FIRST_NODES, true);
    best = r.moves;
  }
  if (best) {
    const improved = solveCube(t, cube, best.length - 1, IMPROVE_NODES, false);
    if (improved.moves) best = improved.moves;
  }
  return best;
}

const tables = buildTables();
for (const id of readdirSync(INPUT_DIR).sort()) {
  const cube = parseFacelets(readFileSync(join(INPUT_DIR, id, 'cube.txt'), 'utf8').trim());
  if (cube === null) throw new Error(`${id}/cube.txt names no cube`);
  const best = solveOne(tables, cube);
  mkdirSync(join(OUTPUT_DIR, id), { recursive: true });
  writeFileSync(join(OUTPUT_DIR, id, 'solution.txt'), (best ?? []).map(MOVE_NAME).join(' ') + '\n');
}
