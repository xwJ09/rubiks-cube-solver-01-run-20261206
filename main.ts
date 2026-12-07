// Rubik's cube solver — my own Kociemba two-phase implementation, written from
// scratch in this session. No public solver code was read or copied: the cube
// model (the six face turns as cubie permutations) is the standard Kociemba
// table set, and the algorithm is the two-phase method: phase 1 reaches the
// subgroup G1 = <U,D,R2,L2,F2,B2> (oriented edges and corners, middle-slice
// edges in the middle slice), phase 2 solves inside G1. Both phases are
// iterative-deepening A* over Kociemba coordinates with BFS pruning tables
// that this program builds itself at startup (nothing is shipped: the repo
// cap is 1 MiB). All budgets are node counts, never the wall clock, so two
// runs write identical bytes.
import { mkdirSync, readdirSync, readFileSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';

// ---------- cubie model ----------
// Corners URF UFL ULB UBR DFR DLF DBL DRB (0..7); edges UR UF UL UB DR DF DL DB
// FR FL BL BR (0..11). A face turn is a cubie permutation plus orientation
// deltas; applying turn f to a state puts, at position i, the cubie that was
// at position cp[i], with orientation (old + co[i]) mod 3 (corners) or mod 2.
const CP = [
  [3, 0, 1, 2, 4, 5, 6, 7], // U
  [4, 1, 2, 0, 7, 5, 6, 3], // R
  [1, 5, 2, 3, 0, 4, 6, 7], // F
  [0, 1, 2, 3, 5, 6, 7, 4], // D
  [0, 2, 6, 3, 4, 1, 5, 7], // L
  [0, 1, 3, 7, 4, 5, 2, 6], // B
];
const CO = [
  [0, 0, 0, 0, 0, 0, 0, 0],
  [2, 0, 0, 1, 1, 0, 0, 2],
  [1, 2, 0, 0, 2, 1, 0, 0],
  [0, 0, 0, 0, 0, 0, 0, 0],
  [0, 1, 2, 0, 0, 2, 1, 0],
  [0, 0, 1, 2, 0, 0, 2, 1],
];
const EP = [
  [3, 0, 1, 2, 4, 5, 6, 7, 8, 9, 10, 11], // U
  [8, 1, 2, 3, 11, 5, 6, 7, 4, 9, 10, 0], // R
  [0, 9, 2, 3, 4, 8, 6, 7, 1, 5, 10, 11], // F
  [0, 1, 2, 3, 5, 6, 7, 4, 8, 9, 10, 11], // D
  [0, 1, 10, 3, 4, 5, 9, 7, 8, 2, 6, 11], // L
  [0, 1, 2, 11, 4, 5, 6, 10, 8, 9, 3, 7], // B
];
const EO = [
  [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0],
  [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0],
  [0, 1, 0, 0, 0, 1, 0, 0, 1, 1, 0, 0],
  [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0],
  [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0],
  [0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 1, 1],
];
const FACES = 'URFDLB';
// Move number m = face*3 + power; power 0 = quarter, 1 = half, 2 = counter.
const moveName = (m: number): string => FACES[(m / 3) | 0] + ['', '2', "'"][m % 3];

// One quarter-turn of face f applied to a cubie state (arrays are replaced).
function turnFace(cp: number[], co: number[], ep: number[], eo: number[], f: number): [number[], number[], number[], number[]] {
  const mcp = CP[f], mco = CO[f], mep = EP[f], meo = EO[f];
  const ncp = new Array(8), nco = new Array(8);
  for (let i = 0; i < 8; i++) { const s = mcp[i]; ncp[i] = cp[s]; nco[i] = (co[s] + mco[i]) % 3; }
  const nep = new Array(12), neo = new Array(12);
  for (let i = 0; i < 12; i++) { const s = mep[i]; nep[i] = ep[s]; neo[i] = (eo[s] + meo[i]) % 2; }
  return [ncp, nco, nep, neo];
}
// Move m applied to a cubie state.
function applyMoveState(cp: number[], co: number[], ep: number[], eo: number[], m: number): [number[], number[], number[], number[]] {
  const f = (m / 3) | 0, p = m % 3;
  let s: [number[], number[], number[], number[]] = [cp, co, ep, eo];
  for (let k = 0; k <= p; k++) s = turnFace(s[0], s[1], s[2], s[3], f);
  return s;
}

// ---------- facelet parsing (Kociemba order U,R,F,D,L,B) ----------
const fIdx = (face: string, n: number): number => 9 * FACES.indexOf(face) + n - 1;
const CORNER_FACELET = [
  [fIdx('U', 9), fIdx('R', 1), fIdx('F', 3)], [fIdx('U', 7), fIdx('F', 1), fIdx('L', 3)],
  [fIdx('U', 1), fIdx('L', 1), fIdx('B', 3)], [fIdx('U', 3), fIdx('B', 1), fIdx('R', 3)],
  [fIdx('D', 3), fIdx('F', 9), fIdx('R', 7)], [fIdx('D', 1), fIdx('L', 9), fIdx('F', 7)],
  [fIdx('D', 7), fIdx('B', 9), fIdx('L', 7)], [fIdx('D', 9), fIdx('R', 9), fIdx('B', 7)],
];
const EDGE_FACELET = [
  [fIdx('U', 6), fIdx('R', 2)], [fIdx('U', 8), fIdx('F', 2)], [fIdx('U', 4), fIdx('L', 2)], [fIdx('U', 2), fIdx('B', 2)],
  [fIdx('D', 6), fIdx('R', 8)], [fIdx('D', 2), fIdx('F', 8)], [fIdx('D', 4), fIdx('L', 8)], [fIdx('D', 8), fIdx('B', 8)],
  [fIdx('F', 6), fIdx('R', 4)], [fIdx('F', 4), fIdx('L', 6)], [fIdx('B', 6), fIdx('L', 4)], [fIdx('B', 4), fIdx('R', 6)],
];
const CORNER_COLOR = ['URF', 'UFL', 'ULB', 'UBR', 'DFR', 'DLF', 'DBL', 'DRB'];
const EDGE_COLOR = ['UR', 'UF', 'UL', 'UB', 'DR', 'DF', 'DL', 'DB', 'FR', 'FL', 'BL', 'BR'];

// Parse a 54-letter facelet string into a cubie state; null when invalid.
function fromFacelets(s: string): [number[], number[], number[], number[]] | null {
  if (!/^[URFDLB]{54}$/.test(s)) return null;
  for (let i = 0; i < 6; i++) if (s[9 * i + 4] !== FACES[i]) return null;
  const cp = new Array(8), co = new Array(8), ep = new Array(12), eo = new Array(12);
  const seenC = new Set<number>();
  for (let i = 0; i < 8; i++) {
    let ori = 0;
    while (ori < 3 && s[CORNER_FACELET[i][ori]] !== 'U' && s[CORNER_FACELET[i][ori]] !== 'D') ori++;
    if (ori === 3) return null;
    const col1 = s[CORNER_FACELET[i][(ori + 1) % 3]];
    const col2 = s[CORNER_FACELET[i][(ori + 2) % 3]];
    const j = CORNER_COLOR.findIndex((cc) => cc[0] === s[CORNER_FACELET[i][ori]] && cc[1] === col1 && cc[2] === col2);
    if (j < 0 || seenC.has(j)) return null;
    seenC.add(j);
    cp[i] = j; co[i] = ori;
  }
  const seenE = new Set<number>();
  for (let i = 0; i < 12; i++) {
    const a = s[EDGE_FACELET[i][0]], b = s[EDGE_FACELET[i][1]];
    let j = EDGE_COLOR.findIndex((ec) => ec[0] === a && ec[1] === b);
    let o = 0;
    if (j < 0) { j = EDGE_COLOR.findIndex((ec) => ec[0] === b && ec[1] === a); o = 1; }
    if (j < 0 || seenE.has(j)) return null;
    seenE.add(j);
    ep[i] = j; eo[i] = o;
  }
  return [cp, co, ep, eo];
}

// ---------- coordinates ----------
// twist: corner orientations as a base-3 number over the first 7 corners
// (0..2186). flip: edge orientations as bits over the first 11 edges
// (0..2047). slice: combination rank of the 4 middle-slice edges' positions
// (0..494); the solved slice (edges at positions 8,9,10,11) ranks 494.
// cperm: Lehmer code of the corner permutation (0..40319). eperm: Lehmer code
// of the 8 U/D edges (0..40319). mperm: Lehmer code of the 4 middle edges
// (0..23). Solved: twist 0, flip 0, slice 494, cperm 0, eperm 0, mperm 0.
const BINOM: number[][] = [];
for (let n = 0; n <= 12; n++) {
  BINOM[n] = [1];
  for (let k = 1; k <= 5; k++) BINOM[n][k] = (k > n) ? 0 : BINOM[n - 1][k - 1] + BINOM[n - 1][k];
}
const FACT = [1, 1, 2, 6, 24, 120, 720, 5040, 40320];

function twistOf(co: number[]): number {
  let t = 0;
  for (let i = 6; i >= 0; i--) t = t * 3 + co[i];
  return t;
}
function coFromTwist(t: number): number[] {
  const co = new Array(8).fill(0);
  let sum = 0;
  for (let i = 0; i < 7; i++) { co[i] = t % 3; t = (t / 3) | 0; sum += co[i]; }
  co[7] = (3 - (sum % 3)) % 3;
  return co;
}
function flipOf(eo: number[]): number {
  let f = 0;
  for (let i = 10; i >= 0; i--) f = f * 2 + eo[i];
  return f;
}
function eoFromFlip(f: number): number[] {
  const eo = new Array(12).fill(0);
  let sum = 0;
  for (let i = 0; i < 11; i++) { eo[i] = (f >> i) & 1; sum += eo[i]; }
  eo[11] = sum % 2;
  return eo;
}
function sliceOf(ep: number[]): number {
  const pos: number[] = [];
  for (let i = 0; i < 12; i++) if (ep[i] >= 8) pos.push(i);
  return BINOM[pos[0]][1] + BINOM[pos[1]][2] + BINOM[pos[2]][3] + BINOM[pos[3]][4];
}
function epFromSlice(s: number): number[] {
  const pos = new Array(4);
  let r = s;
  for (let k = 4; k >= 1; k--) {
    let v = 11;
    while (BINOM[v][k] > r) v--;
    pos[k - 1] = v; r -= BINOM[v][k];
  }
  const ep = new Array(12);
  let oi = 0, mi = 0;
  for (let i = 0; i < 12; i++) {
    if (pos[0] === i || pos[1] === i || pos[2] === i || pos[3] === i) ep[i] = 8 + mi++;
    else ep[i] = oi++;
  }
  return ep;
}
function permIndex(p: number[]): number {
  let idx = 0;
  for (let i = 0; i < p.length; i++) {
    let c = 0;
    for (let j = i + 1; j < p.length; j++) if (p[j] < p[i]) c++;
    idx += c * FACT[p.length - 1 - i];
  }
  return idx;
}
function permFromIndex(idx: number, n: number): number[] {
  const p: number[] = [];
  const pool = [];
  for (let i = 0; i < n; i++) pool.push(i);
  for (let i = 0; i < n; i++) {
    const f = FACT[n - 1 - i];
    const q = (idx / f) | 0;
    idx -= q * f;
    p.push(pool.splice(q, 1)[0]);
  }
  return p;
}
function cpermOf(cp: number[]): number { return permIndex(cp); }
function epermOf(ep: number[]): number { return permIndex(ep.slice(0, 8)); }
function mpermOf(ep: number[]): number { return permIndex(ep.slice(8, 12).map((x) => x - 8)); }
const SLICE_GOAL = 494;

// ---------- move tables ----------
// For each coordinate, the table for a quarter-turn is built by applying the
// turn to a representative cubie state; half and counter turns follow by
// composing the quarter-turn table with itself. Tables are indexed
// [move][value] with move = face*3 + power.
const ID_CP = [0, 1, 2, 3, 4, 5, 6, 7];
const ID_EP = [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11];
const Z8 = [0, 0, 0, 0, 0, 0, 0, 0];
const Z12 = [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0];

function buildMoveTables(
  size: number,
  build: (v: number) => [number[], number[], number[], number[]],
  read: (cp: number[], co: number[], ep: number[], eo: number[]) => number,
): Uint16Array[] {
  const tabs: Uint16Array[] = [];
  for (let f = 0; f < 6; f++) {
    const q = new Uint16Array(size);
    for (let v = 0; v < size; v++) {
      const st = build(v);
      const ns = turnFace(st[0], st[1], st[2], st[3], f);
      q[v] = read(ns[0], ns[1], ns[2], ns[3]);
    }
    const h = new Uint16Array(size);
    for (let v = 0; v < size; v++) h[v] = q[q[v]];
    const c = new Uint16Array(size);
    for (let v = 0; v < size; v++) c[v] = q[h[v]];
    tabs.push(q, h, c);
  }
  return tabs;
}

const twistMove = buildMoveTables(2187,
  (t) => [ID_CP.slice(), coFromTwist(t), ID_EP.slice(), Z12.slice()],
  (_cp, co) => twistOf(co));
const flipMove = buildMoveTables(2048,
  (f) => [ID_CP.slice(), Z8.slice(), ID_EP.slice(), eoFromFlip(f)],
  (_cp, _co, _ep, eo) => flipOf(eo));
const sliceMove = buildMoveTables(495,
  (s) => [ID_CP.slice(), Z8.slice(), epFromSlice(s), Z12.slice()],
  (_cp, _co, ep) => sliceOf(ep));
const cpermMove = buildMoveTables(40320,
  (c) => [permFromIndex(c, 8), Z8.slice(), ID_EP.slice(), Z12.slice()],
  (cp) => cpermOf(cp));
// The eperm/mperm coordinates are only defined while the middle-slice edges
// stay in the middle slice (phase-2 states): a quarter turn moves them out,
// so their tables cannot be built by composing quarter-turn tables — each of
// the 18 moves is applied directly to the representative instead. (The other
// coordinates are defined for every state, so composition is valid for them.)
function buildMoveTablesDirect(
  size: number,
  build: (v: number) => [number[], number[], number[], number[]],
  read: (cp: number[], co: number[], ep: number[], eo: number[]) => number,
): Uint16Array[] {
  const tabs: Uint16Array[] = [];
  for (let m = 0; m < 18; m++) {
    const t = new Uint16Array(size);
    for (let v = 0; v < size; v++) {
      const st = build(v);
      const ns = applyMoveState(st[0], st[1], st[2], st[3], m);
      t[v] = read(ns[0], ns[1], ns[2], ns[3]);
    }
    tabs.push(t);
  }
  return tabs;
}

const epermMove = buildMoveTablesDirect(40320,
  (e) => [ID_CP.slice(), Z8.slice(), permFromIndex(e, 8).concat([8, 9, 10, 11]), Z12.slice()],
  (_cp, _co, ep) => epermOf(ep));
const mpermMove = buildMoveTablesDirect(24,
  (m) => [ID_CP.slice(), Z8.slice(), [0, 1, 2, 3, 4, 5, 6, 7].concat(permFromIndex(m, 4).map((x) => x + 8)), Z12.slice()],
  (_cp, _co, ep) => mpermOf(ep));

// Phase-2 moves: U, U2, U', D, D2, D', R2, L2, F2, B2.
const P2_MOVES = [0, 1, 2, 9, 10, 11, 4, 13, 7, 16];

// ---------- pruning tables (BFS, built at startup) ----------
// Each table maps a pair of coordinates to the minimum moves needed to bring
// both to their goal values; the search heuristic is the max of the tables
// that cover a state's coordinates. 255 = unvisited (only unreachable pairs).
function buildPrune(sizeA: number, sizeB: number, startA: number, startB: number,
  moveA: Uint16Array[], moveB: Uint16Array[], moves: number[]): Uint8Array {
  const size = sizeA * sizeB;
  const table = new Uint8Array(size).fill(255);
  const queue = new Int32Array(size);
  const start = startA * sizeB + startB;
  table[start] = 0;
  queue[0] = start;
  let head = 0, tail = 1;
  while (head < tail) {
    const s = queue[head++];
    const d = table[s];
    const a = (s / sizeB) | 0;
    const b = s - a * sizeB;
    for (let i = 0; i < moves.length; i++) {
      const m = moves[i];
      const ns = moveA[m][a] * sizeB + moveB[m][b];
      if (table[ns] === 255) { table[ns] = d + 1; queue[tail++] = ns; }
    }
  }
  return table;
}
const ALL_MOVES = [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17];
const twistFlipPrun = buildPrune(2187, 2048, 0, 0, twistMove, flipMove, ALL_MOVES);
const sliceFlipPrun = buildPrune(495, 2048, SLICE_GOAL, 0, sliceMove, flipMove, ALL_MOVES);
const sliceTwistPrun = buildPrune(495, 2187, SLICE_GOAL, 0, sliceMove, twistMove, ALL_MOVES);
const cornSlicePrun = buildPrune(40320, 24, 0, 0, cpermMove, mpermMove, P2_MOVES);
const edgeSlicePrun = buildPrune(40320, 24, 0, 0, epermMove, mpermMove, P2_MOVES);

// ---------- search ----------
// Work budgets are node counts, never the clock: deterministic by design.
interface Budget { nodes: number; limit: number; }

// Enumerate phase-1 solutions of exactly `depth` moves (up to solCap), in a
// fixed move order, skipping same-face repeats. Appends to `sols`.
function phase1DFS(t: number, f: number, s: number, depth: number, path: number[],
  lastFace: number, sols: number[][], solCap: number, budget: Budget): void {
  if (budget.nodes >= budget.limit || sols.length >= solCap) return;
  budget.nodes++;
  const rem = depth - path.length;
  const h = Math.max(twistFlipPrun[t * 2048 + f], sliceFlipPrun[s * 2048 + f], sliceTwistPrun[s * 2187 + t]);
  if (h > rem) return;
  if (rem === 0) {
    if (t === 0 && f === 0 && s === SLICE_GOAL) sols.push(path.slice());
    return;
  }
  for (let m = 0; m < 18; m++) {
    const face = (m / 3) | 0;
    if (face === lastFace) continue;
    path.push(m);
    phase1DFS(twistMove[m][t], flipMove[m][f], sliceMove[m][s], depth, path, face, sols, solCap, budget);
    path.pop();
    if (budget.nodes >= budget.limit || sols.length >= solCap) return;
  }
}

// Optimal phase-2 solve (shortest solution inside G1) for a state, or null
// when the per-solve node cap runs out first. maxDepth bounds the search:
// depths above it cannot improve the caller's best total, so they are not
// tried at all (and a state whose lower bound already exceeds it is skipped
// in a single node).
function phase2Solve(cp: number, ep: number, mp: number, budget: Budget, perSolve: number, maxDepth: number): number[] | null {
  const h0 = Math.max(cornSlicePrun[cp * 24 + mp], edgeSlicePrun[ep * 24 + mp]);
  if (h0 > maxDepth) return null;
  let used = 0;
  const dfs = (c: number, e: number, m: number, depth: number, path: number[], lastFace: number): number[] | null => {
    if (used >= perSolve || budget.nodes >= budget.limit) return null;
    used++; budget.nodes++;
    const rem = depth - path.length;
    const h = Math.max(cornSlicePrun[c * 24 + m], edgeSlicePrun[e * 24 + m]);
    if (h > rem) return null;
    if (rem === 0) return (c === 0 && e === 0 && m === 0) ? path.slice() : null;
    for (let i = 0; i < P2_MOVES.length; i++) {
      const mv = P2_MOVES[i];
      const face = (mv / 3) | 0;
      if (face === lastFace) continue;
      path.push(mv);
      const r = dfs(cpermMove[mv][c], epermMove[mv][e], mpermMove[mv][m], depth, path, face);
      path.pop();
      if (r !== null) return r;
      if (used >= perSolve || budget.nodes >= budget.limit) return null;
    }
    return null;
  };
  for (let depth = h0; depth <= maxDepth; depth++) {
    const r = dfs(cp, ep, mp, depth, [], -1);
    if (r !== null) return r;
    if (used >= perSolve || budget.nodes >= budget.limit) return null;
  }
  return null;
}

// Merge the last move of p1 with the first move of p2 when they share a
// face (quarter+quarter = half, quarter+counter = cancel, etc.).
function mergeMoves(p1: number[], p2: number[]): number[] {
  if (p1.length === 0) return p2.slice();
  if (p2.length === 0) return p1.slice();
  const a = p1[p1.length - 1], b = p2[0];
  if (((a / 3) | 0) !== ((b / 3) | 0)) return p1.concat(p2);
  const total = (a % 3 + 1) + (b % 3 + 1);
  const mod = total % 4;
  const face = (a / 3) | 0;
  const merged = p1.slice(0, -1);
  if (mod === 1) merged.push(face * 3 + 0);
  else if (mod === 2) merged.push(face * 3 + 1);
  else if (mod === 3) merged.push(face * 3 + 2);
  return merged.concat(p2.slice(1));
}

// Solve one cube: enumerate several shortest phase-1 solutions (at the
// minimal depth and one deeper), solve phase 2 optimally for each, keep the
// shortest merged total.
function solveCube(facelets: string, budgetLimit: number): string {
  const st = fromFacelets(facelets);
  if (st === null) return '';
  const [cp, co, ep, eo] = st;
  const twist = twistOf(co), flip = flipOf(eo), slice = sliceOf(ep);
  const cperm0 = cpermOf(cp), eperm0 = epermOf(ep), mperm0 = mpermOf(ep);
  if (twist === 0 && flip === 0 && slice === SLICE_GOAL && cperm0 === 0 && eperm0 === 0 && mperm0 === 0) return '';
  const budget: Budget = { nodes: 0, limit: budgetLimit };
  const h0 = Math.max(twistFlipPrun[twist * 2048 + flip], sliceFlipPrun[slice * 2048 + flip], sliceTwistPrun[slice * 2187 + twist]);
  let d1 = -1;
  for (let d = h0; d <= 13; d++) {
    const sols: number[][] = [];
    phase1DFS(twist, flip, slice, d, [], -1, sols, 1, budget);
    if (sols.length > 0) { d1 = d; break; }
    if (budget.nodes >= budget.limit) break;
  }
  if (d1 < 0) d1 = h0;
  let best: number[] | null = null;
  let bestLen = Infinity;
  // Collect phase-1 solutions across depths d1..d1+4, spread over two-move
  // prefixes, and rank them by a cheap lower bound on the total (phase-1
  // length + phase-2 lower bound). Short phase-2 states are rare, so the
  // expensive phase-2 solves go to the most promising candidates first.
  type Cand = { p1: number[]; lb: number };
  const cands: Cand[] = [];
  const collectDepth = (d: number, perPrefix: number, cap: number): void => {
    for (let m0 = 0; m0 < 18; m0++) {
      for (let m1 = 0; m1 < 18; m1++) {
        if (budget.nodes >= budget.limit || cands.length >= cap) return;
        if (((m1 / 3) | 0) === ((m0 / 3) | 0)) continue;
        const t1 = twistMove[m0][twist], f1 = flipMove[m0][flip], s1 = sliceMove[m0][slice];
        const t2 = twistMove[m1][t1], f2 = flipMove[m1][f1], s2 = sliceMove[m1][s1];
        const sols: number[][] = [];
        phase1DFS(t2, f2, s2, d, [m0, m1], (m1 / 3) | 0, sols, perPrefix, budget);
        for (const p1 of sols) {
          if (cands.length >= cap) break;
          let s2b: [number[], number[], number[], number[]] = [cp, co, ep, eo];
          for (const m of p1) s2b = applyMoveState(s2b[0], s2b[1], s2b[2], s2b[3], m);
          const h2 = Math.max(cornSlicePrun[cpermOf(s2b[0]) * 24 + mpermOf(s2b[2])],
            edgeSlicePrun[epermOf(s2b[2]) * 24 + mpermOf(s2b[2])]);
          cands.push({ p1, lb: p1.length + h2 });
        }
      }
    }
  };
  collectDepth(d1, 12, 12000);
  if (budget.nodes < budget.limit) collectDepth(d1 + 1, 12, 12000);
  if (budget.nodes < budget.limit) collectDepth(d1 + 2, 12, 12000);
  if (budget.nodes < budget.limit) collectDepth(d1 + 3, 12, 12000);
  if (budget.nodes < budget.limit) collectDepth(d1 + 4, 12, 12000);
  if (budget.nodes < budget.limit) collectDepth(d1 + 5, 12, 12000);
  if (budget.nodes < budget.limit) collectDepth(d1 + 6, 12, 12000);
  cands.sort((a, b) => a.lb - b.lb);
  for (const cand of cands) {
    if (budget.nodes >= budget.limit) break;
    // A candidate whose lower bound cannot beat the current best is useless
    // (the junction merge can only shorten the total by one more move);
    // the list is sorted, so all later candidates are worse too.
    if (cand.lb > bestLen) break;
    const maxP2 = best === null ? 18 : bestLen - cand.p1.length;
    let s2: [number[], number[], number[], number[]] = [cp, co, ep, eo];
    for (const m of cand.p1) s2 = applyMoveState(s2[0], s2[1], s2[2], s2[3], m);
    const p2 = phase2Solve(cpermOf(s2[0]), epermOf(s2[2]), mpermOf(s2[2]), budget, 60000, maxP2);
    if (p2 === null) continue;
    const merged = mergeMoves(cand.p1, p2);
    if (merged.length < bestLen) { bestLen = merged.length; best = merged; }
  }
  if (best === null) {
    const sols: number[][] = [];
    phase1DFS(twist, flip, slice, d1, [], -1, sols, 1, budget);
    if (sols.length > 0) {
      let s2: [number[], number[], number[], number[]] = [cp, co, ep, eo];
      for (const m of sols[0]) s2 = applyMoveState(s2[0], s2[1], s2[2], s2[3], m);
      const p2 = phase2Solve(cpermOf(s2[0]), epermOf(s2[2]), mpermOf(s2[2]), budget, 100000, 18);
      if (p2 !== null) best = mergeMoves(sols[0], p2);
    }
  }
  if (best === null) return '';
  return best.map(moveName).join(' ');
}

// ---------- main ----------
const IN = process.env.MAKEFUN_INPUT_DIR ?? '/input';
const OUT = process.env.MAKEFUN_OUTPUT_DIR ?? '/output';
const BUDGET_PER_CUBE = 80000000;
for (const id of readdirSync(IN).sort()) {
  const facelets = readFileSync(join(IN, id, 'cube.txt'), 'utf8').trim();
  const sol = solveCube(facelets, BUDGET_PER_CUBE);
  mkdirSync(join(OUT, id), { recursive: true });
  writeFileSync(join(OUT, id, 'solution.txt'), sol + '\n');
}
