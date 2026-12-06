// rubiks-cube-solver-01: a two-phase (Kociemba-style) 3x3x3 solver, written from scratch.
//
// The program reads every instance under the input directory (each holding cube.txt, a
// 54-letter facelet string in Kociemba's order: faces U, R, F, D, L, B) and writes a
// solution.txt of half-turn-metric moves for each one under the output directory.
//
// Method: cubies are modelled in 3D coordinates. The six clockwise face turns are plain
// rotations of one layer, and every move table the search uses is generated from those
// rotations at start-up, so the file ships no lookup data at all. The search itself is
// the classic two-phase decomposition: phase 1 orients all cubies and brings the four
// slice edges home (coordinates: corner twist, edge flip, slice position), phase 2 then
// permutes corners, U/D edges and slice edges inside the oriented subgroup. Both phases
// run as IDA* over coordinate move tables with pair pruning tables built by BFS. The
// whole solve runs on three axes (the cube itself and its two diagonal rotations),
// each later axis only pursuing totals that beat the best so far; within an axis,
// phase-1 solutions are enumerated under a fixed node budget and the shortest total
// wins, so the answer is a pure function of the cube: no clock, no randomness,
// byte-identical between runs.
import { mkdirSync, readdirSync, readFileSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';

// ---------------------------------------------------------------------------
// Geometry: positions and directions as (x, y, z) with x = R/L, y = U/D, z = F/B.
// Directions are coded 0..5: +x, -x, +y, -y, +z, -z.
// Corners in Kociemba's order: URF, UFL, ULB, UBR, DFR, DLF, DBL, DRB.
// Edges in Kociemba's order: UR, UF, UL, UB, DR, DF, DL, DB, FR, FL, BL, BR.
// ---------------------------------------------------------------------------
const CORNER_POS = [
  [1, 1, 1], [-1, 1, 1], [-1, 1, -1], [1, 1, -1],
  [1, -1, 1], [-1, -1, 1], [-1, -1, -1], [1, -1, -1],
];
const EDGE_POS = [
  [1, 1, 0], [0, 1, 1], [-1, 1, 0], [0, 1, -1],
  [1, -1, 0], [0, -1, 1], [-1, -1, 0], [0, -1, -1],
  [1, 0, 1], [-1, 0, 1], [-1, 0, -1], [1, 0, -1],
];
// The face directions of each position, reference direction first (the U/D face for
// corners and U/D edges, the F/B face for the four slice edges), then the other two
// (corners) in the order the facelets are read on the net.
const CORNER_DIRS = [
  [2, 0, 4], [2, 4, 1], [2, 1, 5], [2, 5, 0],
  [3, 4, 0], [3, 1, 4], [3, 5, 1], [3, 0, 5],
];
const EDGE_DIRS = [
  [2, 0], [2, 4], [2, 1], [2, 5],
  [3, 0], [3, 4], [3, 1], [3, 5],
  [4, 0], [4, 1], [5, 1], [5, 0],
];
const DIR_VEC = [[1, 0, 0], [-1, 0, 0], [0, 1, 0], [0, -1, 0], [0, 0, 1], [0, 0, -1]];
const VEC_DIR = new Map(DIR_VEC.map((v, i) => [v.join(','), i]));

// Clockwise quarter turns, faces in the order U, R, F, D, L, B: each is a rotation of
// the layer it names, clockwise as seen looking at that face from outside.
const FACE_AXIS = [1, 0, 2, 1, 0, 2]; // which coordinate the layer fixes: y, x, z, y, x, z
const FACE_LAYER = [1, 1, 1, -1, -1, -1]; // the layer's value on that axis
function rotateVec(face, x, y, z) {
  switch (face) {
    case 0: return [-z, y, x]; // U
    case 1: return [x, z, -y]; // R
    case 2: return [y, -x, z]; // F
    case 3: return [z, y, -x]; // D
    case 4: return [x, -z, y]; // L
    default: return [-y, x, z]; // B
  }
}
function inLayer(face, p) {
  return p[FACE_AXIS[face]] === FACE_LAYER[face];
}

// ---------------------------------------------------------------------------
// Cubie moves, derived from the rotations. A move table M acts on a cubie cube S by
//   S'.cp[i] = S.cp[M.cp[i]],  S'.co[i] = (S.co[M.cp[i]] + M.co[i]) mod 3,
//   S'.ep[i] = S.ep[M.ep[i]],  S'.eo[i] = (S.eo[M.ep[i]] + M.eo[i]) mod 2,
// which is exactly the move applied to the solved cube; M is built by rotating a
// labelled cube geometrically and reading off where each cubie lands and how its
// reference direction ends up pointing.
// ---------------------------------------------------------------------------
function quarterTurn(face) {
  const cp = new Array(8), co = new Array(8), ep = new Array(12), eo = new Array(12);
  for (let i = 0; i < 8; i++) {
    const p = CORNER_POS[i];
    if (!inLayer(face, p)) { cp[i] = i; co[i] = 0; continue; }
    const np = rotateVec(face, p[0], p[1], p[2]);
    const j = CORNER_POS.findIndex((q) => q[0] === np[0] && q[1] === np[1] && q[2] === np[2]);
    const dv = DIR_VEC[CORNER_DIRS[i][0]];
    const nd = VEC_DIR.get(rotateVec(face, dv[0], dv[1], dv[2]).join(','));
    cp[j] = i;
    co[j] = CORNER_DIRS[j].indexOf(nd);
  }
  for (let i = 0; i < 12; i++) {
    const p = EDGE_POS[i];
    if (!inLayer(face, p)) { ep[i] = i; eo[i] = 0; continue; }
    const np = rotateVec(face, p[0], p[1], p[2]);
    const j = EDGE_POS.findIndex((q) => q[0] === np[0] && q[1] === np[1] && q[2] === np[2]);
    const dv = DIR_VEC[EDGE_DIRS[i][0]];
    const nd = VEC_DIR.get(rotateVec(face, dv[0], dv[1], dv[2]).join(','));
    ep[j] = i;
    eo[j] = EDGE_DIRS[j].indexOf(nd);
  }
  return { cp, co, ep, eo };
}
function composeMoves(a, b) { // the move "a, then b"
  const cp = new Array(8), co = new Array(8), ep = new Array(12), eo = new Array(12);
  for (let i = 0; i < 8; i++) { cp[i] = a.cp[b.cp[i]]; co[i] = (a.co[b.cp[i]] + b.co[i]) % 3; }
  for (let i = 0; i < 12; i++) { ep[i] = a.ep[b.ep[i]]; eo[i] = (a.eo[b.ep[i]] + b.eo[i]) % 2; }
  return { cp, co, ep, eo };
}
// MOVES[m] for m = face * 3 + (amount - 1); amount 1, 2, 3 = quarter, half, counter.
const MOVES = [];
for (let f = 0; f < 6; f++) {
  const q = quarterTurn(f);
  const h = composeMoves(q, q);
  MOVES.push(q, h, composeMoves(h, q));
}
function applyMoveInto(s, m, out) {
  const M = MOVES[m];
  for (let i = 0; i < 8; i++) { out.cp[i] = s.cp[M.cp[i]]; out.co[i] = (s.co[M.cp[i]] + M.co[i]) % 3; }
  for (let i = 0; i < 12; i++) { out.ep[i] = s.ep[M.ep[i]]; out.eo[i] = (s.eo[M.ep[i]] + M.eo[i]) % 2; }
  return out;
}
function applyMove(s, m) {
  return applyMoveInto(s, m, {
    cp: new Array(8), co: new Array(8), ep: new Array(12), eo: new Array(12),
  });
}

// ---------------------------------------------------------------------------
// Parsing the facelet string. Facelet indices follow the net: faces U, R, F, D, L, B,
// nine facelets each, row by row as seen from outside. A cubie is identified by the set
// of colours (face letters) on it; its orientation is where its reference colour (the
// U/D colour if it has one, else the F/B colour) sits among the position's facelets.
// ---------------------------------------------------------------------------
const CORNER_FACELETS = [
  [8, 9, 20], [6, 18, 38], [0, 36, 47], [2, 45, 11],
  [29, 26, 15], [27, 44, 24], [33, 53, 42], [35, 17, 51],
];
const EDGE_FACELETS = [
  [5, 10], [7, 19], [3, 37], [1, 46],
  [32, 16], [28, 25], [30, 43], [34, 52],
  [23, 12], [21, 41], [50, 39], [48, 14],
];
const FACE_OF_DIR = ['R', 'L', 'U', 'D', 'F', 'B']; // direction code -> face letter
const CORNER_COLORS = CORNER_POS.map((_, i) => CORNER_DIRS[i].map((d) => FACE_OF_DIR[d]));
const EDGE_COLORS = EDGE_POS.map((_, i) => EDGE_DIRS[i].map((d) => FACE_OF_DIR[d]));
function refColor(colors) {
  for (const c of colors) if (c === 'U' || c === 'D') return c;
  return colors.includes('F') ? 'F' : 'B';
}
const CORNER_ID = new Map(CORNER_COLORS.map((cs, i) => [[...cs].sort().join(''), i]));
const EDGE_ID = new Map(EDGE_COLORS.map((cs, i) => [[...cs].sort().join(''), i]));
function parseCube(text) {
  const s = text.trim();
  const cp = new Array(8), co = new Array(8), ep = new Array(12), eo = new Array(12);
  for (let i = 0; i < 8; i++) {
    const letters = CORNER_FACELETS[i].map((k) => s[k]);
    const id = CORNER_ID.get([...letters].sort().join(''));
    cp[i] = id;
    co[i] = letters.indexOf(refColor(CORNER_COLORS[id]));
  }
  for (let i = 0; i < 12; i++) {
    const letters = EDGE_FACELETS[i].map((k) => s[k]);
    const id = EDGE_ID.get([...letters].sort().join(''));
    ep[i] = id;
    eo[i] = letters.indexOf(refColor(EDGE_COLORS[id]));
  }
  return { cp, co, ep, eo };
}

// ---------------------------------------------------------------------------
// Coordinates. Phase 1: corner twist (3^7), edge flip (2^11) and the slice position
// (which four edge positions hold the slice edges FR, FL, BL, BR: C(12, 4) = 495).
// Phase 2: corner permutation (8!), the permutation of the eight U/D edges (8!) and
// the slice permutation (4!). Every coordinate's move table is generated by applying
// the 18 moves to a representative cube of that coordinate and reading the result.
// ---------------------------------------------------------------------------
const FACT = [1, 1, 2, 6, 24, 120, 720, 5040, 40320];
function binom(n, k) {
  if (k < 0 || k > n) return 0;
  let r = 1;
  for (let i = 0; i < k; i++) r = (r * (n - i)) / (i + 1);
  return r;
}
const POW3 = [729, 243, 81, 27, 9, 3, 1];
function twistCoord(s) {
  let t = 0;
  for (let i = 0; i < 7; i++) t += s.co[i] * POW3[i];
  return t;
}
function flipCoord(s) {
  let f = 0;
  for (let i = 0; i < 11; i++) f = (f << 1) | s.eo[i];
  return f;
}
function sliceCoord(s) {
  // rank of the set of positions holding slice cubies (ids 8..11), a<b<c<d ascending
  const pos = [];
  for (let i = 0; i < 12; i++) if (s.ep[i] >= 8) pos.push(i);
  return binom(pos[0], 1) + binom(pos[1], 2) + binom(pos[2], 3) + binom(pos[3], 4);
}
function permCoord(p) { // Lehmer code of a permutation of 0..n-1
  let code = 0;
  for (let i = 0; i < p.length; i++) {
    let smaller = 0;
    for (let j = i + 1; j < p.length; j++) if (p[j] < p[i]) smaller++;
    code += smaller * FACT[p.length - 1 - i];
  }
  return code;
}
function unrankPerm(code, n) {
  const rest = Array.from({ length: n }, (_, i) => i);
  const p = new Array(n);
  for (let i = 0; i < n; i++) {
    const f = FACT[n - 1 - i];
    const k = Math.floor(code / f);
    code -= k * f;
    p[i] = rest.splice(k, 1)[0];
  }
  return p;
}
const SOLVED = {
  cp: [0, 1, 2, 3, 4, 5, 6, 7], co: [0, 0, 0, 0, 0, 0, 0, 0],
  ep: [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0],
};
const GOAL_SLICE = sliceCoord(SOLVED);

function repForTwist(t) {
  const s = { cp: SOLVED.cp.slice(), co: new Array(8).fill(0), ep: SOLVED.ep.slice(), eo: SOLVED.eo.slice() };
  let sum = 0;
  for (let i = 0; i < 7; i++) { s.co[i] = Math.floor(t / POW3[i]) % 3; sum += s.co[i]; }
  s.co[7] = (3 - (sum % 3)) % 3;
  return s;
}
function repForFlip(f) {
  const s = { cp: SOLVED.cp.slice(), co: SOLVED.co.slice(), ep: SOLVED.ep.slice(), eo: new Array(12).fill(0) };
  let sum = 0;
  for (let i = 0; i < 11; i++) { s.eo[i] = (f >> (10 - i)) & 1; sum += s.eo[i]; }
  s.eo[11] = sum % 2;
  return s;
}
function repForSlice(c) {
  // invert the ranking: choose positions a<b<c<d with the same rank
  const pos = [];
  let rest = c;
  for (let k = 4; k >= 1; k--) {
    let n = k - 1;
    while (binom(n + 1, k) <= rest) n++;
    pos.push(n);
    rest -= binom(n, k);
  }
  pos.reverse();
  const s = { cp: SOLVED.cp.slice(), co: SOLVED.co.slice(), ep: new Array(12), eo: SOLVED.eo.slice() };
  let sliceId = 8, udId = 0;
  for (let i = 0; i < 12; i++) s.ep[i] = pos.includes(i) ? sliceId++ : udId++;
  return s;
}
function buildCoordTables() {
  const twistMove = new Uint16Array(2187 * 18);
  const flipMove = new Uint16Array(2048 * 18);
  const sliceMove = new Uint16Array(495 * 18);
  const cpermMove = new Uint16Array(40320 * 18);
  const epermMove = new Uint16Array(40320 * 18);
  const slicePermMove = new Uint8Array(24 * 18);
  const scratch = { cp: new Array(8), co: new Array(8), ep: new Array(12), eo: new Array(12) };
  for (let t = 0; t < 2187; t++) {
    const rep = repForTwist(t);
    for (let m = 0; m < 18; m++) twistMove[t * 18 + m] = twistCoord(applyMoveInto(rep, m, scratch));
  }
  for (let f = 0; f < 2048; f++) {
    const rep = repForFlip(f);
    for (let m = 0; m < 18; m++) flipMove[f * 18 + m] = flipCoord(applyMoveInto(rep, m, scratch));
  }
  for (let c = 0; c < 495; c++) {
    const rep = repForSlice(c);
    for (let m = 0; m < 18; m++) sliceMove[c * 18 + m] = sliceCoord(applyMoveInto(rep, m, scratch));
  }
  for (let c = 0; c < 40320; c++) {
    const rep = { cp: unrankPerm(c, 8), co: SOLVED.co.slice(), ep: SOLVED.ep.slice(), eo: SOLVED.eo.slice() };
    for (let m = 0; m < 18; m++) cpermMove[c * 18 + m] = permCoord(applyMoveInto(rep, m, scratch).cp);
  }
  for (let c = 0; c < 40320; c++) {
    const p = unrankPerm(c, 8);
    const repE = { cp: SOLVED.cp.slice(), co: SOLVED.co.slice(), ep: [...p, 8, 9, 10, 11], eo: SOLVED.eo.slice() };
    const repS = { cp: SOLVED.cp.slice(), co: SOLVED.co.slice(), ep: [0, 1, 2, 3, 4, 5, 6, 7, ...unrankPerm(c % 24, 4).map((x) => x + 8)], eo: SOLVED.eo.slice() };
    for (let m = 0; m < 18; m++) {
      const after = applyMoveInto(repE, m, scratch);
      epermMove[c * 18 + m] = after.ep.slice(0, 8).every((x) => x < 8) ? permCoord(after.ep.slice(0, 8)) : 0;
      if (c < 24) {
        const afterS = applyMoveInto(repS, m, scratch);
        slicePermMove[c * 18 + m] = afterS.ep.slice(8).every((x) => x >= 8)
          ? permCoord(afterS.ep.slice(8).map((x) => x - 8)) : 0;
      }
    }
  }
  return { twistMove, flipMove, sliceMove, cpermMove, epermMove, slicePermMove };
}

// ---------------------------------------------------------------------------
// Pruning tables: BFS distances over coordinate pairs, from the solved pair.
// Phase 1 pairs (twist, slice), (flip, slice) and (twist, flip) over all 18 moves;
// phase 2 pairs (corner perm, slice perm) and (edge perm, slice perm) over the 10
// moves of the oriented subgroup (U and D turns of any amount, half turns of the
// other four faces).
// ---------------------------------------------------------------------------
const PHASE2_MOVES = [0, 1, 2, 9, 10, 11, 4, 7, 13, 16];
function bfsPairs(moveA, sizeA, moveB, sizeB, moves, startA, startB) {
  const dist = new Uint8Array(sizeA * sizeB).fill(255);
  const queue = new Int32Array(sizeA * sizeB);
  let head = 0, tail = 0;
  const start = startA * sizeB + startB;
  dist[start] = 0;
  queue[tail++] = start;
  while (head < tail) {
    const cur = queue[head++];
    const a = Math.floor(cur / sizeB), b = cur % sizeB;
    const d = dist[cur] + 1;
    for (const m of moves) {
      const nxt = moveA[a * 18 + m] * sizeB + moveB[b * 18 + m];
      if (dist[nxt] === 255) { dist[nxt] = d; queue[tail++] = nxt; }
    }
  }
  return dist;
}
const ALL_MOVES = Array.from({ length: 18 }, (_, i) => i);
let T = null; // tables, built once
function buildTables() {
  const ct = buildCoordTables();
  const pruneTwistSlice = bfsPairs(ct.twistMove, 2187, ct.sliceMove, 495, ALL_MOVES, 0, GOAL_SLICE);
  const pruneFlipSlice = bfsPairs(ct.flipMove, 2048, ct.sliceMove, 495, ALL_MOVES, 0, GOAL_SLICE);
  const pruneTwistFlip = bfsPairs(ct.twistMove, 2187, ct.flipMove, 2048, ALL_MOVES, 0, 0);
  const pruneCornerSlice = bfsPairs(ct.cpermMove, 40320, ct.slicePermMove, 24, PHASE2_MOVES, 0, 0);
  const pruneEdgeSlice = bfsPairs(ct.epermMove, 40320, ct.slicePermMove, 24, PHASE2_MOVES, 0, 0);
  T = { ...ct, pruneTwistSlice, pruneFlipSlice, pruneTwistFlip, pruneCornerSlice, pruneEdgeSlice };
}

// ---------------------------------------------------------------------------
// Search. Both phases are IDA* over the coordinate move tables, pruned by the pair
// tables and by the usual turn-order rules (never the same face twice in a row; of two
// opposite faces, only one order is explored). Phase 1 solutions are enumerated depth
// by depth; each one is completed by an optimal phase 2, and the shortest total seen
// under the node budget wins. The budget counts nodes, never time, so the result is
// the same on every run.
// ---------------------------------------------------------------------------
const AXIS_BUDGETS = [7000000, 5000000, 5000000]; // search nodes per axis and cube, shared by both phases
function dfs1(twist, flip, slice, depth, prevFace, path, budget, onSolution) {
  if (budget.n <= 0) return false;
  budget.n--;
  if (depth === 0) {
    if (twist === 0 && flip === 0 && slice === GOAL_SLICE) return onSolution(path);
    return true;
  }
  const h = Math.max(
    T.pruneTwistSlice[twist * 495 + slice],
    T.pruneFlipSlice[flip * 495 + slice],
    T.pruneTwistFlip[twist * 2048 + flip],
  );
  if (h > depth) return true;
  for (let m = 0; m < 18; m++) {
    const f = Math.floor(m / 3);
    if (f === prevFace) continue;
    if (prevFace >= 0 && f % 3 === prevFace % 3 && f < prevFace) continue;
    path.push(m);
    const keepGoing = dfs1(
      T.twistMove[twist * 18 + m], T.flipMove[flip * 18 + m], T.sliceMove[slice * 18 + m],
      depth - 1, f, path, budget, onSolution,
    );
    path.pop();
    if (!keepGoing) return false;
  }
  return true;
}
function dfs2(cperm, eperm, slicePerm, depth, prevFace, path, budget) {
  if (budget.n <= 0) return false;
  budget.n--;
  if (depth === 0) return cperm === 0 && eperm === 0 && slicePerm === 0;
  const h = Math.max(
    T.pruneCornerSlice[cperm * 24 + slicePerm],
    T.pruneEdgeSlice[eperm * 24 + slicePerm],
  );
  if (h > depth) return false;
  for (const m of PHASE2_MOVES) {
    const f = Math.floor(m / 3);
    if (f === prevFace) continue;
    if (prevFace >= 0 && f % 3 === prevFace % 3 && f < prevFace) continue;
    path.push(m);
    if (dfs2(
      T.cpermMove[cperm * 18 + m], T.epermMove[eperm * 18 + m], T.slicePermMove[slicePerm * 18 + m],
      depth - 1, f, path, budget,
    )) return true;
    path.pop();
    if (budget.n <= 0) return false;
  }
  return false;
}
function phase2Solve(cd, maxDepth, budget) {
  const lb = Math.max(
    T.pruneCornerSlice[cd.cp * 24 + cd.sp],
    T.pruneEdgeSlice[cd.ep * 24 + cd.sp],
  );
  for (let d = lb; d <= maxDepth; d++) {
    const path = [];
    if (dfs2(cd.cp, cd.ep, cd.sp, d, -1, path, budget)) return path;
    if (budget.n <= 0) return null;
  }
  return null;
}
function mergeMoves(moves) { // fold neighbours on the same face into one turn
  const out = [];
  for (const m of moves) {
    const f = Math.floor(m / 3), a = (m % 3) + 1;
    const last = out[out.length - 1];
    if (last && Math.floor(last / 3) === f) {
      const total = ((last % 3) + 1 + a) % 4;
      out.pop();
      if (total !== 0) out.push(f * 3 + total - 1);
    } else out.push(m);
  }
  return out;
}
// One two-phase solve of a cubie cube. limitLen is the length to beat (the best
// solution found on another axis, or Infinity): the search only pursues totals
// strictly below it, which makes later axes far cheaper than the first.
function solveCube(s, nodeBudget, limitLen) {
  const budget = { n: nodeBudget };
  const tw = twistCoord(s), fl = flipCoord(s), sl = sliceCoord(s);
  const lb1 = Math.max(
    T.pruneTwistSlice[tw * 495 + sl],
    T.pruneFlipSlice[fl * 495 + sl],
    T.pruneTwistFlip[tw * 2048 + fl],
  );
  let best = null;
  for (let d1 = lb1; d1 <= 12 && budget.n > 0; d1++) {
    const ceiling = best ? best.length : limitLen;
    if (d1 > ceiling) break;
    const path1 = [];
    dfs1(tw, fl, sl, d1, -1, path1, budget, (p1) => {
      let c = s;
      for (const m of p1) c = applyMove(c, m);
      const cd = {
        cp: permCoord(c.cp),
        ep: permCoord(c.ep.slice(0, 8)),
        sp: permCoord(c.ep.slice(8).map((x) => x - 8)),
      };
      const lb2 = Math.max(
        T.pruneCornerSlice[cd.cp * 24 + cd.sp],
        T.pruneEdgeSlice[cd.ep * 24 + cd.sp],
      );
      const effBest = best ? best.length : limitLen;
      if (d1 + lb2 - 1 >= effBest) return budget.n > 0;
      const p2 = phase2Solve(cd, effBest - d1 - 1, budget);
      if (p2) {
        const merged = mergeMoves([...p1, ...p2]);
        if (!best || merged.length < best.length) best = merged;
      }
      return budget.n > 0;
    });
  }
  return best;
}

// ---------------------------------------------------------------------------
// The same solve on three axes. The two-phase split favours whichever axis is
// treated as up/down, so each cube is also solved under the two 120-degree diagonal
// rotations, which cycle the axes. The rotation is applied to the facelet string
// itself: every sticker moves to the facelet its position and direction rotate to,
// and every colour is renamed by the same rotation, so the solved string stays the
// solved string and the relabelled cube is the same puzzle in a new frame. A turn
// of the relabelled cube about a face is the turn of the original cube about the
// face that rotated into it, by the same amount, so a solution maps back through a
// fixed renaming of the six faces.
// ---------------------------------------------------------------------------
const FACE_NORMAL = [[0, 1, 0], [1, 0, 0], [0, 0, 1], [0, -1, 0], [-1, 0, 0], [0, 0, -1]];
const DIR_OF_FACE = [2, 0, 4, 3, 1, 5]; // face U, R, F, D, L, B -> its direction code
const ROTS = [
  (x, y, z) => [x, y, z],
  (x, y, z) => [y, z, x],
  (x, y, z) => [z, x, y],
];
const ROT_INVS = [ROTS[0], ROTS[2], ROTS[1]];
// Each facelet: the cubie position it belongs to and the direction it faces.
const FACELET_INFO = new Array(54);
for (let i = 0; i < 8; i++) CORNER_FACELETS[i].forEach((fl, k) => { FACELET_INFO[fl] = ['c' + i, CORNER_DIRS[i][k]]; });
for (let i = 0; i < 12; i++) EDGE_FACELETS[i].forEach((fl, k) => { FACELET_INFO[fl] = ['e' + i, EDGE_DIRS[i][k]]; });
for (let f = 0; f < 6; f++) FACELET_INFO[9 * f + 4] = ['x' + f, DIR_OF_FACE[f]];
const POS_OF_KEY = {};
CORNER_POS.forEach((p, i) => { POS_OF_KEY['c' + i] = p; });
EDGE_POS.forEach((p, i) => { POS_OF_KEY['e' + i] = p; });
FACE_NORMAL.forEach((p, f) => { POS_OF_KEY['x' + f] = p; });
const KEY_OF_POS = new Map(Object.entries(POS_OF_KEY).map(([k, v]) => [v.join(','), k]));
const FACELET_OF = {};
for (let fl = 0; fl < 54; fl++) FACELET_OF[FACELET_INFO[fl][0] + ':' + FACELET_INFO[fl][1]] = fl;
function relabelString(str, r) {
  const rot = ROTS[r], inv = ROT_INVS[r];
  const out = new Array(54);
  for (let j = 0; j < 54; j++) {
    const key = FACELET_INFO[j][0], dir = FACELET_INFO[j][1];
    const pos = POS_OF_KEY[key];
    const srcPos = inv(pos[0], pos[1], pos[2]);
    const sv = inv(DIR_VEC[dir][0], DIR_VEC[dir][1], DIR_VEC[dir][2]);
    const srcDir = DIR_VEC.findIndex((v) => v[0] === sv[0] && v[1] === sv[1] && v[2] === sv[2]);
    const srcFl = FACELET_OF[KEY_OF_POS.get(srcPos.join(',')) + ':' + srcDir];
    const c = str[srcFl];
    const cv = DIR_VEC[DIR_OF_FACE['URFDLB'.indexOf(c)]];
    const nv = rot(cv[0], cv[1], cv[2]);
    const nDir = DIR_VEC.findIndex((v) => v[0] === nv[0] && v[1] === nv[1] && v[2] === nv[2]);
    out[j] = 'URFDLB'[DIR_OF_FACE.indexOf(nDir)];
  }
  return out.join('');
}
function faceMapFor(rotInv) { // relabelled face -> original face
  const map = new Array(6);
  for (let f = 0; f < 6; f++) {
    const n = rotInv(FACE_NORMAL[f][0], FACE_NORMAL[f][1], FACE_NORMAL[f][2]);
    map[f] = FACE_NORMAL.findIndex((q) => q[0] === n[0] && q[1] === n[1] && q[2] === n[2]);
  }
  return map;
}
function solveCube3Axes(text) {
  let best = null;
  for (let r = 0; r < 3; r++) {
    const cube = parseCube(r === 0 ? text : relabelString(text.trim(), r));
    const sol = solveCube(cube, AXIS_BUDGETS[r], best ? best.length : Infinity);
    if (!sol) continue;
    const map = faceMapFor(ROT_INVS[r]);
    const mapped = sol.map((m) => map[Math.floor(m / 3)] * 3 + (m % 3));
    const merged = mergeMoves(mapped);
    if (!best || merged.length < best.length) best = merged;
  }
  return best;
}

// ---------------------------------------------------------------------------
// Entry point: solve every instance in the input directory.
// ---------------------------------------------------------------------------
const FACE_LETTERS = 'URFDLB';
function moveName(m) {
  const f = FACE_LETTERS[Math.floor(m / 3)];
  const a = m % 3;
  return a === 0 ? f : a === 1 ? f + '2' : f + "'";
}
buildTables();
const INPUT_DIR = process.env.MAKEFUN_INPUT_DIR ?? '/input';
const OUTPUT_DIR = process.env.MAKEFUN_OUTPUT_DIR ?? '/output';
for (const id of readdirSync(INPUT_DIR).sort()) {
  const text = readFileSync(join(INPUT_DIR, id, 'cube.txt'), 'utf8');
  // The budgeted search always finds a solution in practice; should an axis set
  // ever come back empty, retry the plain axis with a deep budget rather than
  // leave the instance unanswered.
  const solution = solveCube3Axes(text) ?? solveCube(parseCube(text), 60000000, Infinity);
  mkdirSync(join(OUTPUT_DIR, id), { recursive: true });
  writeFileSync(join(OUTPUT_DIR, id, 'solution.txt'), solution.map(moveName).join(' ') + '\n');
}
