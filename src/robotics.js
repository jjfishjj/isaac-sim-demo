/* ============================================================
 *  robotics.js
 *  2-link 平面機械手臂運動學 + 場景渲染器
 *  對應工作坊主題：數位雙生場景 / 感知與自主行動
 * ============================================================ */

/* --- 幾何工具 --- */
function lerp(a, b, t) { return a + (b - a) * t; }
function clamp(v, lo, hi) { return Math.max(lo, Math.min(hi, v)); }
function dist(ax, ay, bx, by) { return Math.hypot(bx - ax, by - ay); }

/* 手臂連桿長度（畫布像素） */
const L1 = 120;
const L2 = 110;

/* 2-link 反向運動學（解析解，選 elbow-up） */
function solveIK(baseX, baseY, tx, ty) {
  let dx = tx - baseX, dy = ty - baseY;
  let d = Math.hypot(dx, dy);
  d = clamp(d, 1e-3, L1 + L2 - 1);           // 避免超出可達範圍
  const a2 = Math.acos(clamp((d * d - L1 * L1 - L2 * L2) / (2 * L1 * L2), -1, 1));
  const a1 = Math.atan2(dy, dx) - Math.atan2(L2 * Math.sin(a2), L1 + L2 * Math.cos(a2));
  return { a1, a2 };
}

/* 正向運動學：回傳肘關節與末端點 */
function forwardK(baseX, baseY, a1, a2) {
  const ex = baseX + L1 * Math.cos(a1);
  const ey = baseY + L1 * Math.sin(a1);
  const hx = ex + L2 * Math.cos(a1 + a2);
  const hy = ey + L2 * Math.sin(a1 + a2);
  return { elbow: { x: ex, y: ey }, hand: { x: hx, y: hy } };
}

/* ============================================================
 *  RobotArm：持有目標，平滑趨近，回報末端位置
 * ============================================================ */
class RobotArm {
  constructor(baseX, baseY) {
    this.baseX = baseX; this.baseY = baseY;
    this.a1 = -Math.PI / 2; this.a2 = 0.2;   // 目前角度
    this.ta1 = this.a1; this.ta2 = this.a2;  // 目標角度
    this.gripper = 0;                        // 0 開 → 1 閉合
    this.tgripper = 0;
  }
  setTarget(x, y) {
    const { a1, a2 } = solveIK(this.baseX, this.baseY, x, y);
    this.ta1 = a1; this.ta2 = a2;
  }
  setGripper(v) { this.tgripper = v; }

  update(k) {
    // k：本幀趨近係數（越大越快）
    this.a1 = lerp(this.a1, this.ta1, k);
    this.a2 = lerp(this.a2, this.ta2, k);
    this.gripper = lerp(this.gripper, this.tgripper, clamp(k * 1.6, 0, 1));
  }
  hand() { return forwardK(this.baseX, this.baseY, this.a1, this.a2).hand; }
  atTarget(tol = 0.02) {
    return Math.abs(this.a1 - this.ta1) < tol && Math.abs(this.a2 - this.ta2) < tol;
  }
}

/* ============================================================
 *  Renderer：把一個場景畫到指定 canvas
 *  cfg = { lighting, jitter, colorShift, tint }  → Domain Randomization
 * ============================================================ */
class SceneRenderer {
  constructor(canvas) {
    this.c = canvas;
    this.ctx = canvas.getContext('2d');
    this.W = canvas.width; this.H = canvas.height;
  }

  clear(cfg) {
    const g = this.ctx;
    // 背景 + 光照隨機化
    const light = 0.75 + cfg.lighting * 0.5;
    const grad = g.createLinearGradient(0, 0, 0, this.H);
    grad.addColorStop(0, `rgba(${20 * light | 0},${28 * light | 0},${40 * light | 0},1)`);
    grad.addColorStop(1, `rgba(${8 * light | 0},${14 * light | 0},${22 * light | 0},1)`);
    g.fillStyle = grad;
    g.fillRect(0, 0, this.W, this.H);
    this.drawGrid(cfg);
  }

  drawGrid(cfg) {
    const g = this.ctx;
    g.strokeStyle = 'rgba(118,185,0,0.08)';
    g.lineWidth = 1;
    for (let x = 0; x <= this.W; x += 40) { g.beginPath(); g.moveTo(x, 0); g.lineTo(x, this.H); g.stroke(); }
    for (let y = 0; y <= this.H; y += 40) { g.beginPath(); g.moveTo(0, y); g.lineTo(this.W, y); g.stroke(); }
  }

  drawTable(y) {
    const g = this.ctx;
    g.fillStyle = '#0d1420';
    g.fillRect(0, y, this.W, this.H - y);
    g.strokeStyle = 'rgba(118,185,0,0.35)';
    g.lineWidth = 2;
    g.beginPath(); g.moveTo(0, y); g.lineTo(this.W, y); g.stroke();
  }

  drawBin(x, y, cfg) {
    const g = this.ctx;
    g.strokeStyle = '#f0883e';
    g.lineWidth = 3;
    g.beginPath();
    g.moveTo(x - 34, y - 30); g.lineTo(x - 30, y);
    g.lineTo(x + 30, y); g.lineTo(x + 34, y - 30);
    g.stroke();
    g.fillStyle = 'rgba(240,136,62,0.10)';
    g.fillRect(x - 32, y - 30, 64, 30);
    g.fillStyle = '#f0883e'; g.font = '10px monospace';
    g.fillText('TARGET BIN', x - 28, y + 14);
  }

  drawBox(x, y, held, cfg) {
    const g = this.ctx;
    const s = 20;
    // 感測抖動（僅視覺化 real 端的 domain randomization）
    g.save();
    g.translate(x, y);
    g.fillStyle = held ? '#76b900' : '#58a6ff';
    g.shadowColor = held ? '#76b900' : '#58a6ff';
    g.shadowBlur = 12;
    g.fillRect(-s / 2, -s, s, s);
    g.restore();
  }

  drawArm(arm, cfg) {
    const g = this.ctx;
    const { elbow, hand } = forwardK(arm.baseX, arm.baseY, arm.a1, arm.a2);

    // 底座
    g.fillStyle = '#2a3a4d';
    g.fillRect(arm.baseX - 22, arm.baseY, 44, 26);
    g.beginPath(); g.arc(arm.baseX, arm.baseY, 14, 0, Math.PI * 2);
    g.fillStyle = '#34506e'; g.fill();

    // 連桿
    g.lineCap = 'round';
    g.strokeStyle = '#5a7fa5'; g.lineWidth = 14;
    g.beginPath(); g.moveTo(arm.baseX, arm.baseY); g.lineTo(elbow.x, elbow.y); g.stroke();
    g.strokeStyle = '#7fa8d0'; g.lineWidth = 11;
    g.beginPath(); g.moveTo(elbow.x, elbow.y); g.lineTo(hand.x, hand.y); g.stroke();

    // 關節
    for (const p of [{ x: arm.baseX, y: arm.baseY }, elbow]) {
      g.beginPath(); g.arc(p.x, p.y, 7, 0, Math.PI * 2);
      g.fillStyle = '#76b900'; g.fill();
    }

    // 夾爪
    const open = lerp(11, 3, arm.gripper);
    const ang = arm.a1 + arm.a2;
    const nx = Math.cos(ang + Math.PI / 2), ny = Math.sin(ang + Math.PI / 2);
    g.strokeStyle = '#e6edf3'; g.lineWidth = 4;
    for (const s of [1, -1]) {
      g.beginPath();
      g.moveTo(hand.x + nx * open * s, hand.y + ny * open * s);
      g.lineTo(hand.x + nx * open * s + Math.cos(ang) * 14,
               hand.y + ny * open * s + Math.sin(ang) * 14);
      g.stroke();
    }
    return hand;
  }

  overlayNoise(cfg) {
    // real 端：疊加感測雜訊顆粒，強化「虛實差異」的視覺說服力
    if (cfg.jitter <= 0) return;
    const g = this.ctx;
    const n = cfg.jitter * 60 | 0;
    g.fillStyle = 'rgba(240,136,62,0.25)';
    for (let i = 0; i < n; i++) {
      g.fillRect(Math.random() * this.W, Math.random() * this.H, 2, 2);
    }
  }
}

window.Robotics = { RobotArm, SceneRenderer, forwardK, clamp, lerp, dist };
