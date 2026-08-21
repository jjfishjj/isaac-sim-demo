/* ============================================================
 *  app.js — Sim-to-Real 實戰環路主程式
 *  ① 數位雙生   ② SIL/HIL 雙重驗證   ③ Domain Randomization 消除虛實誤差
 *  情境：機械手臂搬運 (ARM) / 移動機器人導航避障 (NAV)
 * ============================================================ */
(() => {
  const { RobotArm, SceneRenderer, forwardK, clamp, lerp } = window.Robotics;
  const { NavRobot, NavRenderer, randomObstacles } = window.Navigation;

  const $ = id => document.getElementById(id);
  const simR = new SceneRenderer($('simCanvas'));
  const realR = new SceneRenderer($('realCanvas'));

  /* ---------- 全域狀態 ---------- */
  const state = {
    running: false, scenario: 'ARM', mode: 'SIL', speed: 1.0,
    sensorNoise: 0.30, actuationError: 0.25, lighting: 0.40, domainRand: 0.60,
    cycles: 0, successAcc: [], gap: 0, success: 100,
    lastT: performance.now(), fps: 0,
    sweep: { active: false, t: 0, samples: [], restore: 0, lastSample: -999 },
  };

  /* ---------- Domain Randomization → 虛實誤差模型 ---------- */
  function computeError() {
    const raw = state.sensorNoise * 0.5 + state.actuationError * 0.5;
    const lightPenalty = state.lighting * 0.18;
    const drFactor = 1 - 0.82 * state.domainRand;
    const modeFactor = state.mode === 'HIL' ? 1.0 : 0.22;
    return clamp((raw + lightPenalty) * drFactor * modeFactor, 0, 1);
  }

  /* ---------- 誤差的兩種來源 ----------
   * 有 data/calibration.json（brev/dr_sweep.py 在真的 Isaac Sim 裡掃出來的）
   * 就用實測值，沒有就退回上面那條手調的解析式。
   * 兩者都會經過同一個出口，畫面與掃描曲線因此永遠自洽。
   */
  function calibrated() {
    const cal = window.Calibration;
    if (!cal || !cal.store.data) return null;
    // 校準是針對特定場景掃出來的。機械臂的誤差曲線套到移動機器人導航上
    // 是張冠李戴——場景對不上就退回解析式，而不是拿別的任務的數字充數。
    const scope = (cal.store.data.meta || {}).scenario;
    if (scope && scope !== state.scenario) return null;
    return cal.measure({
      domainRand: state.domainRand, lighting: state.lighting, mode: state.mode,
    });
  }

  function gapMillimetres() {
    const m = calibrated();
    return m ? m.gap_mm : computeError() * 60;
  }

  /* 視覺用的正規化誤差（0–1）。從 gap 反推，讓機械臂的偏移量
     跟儀表上的數字是同一件事——否則實測模式下畫面會跟數字對不起來。 */
  function normalizedError() {
    return clamp(gapMillimetres() / 60, 0, 1);
  }

  function measuredSuccess() {
    const m = calibrated();
    return m ? m.success_pct : null;
  }

  /* ---------- 日誌 ---------- */
  function log(msg, hot) {
    const li = document.createElement('li');
    const t = new Date().toLocaleTimeString('en-GB');
    li.innerHTML = hot ? `[${t}] <b>${msg}</b>` : `[${t}] ${msg}`;
    const el = $('log'); el.prepend(li);
    while (el.children.length > 40) el.removeChild(el.lastChild);
  }

  /* ---------- 完成一個任務循環 → 累積成功率 ---------- */
  function registerCycle(ok) {
    state.cycles++;
    state.successAcc.push(ok ? 1 : 0);
    if (state.successAcc.length > 12) state.successAcc.shift();
  }

  /* ============================================================
   *  情境 A：機械手臂 Pick-and-Place
   * ============================================================ */
  const armTask = {
    label: '6 軸手臂 Pick-and-Place 抓取搬運。',
    lblPos: '末端座標 (sim)', lblCycle: '已完成搬運',
    TABLE_Y: 330, BASE: { x: 150, y: 300 }, BIN: { x: 430, y: 330 }, HOME: { x: 150, y: 150 },
    simArm: null, realArm: null, object: null, WP: [], wp: 0, dwell: 0, noiseDir: 0,

    waypoints() {
      const T = this.TABLE_Y, o = this.object, B = this.BIN, H = this.HOME;
      return [
        { x: o.x, y: T - 75, grip: 0, dwell: 0,   label: 'REACH' },
        { x: o.x, y: T - 16, grip: 0, dwell: 120, label: 'DESCEND' },
        { x: o.x, y: T - 16, grip: 1, dwell: 320, label: 'GRASP' },
        { x: o.x, y: T - 95, grip: 1, dwell: 0,   label: 'LIFT' },
        { x: B.x, y: T - 95, grip: 1, dwell: 0,   label: 'CARRY' },
        { x: B.x, y: T - 45, grip: 1, dwell: 120, label: 'ALIGN' },
        { x: B.x, y: T - 45, grip: 0, dwell: 260, label: 'RELEASE' },
        { x: H.x, y: H.y,    grip: 0, dwell: 150, label: 'RETURN' },
      ];
    },
    reset() {
      this.simArm = new RobotArm(this.BASE.x, this.BASE.y);
      this.realArm = new RobotArm(this.BASE.x, this.BASE.y);
      this.object = { x: 300, y: this.TABLE_Y, held: false };
      this.wp = 0; this.dwell = 0; this.noiseDir = 0;
      this.WP = this.waypoints(); this.apply();
    },
    apply() {
      const w = this.WP[this.wp], eff = normalizedError();
      const mag = eff * 42;
      const ox = Math.cos(this.noiseDir) * mag + (Math.random() - 0.5) * state.sensorNoise * 18;
      const oy = Math.sin(this.noiseDir) * mag * 0.6;
      this.simArm.setTarget(w.x, w.y); this.simArm.setGripper(w.grip);
      this.realArm.setTarget(w.x + ox, w.y + oy); this.realArm.setGripper(w.grip);
      this.dwell = w.dwell;
      $('simState').textContent = w.label;
      $('realState').textContent = state.mode === 'HIL' ? w.label + '*' : w.label;
    },
    next() {
      const prev = this.WP[this.wp];
      if (prev.label === 'GRASP') this.object.held = true;
      if (prev.label === 'RELEASE') {
        this.object.held = false;
        const eff = normalizedError(), ok = Math.random() > eff * 0.9;
        registerCycle(ok);
        log(`Cycle #${state.cycles} ${ok ? 'SUCCESS' : 'MISS — 虛實誤差過大'}`, !ok);
        this.object.x = 250 + Math.random() * 150;
      }
      this.wp = (this.wp + 1) % this.WP.length;
      if (this.wp === 0) this.WP = this.waypoints();
      this.apply();
      log(`→ ${this.WP[this.wp].label}`);
    },
    step(dt) {
      this.noiseDir += 0.02 * state.speed;
      const k = clamp(0.06 * state.speed, 0.01, 0.5);
      const lag = state.mode === 'HIL' ? (1 - (0.12 + normalizedError() * 0.25)) : 0.95;
      this.simArm.update(k); this.realArm.update(k * lag);
      if (this.dwell > 0) this.dwell -= dt * state.speed;
      else if (this.simArm.atTarget(0.03)) this.next();
    },
    _draw(R, arm, cfg, isReal) {
      R.clear(cfg); R.drawTable(this.TABLE_Y); R.drawBin(this.BIN.x, this.BIN.y, cfg);
      const h = forwardK(arm.baseX, arm.baseY, arm.a1, arm.a2).hand;
      R.drawBox(this.object.held ? h.x : this.object.x, this.object.held ? h.y : this.object.y, this.object.held, cfg);
      R.drawArm(arm, cfg);
      if (isReal) R.overlayNoise(cfg);
    },
    drawSim(R) { this._draw(R, this.simArm, { lighting: 0.15, jitter: 0 }, false); },
    drawReal(R, cfg, isReal) { this._draw(R, this.realArm, cfg, isReal); },
    posText() { const h = this.simArm.hand(); return `(${h.x.toFixed(0)}, ${h.y.toFixed(0)})`; },
  };

  /* ============================================================
   *  情境 B：移動機器人導航避障
   * ============================================================ */
  const navTask = {
    label: '移動機器人自主導航、位能場即時避障。',
    lblPos: '機器人座標 (sim)', lblCycle: '已抵達目標',
    START: { x: 45, y: 210 }, GOAL: { x: 480, y: 210 },
    simBot: null, realBot: null, obstacles: [], realFailed: false, nav: null,

    reset() {
      this.nav = this.nav || new NavRenderer(simR); // renderer 綁定在 draw 時切換
      this.simBot = new NavRobot(this.START.x, this.START.y);
      this.realBot = new NavRobot(this.START.x, this.START.y);
      this.obstacles = randomObstacles();
      this.realFailed = false;
      $('simState').textContent = 'NAVIGATE';
      $('realState').textContent = state.mode === 'HIL' ? 'NAVIGATE*' : 'NAVIGATE';
    },
    perceived(eff) {
      // real 端感知到的障礙物被雜訊偏移
      return this.obstacles.map(o => ({
        x: o.x + (Math.random() - 0.5) * eff * 40,
        y: o.y + (Math.random() - 0.5) * eff * 40, r: o.r,
      }));
    },
    step() {
      const eff = normalizedError();
      const spd = 1.7 * state.speed;
      const reachedSim = this.simBot.step(this.GOAL, this.obstacles, spd, 0);
      const realSpd = state.mode === 'HIL' ? spd * (1 - normalizedError() * 0.2) : spd;
      const reachedReal = this.realBot.step(this.GOAL, this.perceived(eff), realSpd, eff * 0.55);
      // real 端碰撞判定（對真實障礙物）
      for (const o of this.obstacles) {
        if (Math.hypot(this.realBot.x - o.x, this.realBot.y - o.y) < o.r + 8) {
          if (!this.realBot.collided) log('⚠ 實體機器人擦撞障礙物', true);
          this.realBot.collided = true; this.realFailed = true;
        }
      }
      if (reachedSim || reachedReal) {
        const ok = !this.realFailed;
        registerCycle(ok);
        log(`Lap #${state.cycles} ${ok ? '抵達目標 SUCCESS' : '偏航/碰撞 MISS'}`, !ok);
        this.reset(); // 重生障礙物（場景隨機化）
      }
    },
    drawSim(R) {
      new NavRenderer(R).draw({ lighting: 0.15, jitter: 0 }, this.START, this.GOAL, this.obstacles, this.simBot, false);
    },
    drawReal(R, cfg, isReal) {
      new NavRenderer(R).draw(cfg, this.START, this.GOAL, this.obstacles, this.realBot, isReal);
    },
    posText() { return `(${this.simBot.x.toFixed(0)}, ${this.simBot.y.toFixed(0)})`; },
  };

  let task = armTask;

  /* ============================================================
   *  主迴圈
   * ============================================================ */
  function loop(now) {
    const dt = Math.min(50, now - state.lastT);
    state.lastT = now;
    state.fps = lerp(state.fps, 1000 / Math.max(dt, 1), 0.1);

    if (state.sweep.active) runSweep(dt);
    if (state.running) task.step(dt);

    // 遙測
    const eff = normalizedError();
    state.gap = lerp(state.gap, gapMillimetres(), 0.08);

    // 實測資料裡的成功率是真的跑了 N 次數出來的，比畫面上累積的十幾次
    // 循環可信得多——有實測就直接用，沒有才退回滾動平均。
    const measured = measuredSuccess();
    if (measured !== null) {
      state.success = lerp(state.success, clamp(measured, 0, 100), 0.05);
    } else {
      const avgOk = state.successAcc.length
        ? state.successAcc.reduce((a, b) => a + b, 0) / state.successAcc.length
        : (1 - eff * 0.9);
      state.success = lerp(state.success, clamp(avgOk * 100 - state.gap * 0.3, 4, 99.5), 0.05);
    }

    render();
    updateHUD(eff);
    requestAnimationFrame(loop);
  }

  function render() {
    task.drawSim(simR);
    const off = state.mode === 'SIL';
    const cfg = { lighting: off ? 0.15 : state.lighting, jitter: off ? 0 : state.sensorNoise };
    task.drawReal(realR, cfg, !off);
    if (off) {
      const g = realR.ctx;
      g.fillStyle = 'rgba(10,14,20,0.55)'; g.fillRect(0, 0, realR.W, realR.H);
      g.fillStyle = '#8aa0b5'; g.font = '13px monospace'; g.textAlign = 'center';
      g.fillText('HARDWARE OFFLINE — SIL 純模擬迴路', realR.W / 2, realR.H / 2);
      g.textAlign = 'left';
    }
  }

  /* ---------- HUD ---------- */
  function updateHUD(eff) {
    $('gapValue').textContent = state.gap.toFixed(1);
    $('gapMeter').style.width = clamp(state.gap / 60 * 100, 0, 100) + '%';
    $('successValue').textContent = state.success.toFixed(1);
    $('successMeter').style.width = state.success + '%';

    let verdict = '虛實高度吻合 ✓ 可安全部署至實體';
    if (state.gap > 12) verdict = '誤差偏高 — 建議提高領域隨機化訓練覆蓋';
    if (state.gap > 30) verdict = '⚠ 虛實鴻溝顯著，實體部署風險高';
    $('gapVerdict').textContent = verdict;

    $('latency').textContent = (state.mode === 'HIL' ? 18 + eff * 90 : 4).toFixed(0) + ' ms';
    $('eePos').textContent = task.posText();
    $('perceptErr').textContent = (eff * 42).toFixed(1) + ' px';
    $('cycleCount').textContent = state.cycles;
    $('fps').textContent = state.fps.toFixed(0);

    setPhase('digital-twin', true);
    setPhase('verify', state.running);
    setPhase('gap', state.domainRand > 0.1 || state.sweep.active);
  }
  function setPhase(name, on) {
    const el = document.querySelector(`.phase[data-phase="${name}"]`);
    if (el) el.classList.toggle('on', on);
  }

  /* ============================================================
   *  一鍵對照：自動掃描 DR 0→100% 並繪製 Gap 曲線
   * ============================================================ */
  function startSweep() {
    if (state.sweep.active) return;
    state.sweep = { active: true, t: 0, samples: [], restore: state.domainRand, lastSample: -999 };
    $('sweepBtn').disabled = true;
    $('sweepHint').textContent = '掃描中… 正在記錄 Gap 對領域隨機化的響應曲線';
    log(`⚡ 一鍵對照啟動（${state.mode} 模式）`, true);
  }
  function runSweep(dt) {
    const s = state.sweep, DUR = 4500;
    s.t += dt;
    const p = clamp(s.t / DUR, 0, 1);
    setDR(p);                                   // 移動滑桿
    if (s.t - s.lastSample >= 180) {
      s.samples.push({ dr: p, gap: gapMillimetres() });
      s.lastSample = s.t;
    }
    if (p >= 1) {
      s.active = false;
      drawSweepChart(s.samples);
      const g0 = s.samples[0].gap, g1 = s.samples[s.samples.length - 1].gap;
      const red = g0 > 0 ? ((g0 - g1) / g0 * 100) : 0;
      $('sweepHint').textContent =
        `Gap ${g0.toFixed(1)}mm → ${g1.toFixed(1)}mm，領域隨機化共消除 ${red.toFixed(0)}% 虛實誤差。`;
      log(`對照完成：DR 消除 ${red.toFixed(0)}% 虛實誤差`, true);
      setDR(s.restore);
      $('sweepBtn').disabled = false;
    }
  }
  function setDR(v) {
    state.domainRand = v;
    $('domainRand').value = Math.round(v * 100);
    $('drVal').textContent = Math.round(v * 100) + '%';
  }
  function drawSweepChart(samples) {
    const c = $('sweepChart'), g = c.getContext('2d');
    const W = c.width, H = c.height, pad = 26;
    g.clearRect(0, 0, W, H);
    const maxGap = Math.max(...samples.map(s => s.gap), 1);
    // 軸
    g.strokeStyle = '#24354a'; g.lineWidth = 1;
    g.beginPath(); g.moveTo(pad, 8); g.lineTo(pad, H - 18); g.lineTo(W - 6, H - 18); g.stroke();
    g.fillStyle = '#8aa0b5'; g.font = '9px monospace';
    g.fillText('Gap', 2, 14); g.fillText('DR →', W - 30, H - 6);
    g.fillText(maxGap.toFixed(0), 4, 24); g.fillText('0', 14, H - 20);
    // 曲線
    const X = dr => pad + dr * (W - pad - 8);
    const Y = gap => (H - 18) - (gap / maxGap) * (H - 28);
    g.strokeStyle = '#76b900'; g.lineWidth = 2; g.beginPath();
    samples.forEach((s, i) => { const x = X(s.dr), y = Y(s.gap); i ? g.lineTo(x, y) : g.moveTo(x, y); });
    g.stroke();
    // 填色
    g.lineTo(X(samples[samples.length - 1].dr), H - 18); g.lineTo(X(0), H - 18); g.closePath();
    g.fillStyle = 'rgba(118,185,0,0.12)'; g.fill();
    // 端點標註
    const p0 = samples[0], p1 = samples[samples.length - 1];
    g.fillStyle = '#f0883e'; g.beginPath(); g.arc(X(p0.dr), Y(p0.gap), 3, 0, 7); g.fill();
    g.fillStyle = '#3fb950'; g.beginPath(); g.arc(X(p1.dr), Y(p1.gap), 3, 0, 7); g.fill();
  }

  /* ============================================================
   *  UI 綁定
   * ============================================================ */
  function bindSlider(id, key, valId) {
    $(id).addEventListener('input', () => {
      state[key] = +$(id).value / 100;
      $(valId).textContent = $(id).value + '%';
    });
  }
  bindSlider('sensorNoise', 'sensorNoise', 'sensorVal');
  bindSlider('actuationError', 'actuationError', 'actVal');
  bindSlider('lighting', 'lighting', 'lightVal');
  $('domainRand').addEventListener('input', () => {
    state.domainRand = +$('domainRand').value / 100;
    $('drVal').textContent = $('domainRand').value + '%';
  });
  $('speed').addEventListener('input', () => {
    state.speed = +$('speed').value / 100;
    $('speedVal').textContent = state.speed.toFixed(1) + '×';
  });

  document.querySelectorAll('#scenarioSwitch button').forEach(b => {
    b.addEventListener('click', () => {
      if (state.scenario === b.dataset.scn) return;
      document.querySelectorAll('#scenarioSwitch button').forEach(x => x.classList.remove('active'));
      b.classList.add('active');
      state.scenario = b.dataset.scn;
      task = state.scenario === 'NAV' ? navTask : armTask;
      state.cycles = 0; state.successAcc = [];
      task.reset();
      $('scnHint').textContent = task.label;
      $('lblPos').textContent = task.lblPos;
      $('lblCycle').textContent = task.lblCycle;
      log(`切換情境：${state.scenario === 'NAV' ? '移動機器人導航' : '機械手臂搬運'}`, true);
    });
  });

  document.querySelectorAll('#modeSwitch button').forEach(b => {
    b.addEventListener('click', () => {
      document.querySelectorAll('#modeSwitch button').forEach(x => x.classList.remove('active'));
      b.classList.add('active');
      state.mode = b.dataset.mode;
      $('modeHint').textContent = state.mode === 'SIL'
        ? '純模擬環境測試並優化 AI 控制演算法。'
        : '將模擬控制器與實體硬體訊號對接，注入延遲與雜訊進行即時反饋驗證。';
      log(`切換至 ${state.mode} 驗證模式`, true);
    });
  });

  $('playBtn').addEventListener('click', () => {
    state.running = !state.running;
    const btn = $('playBtn');
    btn.textContent = state.running ? '⏸ 暫停' : '▶ 開始';
    btn.classList.toggle('paused', state.running);
    log(state.running ? '環路啟動' : '環路暫停', state.running);
  });
  $('resetBtn').addEventListener('click', () => {
    state.running = false; state.cycles = 0; state.successAcc = [];
    task.reset();
    $('playBtn').textContent = '▶ 開始'; $('playBtn').classList.remove('paused');
    $('log').innerHTML = ''; log('系統重置', true);
  });
  $('sweepBtn').addEventListener('click', startSweep);

  /* ---------- 資料來源標示 ---------- */
  function refreshSourceBadge() {
    const el = $('dataSource');
    if (!el || !window.Calibration) return;
    const { text, kind } = window.Calibration.sourceLabel();
    el.textContent = text;
    el.dataset.kind = kind;
    el.title = kind === 'measured'
      ? (window.Calibration.store.data.meta || {}).note || '數值來自 Isaac Sim 實測掃描'
      : '數值來自解析式模型，非實測。放 data/calibration.json 進來即可切換。';
  }

  /* ---------- 啟動 ---------- */
  task.reset();
  log('數位雙生場景載入完成', true);

  if (window.Calibration) {
    window.Calibration.load().then(store => {
      refreshSourceBadge();
      if (store.data) {
        const meta = store.data.meta || {};
        log(`載入實測校準：${meta.gpu || 'GPU'} · ${meta.trials_per_point || '?'} 次/點`, true);
      } else {
        log('未載入實測校準，數值為模型推估');
      }
    });
    refreshSourceBadge();
  }

  log('等待啟動環路…');
  requestAnimationFrame(loop);
})();
