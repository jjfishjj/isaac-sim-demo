/* ============================================================
 *  navigation.js
 *  移動機器人：目標導向 + 位能場避障（top-down）
 *  對應工作坊主題：感知與自主行動 / Sim-to-Real 導航
 * ============================================================ */
(() => {
  const { clamp, lerp } = window.Robotics;

  const INFLUENCE = 46;   // 障礙物影響半徑
  const REACH = 16;       // 抵達目標判定

  /* ---------- 移動機器人 ---------- */
  class NavRobot {
    constructor(x, y) { this.reset(x, y); }
    reset(x, y) {
      this.x = x; this.y = y; this.heading = 0;
      this.collided = false; this.trail = [];
    }
    /* perceived：機器人「感知到」的障礙物（real 端會被雜訊偏移） */
    step(goal, perceived, speed, drift) {
      // 目標吸引向量
      let dx = goal.x - this.x, dy = goal.y - this.y;
      const dg = Math.hypot(dx, dy) || 1;
      dx /= dg; dy /= dg;
      // 障礙物排斥向量（位能場）
      for (const o of perceived) {
        const ox = this.x - o.x, oy = this.y - o.y;
        const d = Math.hypot(ox, oy) || 1;
        const range = o.r + INFLUENCE;
        if (d < range) {
          const w = (1 - d / range) * 2.4;
          dx += (ox / d) * w; dy += (oy / d) * w;
        }
      }
      const dn = Math.hypot(dx, dy) || 1;
      let desired = Math.atan2(dy / dn, dx / dn);
      // 致動/感知漂移（Sim-to-Real 誤差）
      desired += (Math.random() - 0.5) * drift;
      // 平滑轉向
      let diff = desired - this.heading;
      while (diff > Math.PI) diff -= Math.PI * 2;
      while (diff < -Math.PI) diff += Math.PI * 2;
      this.heading += diff * 0.18;
      this.x += Math.cos(this.heading) * speed;
      this.y += Math.sin(this.heading) * speed;
      this.trail.push({ x: this.x, y: this.y });
      if (this.trail.length > 90) this.trail.shift();
      return Math.hypot(goal.x - this.x, goal.y - this.y) < REACH;
    }
  }

  /* ---------- 場景：障礙物隨機化 ---------- */
  function randomObstacles() {
    const list = [];
    const n = 3 + (Math.random() * 2 | 0);
    for (let i = 0; i < n; i++) {
      list.push({
        x: 150 + Math.random() * 240,
        y: 70 + Math.random() * 280,
        r: 20 + Math.random() * 18,
      });
    }
    return list;
  }

  /* ---------- top-down 渲染器 ---------- */
  class NavRenderer {
    constructor(sceneRenderer) { this.R = sceneRenderer; this.g = sceneRenderer.ctx; }

    draw(cfg, start, goal, obstacles, robot, isReal) {
      const R = this.R, g = this.g;
      R.clear(cfg);

      // 起點 / 終點
      g.fillStyle = '#58a6ff'; g.beginPath();
      g.arc(start.x, start.y, 8, 0, Math.PI * 2); g.fill();
      g.fillStyle = '#8aa0b5'; g.font = '10px monospace';
      g.fillText('START', start.x - 16, start.y + 22);

      g.strokeStyle = '#f0883e'; g.lineWidth = 3;
      g.beginPath(); g.arc(goal.x, goal.y, 14, 0, Math.PI * 2); g.stroke();
      g.fillStyle = 'rgba(240,136,62,0.15)'; g.fill();
      g.fillStyle = '#f0883e'; g.fillText('GOAL', goal.x - 13, goal.y + 26);

      // 障礙物
      for (const o of obstacles) {
        g.fillStyle = 'rgba(248,81,73,0.16)';
        g.beginPath(); g.arc(o.x, o.y, o.r + 6, 0, Math.PI * 2); g.fill();
        g.fillStyle = '#3a2530'; g.strokeStyle = '#f85149'; g.lineWidth = 2;
        g.beginPath(); g.arc(o.x, o.y, o.r, 0, Math.PI * 2); g.fill(); g.stroke();
      }

      // 軌跡
      if (robot.trail.length > 1) {
        g.strokeStyle = isReal ? 'rgba(240,136,62,0.7)' : 'rgba(88,166,255,0.7)';
        g.lineWidth = 2; g.beginPath();
        g.moveTo(robot.trail[0].x, robot.trail[0].y);
        for (const p of robot.trail) g.lineTo(p.x, p.y);
        g.stroke();
      }

      // 機器人本體 + LiDAR 環 + 朝向
      const col = robot.collided ? '#f85149' : '#76b900';
      g.strokeStyle = 'rgba(118,185,0,0.35)'; g.lineWidth = 1;
      g.beginPath(); g.arc(robot.x, robot.y, INFLUENCE * 0.5, 0, Math.PI * 2); g.stroke();
      g.fillStyle = col; g.shadowColor = col; g.shadowBlur = 12;
      g.beginPath(); g.arc(robot.x, robot.y, 11, 0, Math.PI * 2); g.fill();
      g.shadowBlur = 0;
      g.strokeStyle = '#0a0e14'; g.lineWidth = 3;
      g.beginPath(); g.moveTo(robot.x, robot.y);
      g.lineTo(robot.x + Math.cos(robot.heading) * 15, robot.y + Math.sin(robot.heading) * 15);
      g.stroke();

      if (isReal) R.overlayNoise(cfg);
    }
  }

  window.Navigation = { NavRobot, NavRenderer, randomObstacles };
})();
