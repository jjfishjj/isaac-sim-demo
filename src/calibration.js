/* ============================================================
 *  calibration.js
 *  把「手調的誤差模型」換成「Isaac Sim 實測出來的誤差」
 *
 *  這個 Demo 原本的 computeError() 是一條封閉解析式，
 *  裡面的 0.82、0.18、0.22 是憑經驗調出來讓曲線好看的常數。
 *  它能說明「領域隨機化會縮小虛實誤差」這個觀念，
 *  但它不能回答「在你的場景裡縮小多少」——因為它沒有量過任何東西。
 *
 *  本模組載入 data/calibration.json（由 brev/dr_sweep.py 在真的
 *  Isaac Sim 裡掃出來），若存在就改用實測值做雙線性內插。
 *  檔案不存在時靜默退回解析式，Demo 依然「打開就能跑」——
 *  這是這個專案的核心特性，不能為了接真實資料而犧牲。
 *
 *  UI 會標示現在是哪一種來源。這不是裝飾：
 *  拿模型推估的數字去講「我們量到 Gap 降了 78%」是造假，
 *  兩者在畫面上必須分得出來。
 * ============================================================ */

(function () {
  'use strict';

  const CALIBRATION_URL = 'data/calibration.json';

  const store = {
    ready: false,      // 載入流程已結束（成功或失敗都算）
    data: null,        // 實測資料，null = 沒有
    error: null,       // 載入失敗的原因，供 UI 顯示
    grid: null,        // 預處理過的查表結構
  };

  /* ---------- 資料格式 ----------
   * {
   *   "meta": {
   *     "generated": "2026-08-20T10:00:00Z",
   *     "isaac_sim": "4.5.0", "gpu": "NVIDIA L40S",
   *     "scenario": "ARM", "trials_per_point": 40,
   *     "note": "Franka pick-and-place，每個 DR 點跑 40 次"
   *   },
   *   "axes": { "domainRand": [0, 0.25, 0.5, 0.75, 1.0],
   *             "lighting":   [0, 0.5, 1.0] },
   *   "modes": {
   *     "SIL": { "gap_mm": [[...], [...]], "success_pct": [[...], [...]] },
   *     "HIL": { "gap_mm": [[...], [...]], "success_pct": [[...], [...]] }
   *   }
   * }
   * gap_mm[i][j] = 在 domainRand=axes.domainRand[i]、lighting=axes.lighting[j]
   * 時量到的末端誤差中位數（mm）。
   * -------------------------------------------------------- */

  function validate(d) {
    if (!d || typeof d !== 'object') throw new Error('不是物件');
    if (!d.axes || !Array.isArray(d.axes.domainRand) || !Array.isArray(d.axes.lighting))
      throw new Error('缺 axes.domainRand / axes.lighting');
    if (d.axes.domainRand.length < 2 || d.axes.lighting.length < 2)
      throw new Error('每個軸至少要兩個點才能內插');
    if (!d.modes || !d.modes.SIL || !d.modes.HIL)
      throw new Error('缺 modes.SIL / modes.HIL');

    const ni = d.axes.domainRand.length, nj = d.axes.lighting.length;
    for (const m of ['SIL', 'HIL']) {
      for (const field of ['gap_mm', 'success_pct']) {
        const t = d.modes[m][field];
        if (!Array.isArray(t) || t.length !== ni)
          throw new Error(`modes.${m}.${field} 應有 ${ni} 列，實得 ${t ? t.length : 0}`);
        for (const row of t) {
          if (!Array.isArray(row) || row.length !== nj)
            throw new Error(`modes.${m}.${field} 每列應有 ${nj} 欄`);
          // 每一格都必須是有限數。dr_sweep.py --dry-run 產生的空殼填的是 null，
          // 放行的話內插會吐 NaN，儀表板顯示「NaN mm」還掛著「實測」標籤——
          // 比沒有資料更糟。
          for (const v of row) {
            if (typeof v !== 'number' || !isFinite(v))
              throw new Error(`modes.${m}.${field} 含非數值：${v}`);
          }
        }
      }
    }
    // 軸必須遞增，否則內插的區間搜尋會給出錯的鄰居而且不會報錯。
    for (const key of ['domainRand', 'lighting']) {
      const a = d.axes[key];
      for (let i = 1; i < a.length; i++) {
        if (a[i] <= a[i - 1]) throw new Error(`axes.${key} 必須嚴格遞增`);
      }
    }
    return d;
  }

  /* 在遞增陣列裡找 v 落在哪一段，回傳 [下標, 權重]。超出範圍就夾到端點。 */
  function bracket(axis, v) {
    if (v <= axis[0]) return [0, 0];
    const last = axis.length - 1;
    if (v >= axis[last]) return [last - 1, 1];
    let i = 0;
    while (i < last - 1 && axis[i + 1] < v) i++;
    const span = axis[i + 1] - axis[i];
    return [i, span === 0 ? 0 : (v - axis[i]) / span];
  }

  function bilinear(table, ai, ti, aj, tj) {
    const v00 = table[ai][aj], v10 = table[ai + 1][aj];
    const v01 = table[ai][aj + 1], v11 = table[ai + 1][aj + 1];
    const top = v00 + (v01 - v00) * tj;
    const bot = v10 + (v11 - v10) * tj;
    return top + (bot - top) * ti;
  }

  /**
   * 查表取得實測值。
   * @param {{domainRand:number, lighting:number, mode:string}} p
   * @returns {{gap_mm:number, success_pct:number}|null} 沒有校準資料時回 null
   */
  function measure(p) {
    if (!store.data) return null;
    const d = store.data;
    const m = d.modes[p.mode] || d.modes.SIL;
    const [ai, ti] = bracket(d.axes.domainRand, p.domainRand);
    const [aj, tj] = bracket(d.axes.lighting, p.lighting);
    return {
      gap_mm: bilinear(m.gap_mm, ai, ti, aj, tj),
      success_pct: bilinear(m.success_pct, ai, ti, aj, tj),
    };
  }

  function sourceLabel() {
    if (!store.ready) return { text: '載入校準資料…', kind: 'pending' };
    if (store.data) {
      const meta = store.data.meta || {};
      // 範例檔（data/calibration.example.json）帶 synthetic: true。
      // 它的數字是編出來給人看格式的，絕不能掛上「實測」的標籤——
      // 那正是這整個機制要防的事。
      if (meta.synthetic) {
        return { text: '範例校準資料（非實測）', kind: 'modeled' };
      }
      const bits = [meta.isaac_sim && `Isaac Sim ${meta.isaac_sim}`, meta.gpu,
                    meta.trials_per_point && `${meta.trials_per_point} 次/點`]
                   .filter(Boolean).join(' · ');
      return { text: `實測校準${bits ? '（' + bits + '）' : ''}`, kind: 'measured' };
    }
    return { text: '模型推估（未載入實測校準）', kind: 'modeled' };
  }

  /** 載入校準檔。永遠 resolve，不會因為檔案不存在就讓 Demo 起不來。 */
  function load() {
    // file:// 開啟時 fetch 會被 CORS 擋掉，這是預期的——
    // 這個 Demo 的賣點就是雙擊 index.html 就能用，那個情境下本來就沒有實測資料。
    return fetch(CALIBRATION_URL, { cache: 'no-cache' })
      .then(r => {
        if (!r.ok) throw new Error(`HTTP ${r.status}`);
        return r.json();
      })
      .then(d => { store.data = validate(d); })
      .catch(e => { store.data = null; store.error = e.message; })
      .then(() => { store.ready = true; return store; });
  }

  window.Calibration = { load, measure, sourceLabel, store };
})();
