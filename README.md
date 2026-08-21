# Sim-to-Real 實戰環路 · Isaac Sim 展示 Demo

一個**純前端、免安裝**的互動式展示專案，用來在簡報或現場示範
NVIDIA 具身智慧工作坊的核心主題——**跨越虛實鴻溝（Sim-to-Real）的終極實戰環路**。

> ⚠️ 這是**概念展示模擬器**，用瀏覽器重現 Isaac Sim 工作流程的觀念與數據儀表，
> 並非真的在跑 Omniverse / Isaac Sim。任何電腦打開 `index.html` 就能展示，
> 不需要 NVIDIA GPU 或安裝 Isaac Sim。

---

## 🎯 對應工作坊三大核心技術大綱

| 工作坊大綱 | 本 Demo 的呈現 |
|---|---|
| **① 虛實整合流 / 數位雙生（Digital Twin）** | 左「SIMULATION」視窗即高擬真數位雙生場景，機械手臂執行 Pick-and-Place 感知與自主行動。 |
| **② 雙重驗證（SIL / HIL）** | 左上切換 **SIL 軟體迴路**（純模擬優化演算法）與 **HIL 硬體迴路**（注入延遲與硬體訊號雜訊即時反饋）。右「REAL」視窗即實體手臂訊號回授。 |
| **③ 消除虛實誤差（Domain Randomization）** | 拉高「領域隨機化訓練覆蓋」滑桿，即可看到 **Sim-to-Real Gap（mm）** 下降、任務成功率上升。或按 **⚡ 一鍵對照** 自動掃描並畫出 Gap 曲線。 |

### 兩種任務情境（左上可切換）
- **機械手臂搬運**：6 軸手臂 Pick-and-Place 抓取放入料盒。
- **移動機器人導航**：俯視圖，機器人自主導航至目標並用位能場即時避障；雜訊過大時會偏航擦撞障礙物。

---

## 🚀 如何展示

**最簡單**：直接用瀏覽器開啟 `index.html` 即可（雙擊即可）。

或啟動一個本機伺服器（避免任何瀏覽器限制）：

```bash
cd isaac-sim-demo
python -m http.server 8000
# 瀏覽器開 http://localhost:8000
```

## 🕹️ 現場操作腳本（建議 demo 流程）

1. 按 **▶ 開始** — 讓左側數位雙生手臂開始自動搬運（① 數位雙生）。
2. 維持 **SIL** 模式，說明「先在純軟體迴路優化控制演算法」——此時右側硬體離線。
3. 切到 **HIL** 模式 — 右側實體手臂訊號上線，出現延遲與雜訊，末端明顯偏移（② 雙重驗證）。
4. 把 **感測雜訊 / 致動誤差** 拉高 — 觀察右上「Sim-to-Real Gap」飆升、成功率下降、事件日誌出現 `MISS`。
5. 把 **領域隨機化訓練覆蓋** 從低拉到高 — Gap 收斂、成功率回升，證明 **Domain Randomization 消除虛實誤差**（③）。
6. 按 **⚡ 一鍵對照** — 自動把 DR 從 0% 掃到 100%，右側畫出 **Gap vs DR 曲線**，一句話總結「共消除 XX% 虛實誤差」，簡報收尾最有戲。
7. 左上把情境切到 **移動機器人導航** — 同一套 SIL/HIL 與 DR 邏輯套用在導航避障：雜訊大時實體機器人偏航擦撞（紅色），拉高 DR 後穩定抵達目標。

---

## 📁 專案結構

```
isaac-sim-demo/
├── index.html          # 版面：控制面板 / 雙生視圖 / 遙測
├── styles.css          # NVIDIA 深色科技風格
├── README.md
├── src/
│   ├── robotics.js     # 2-link 機械手臂運動學（IK/FK）+ 場景渲染器
│   ├── navigation.js   # 移動機器人：位能場避障 + 俯視圖渲染
│   ├── calibration.js  # 載入 Isaac Sim 實測校準，沒有就退回解析式
│   └── app.js          # 情境切換、環路狀態機、SIL/HIL、DR 誤差模型、一鍵對照掃描、遙測
├── data/               # 選用的實測校準資料（見 data/README.md）
└── brev/               # 在 NVIDIA Brev GPU 上跑真掃描（見 brev/README.md）
```

## 🧮 背後的誤差模型（可對觀眾解釋）

```
虛實誤差 ≈ (感測雜訊 + 致動誤差 + 光照懲罰)
          × (1 − 0.82 × 領域隨機化訓練覆蓋)   ← DR 讓策略更穩健
          × (HIL=1.0 / SIL=0.22)              ← 硬體迴路才有完整實體誤差
```

Sim-to-Real Gap 與任務成功率皆由此模型即時推導，方便你邊拉滑桿邊講解。

**但那個 `0.82` 是調出來讓曲線好看的常數，不是量出來的。**
它能說明「領域隨機化會縮小虛實誤差」這個觀念，不能回答「在你的場景裡縮小多少」。

放一份 `data/calibration.json` 進來（用 [`brev/dr_sweep.py`](brev/README.md)
在真的 Isaac Sim 裡掃出來），儀表就改用實測值，Gap 卡片下方的徽章
從 **◌ 模型推估** 變成 **● 實測校準**。沒有校準檔時一切照舊——
「打開 index.html 就能展示」這個特性不會因此消失。

---

## 🔜 想接真正的 Isaac Sim？

**最短路徑已經鋪好了**：一台 Brev GPU 實例跑 [`brev/dr_sweep.py`](brev/README.md)，
把畫面上的數字從推估換成量測。Demo 本身不需要 GPU，掃描完關機即可。

再往下走，可延伸為：
- 用 Isaac Sim（Omniverse Kit / `omni.isaac`）建立 USD 數位雙生場景與機械手臂。
- 以 Isaac Lab 進行 RL 策略訓練 + Domain Randomization。
- 透過 ROS 2 bridge 把訓練好的策略對接實體手臂做 HIL 驗證。

本 Demo 的 UI／指標可作為上述真實流程的**前端監控儀表原型**。
