# data/

`calibration.json`（不存在也沒關係）
: Isaac Sim 實測掃描的結果。有這個檔，Demo 的 Gap 與成功率就改用實測值；
  沒有就退回 `src/app.js` 裡那條手調的解析式，Demo 照樣打開就能跑。
  用 `brev/dr_sweep.py` 產生，見 [`../brev/README.md`](../brev/README.md)。

`calibration.example.json`
: 格式範例。它帶 `"meta": {"synthetic": true}`，載入後 UI 會標示
  「範例校準資料（非實測）」而不是「實測校準」——編出來的數字
  不該掛實測的標籤。想看格式怎麼運作可以複製成 `calibration.json` 試，
  但別拿它的數字對外講結論。

> 注意：`file://` 直接雙擊開 index.html 時瀏覽器會擋掉 fetch，
> 讀不到校準檔（這是預期的，Demo 會靜默退回模型推估）。
> 要用實測資料請起個 HTTP server：`python -m http.server 8742`。
