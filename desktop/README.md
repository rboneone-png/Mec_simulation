# MecSim Windows 免安裝版

- 下載：GitHub Releases 的 `windows` 版本，檔名 `MecSim-portable.exe`
- main 分支更新時由 `.github/workflows/desktop.yml` 自動重新建置
- 本機建置：根目錄 `npm ci && npm run build`，再到 `desktop/` 執行 `npm ci && npm run dist`
