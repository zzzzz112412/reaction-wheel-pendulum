# 3D 动画网页

- `index.html` + `app.js`：网页。`app.js` 是 `main.js` 和 three.js 0.160 打包成的一个文件（不从外部 CDN 加载，国内也能打开）。
  重新打包：`npm i three@0.160.0 esbuild@0.24.0`，然后运行 `npx esbuild main.js --bundle --minify --format=iife --outfile=app.js`。
- `model.json`：glTF 模型（`../export_anim.py` 生成），`traj.json`：三种模式的运动轨迹（`../make_traj.py`），`parts.json`：零件分组。
- `MOMENTUM_三模式动画.mp4`：同样内容的视频。
