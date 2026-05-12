# Launcher Upgrade Game

Simple 2D physics game using Matter.js. Launch balls into the goal — score by accuracy and speed to earn money and buy FRC-style upgrades. Inspired by the 2026 REBUILT game, featuring adjustable hoods, rollers, auto-aiming, and multi-ball volleys.

Run:

Open [index.html](index.html) in a browser (no server required). On macOS from the project folder:

```bash
open index.html
```

Upgrade Progression:
- **Adjustable Hood** (150) — Unlock manual hood angle adjustment for trajectory control.
- **Top/Bottom Rollers** (250) — Spin the ball with independent roller RPM control.
- **Better Flywheel Material** (300) — Increase exit velocity (+12%) for longer shots.
- **Higher MOI Flywheel** (400) — Faster spin-up and +8% speed boost.
- **Auto-Hood Aiming** (500) — Automatic angle calculation to the goal.
- **Auto-RPM Tuning** (600) — Automatic RPM calculation based on distance.
- **Multi-Ball Volley** (700) — Fire multiple balls in succession.

Controls:
- Adjust launcher speed (RPM) with the main slider; gain speed bonuses from flywheel upgrades.
- Once you unlock **Adjustable Hood**, use the hood angle slider.
- Buy **Top/Bottom Rollers** to enable spin control; `Top Roller Spin` slider imparts topspin via the top roller only.
- Buy **Auto-Hood Aiming** and **Auto-RPM Tuning**, then check `Auto-Aim to Goal` to enable automatic targeting.
- Buy **Multi-Ball Volley** to queue up multiple shots: set **Volley Size** (number of balls) and **Volley Rate** (ms between shots), then press **Fire Volley**.
- Press Launch to fire a single ball or fire regular shots.
- Earn money by scoring (accuracy + speed bonus) and buy upgrades from the Upgrades panel.

Visuals:
- The launcher origin is shown on the field as a base and white origin dot.
- An aim line and soft arc show the current hood angle and implied range.
- A dashed line leads to the goal and the goal is highlighted with a label.
- **AUTO-AIM ON** indicator appears when auto-aiming is active.

Files:
- [index.html](index.html) — UI and canvas
- [style.css](style.css) — styles
- [main.js](main.js) — game logic, RK4 physics, upgrades, volley system
