# AprilTag Flight GUI — Design System (MASTER)

Authoritative spec for the BUAA water-flight AprilTag landing-guidance GUI.
Supersedes the previous NVIDIA-Isaac/HUD aesthetic. Do not regress toward
glow/glass/neon; the operator reads this under **outdoor bright light during
real flight**.

## 1. Product facts (locked 2026-09-07)

- Role: **auxiliary situational display** — operator's attention is on the
  aircraft/controller; this screen is glanced every few seconds.
- Control: PC vision closes the position loop and sends roll/pitch attitude
  targets plus yaw-rate target; the flight controller keeps the high-rate
  attitude loop. RC AUX1 grants authority and throttle always remains manual.
  The GUI is a **read-only monitor** during flight (start/stop detection +
  serial reconnect are the only actions, top bar).
- Operator: the developer (but keep it self-evident, minimal jargon).
- Data: **multiple continuous quantities**, to be redefined by the user later.
  The readout must therefore be **config-driven channels**, not hardcoded
  metrics.
- Environment: 13–16" laptop, ~1080p, outdoor strong light.
- Theme: **dark only** (light theme removed).
- Modes: **Flight view** (this spec) vs **Debug view** (existing full tooling —
  charts, 3D, calibration — reorganized later; adopt the same tokens/QSS).

## 2. Principles

1. Quiet when nominal, loud only on state change. No idle animation.
2. FPV/OSD-style high-contrast flat dark. No backdrop glass, glow, gradients,
   or neon thin text.
3. State is never color alone: always **text + glyph + color** (3 codes).
4. Data plane and decoration plane are separate; flight view is data only.
5. Large tabular numerals; spacing scale 8 px; heavy negative space.
6. 大气 = restraint + rhythm, not effects.

## 3. Color tokens (dark only, contrast-verified)

| Token | Value | Use | Contrast on bg |
|---|---|---|---|
| `bg` | `#0A0F14` | global background | — |
| `panel` | `#121A22` | cards / readout wells | — |
| `panelElev` | `#1A242E` | raised well / pressed | — |
| `textPrimary` | `#FFFFFF` | values / titles | ~16:1 |
| `textSecondary` | `#C6D0DA` | labels / units | ~9:1 |
| `textTertiary` | `#93A3B3` | hints (never data values) | ≥5:1 |
| `hairline` | `#2A3642` | dividers only (not information) | low, by design |
| `ok` | `#34D399` | locked / nominal | used as large fill w/ dark text |
| `warn` | `#FBBF24` | predictive / degraded | fill w/ dark text |
| `crit` | `#F87171` | lost / fault | fill w/ dark text or full alert |
| `focus` | `#FFFFFF` | keyboard focus ring | high |

Rules:
- Semantic colors are **large fills / chips / status dots only** — never thin
  text or hairlines.
- All data values are `textPrimary` white. Accent color is not used for data.
- Keep 3D axes / charts hues usable (debug), but muted, not neon; they are not
  in the flight readout path.

## 4. Type scale (13–16" laptop)

| Role | Size | Weight | Face |
|---|---|---|---|
| Hero channel value | 64–72 px | 700–800 | tabular numerals |
| Secondary channel value | 40 px | 600 | tabular numerals |
| Channel label / unit | 15–16 px | 400–500 | `Microsoft YaHei UI` |
| Status pill text | 16–18 px | 600 | UI face |
| Top-bar meta | 13–14 px | 400 | UI face |

Numbers must be tabular (no per-digit width jump) so values do not jitter.

## 5. Status state machine (flight view)

Single global status pill + per-channel validity.

| State | Text | Glyph | Fill | Behavior |
|---|---|---|---|---|
| `idle` | 未启动 | ◌ | neutral panel | before start |
| `search` | 搜索标签 | ◌ | neutral | start, no lock yet |
| `predict` | 预测跟踪 | ▲ | `warn` | lock recently lost, extrapolating |
| `locked` | 已锁定 | ● | `ok` | confidence ≥ threshold |
| `lost` | 信号丢失 | ✕ | `crit` | sustained no data → top alert bar + optional tone |

- Per-channel: value shows white; a channel with no valid sample shows `--`
  amber inside **that card only**.
- Global (lock lost / serial down) escalates to the top **alert band**; not
  every card.

## 6. Flight view layout

```
┌──────────────────────────────────────────────────────────┐
│ [● 已锁定]  [状态机文本]      FPS · 串口 ▪▪  [开始/停止]  │ top bar 48px
├──────────────────────────────────────────────────────────┤
│   ┌────────────────────────┐  ┌──────────────────────┐   │
│   │ CHANNEL (hero, large)  │  │ CHANNEL (hero)       │   │ row 1: up to 2 primary
│   │       12.45  m         │  │       0.31   rad      │   │
│   └────────────────────────┘  └──────────────────────┘   │
│   ┌────────┐ ┌────────┐ ┌────────┐ ┌────────┐           │
│   │ ch3     │ │ ch4     │ │ ch5     │ │ ch6     │       │ row 2: 3–4 secondary
│   └────────┘ └────────┘ └────────┘ └────────┘           │
│                                        ┌──────────────┐  │
│                                        │ PiP video    │  │ bottom-right, 320×180
│                                        └──────────────┘  │
└──────────────────────────────────────────────────────────┘
```

- Channel = `[label (small, top)] [value + unit (big)] [validity edge]`.
- Which channels show, and which are hero vs secondary, is driven by
  `config/flight_channels.txt` (see §8).
- Video PiP is optional (config/UI toggle), collapsible, click-to-expand.
- Escape hatch: critical alert band across the top, dismiss on acknowledge.

## 7. Channel data model

- One struct: `key (source binding) · label (zh) · unit · decimals · format ·
  size (hero|normal) · enabled`.
- GUI subscribes to a snapshot (DetectionSnapshot today; re-bind later without
  layout change) and maps `key → double/bool`.
- Values rendered only when source says valid; else `--`.

## 8. Config (config/flight_channels.txt)

Follow the existing `tag_config`/`filter_config` parsing style. Fields per row,
`#` comments, invalid rows skipped with a warning (mirror `read_tag_config`).

## 9. Motion & attention

- Idle: no motion. Transitions on state change only (≤150 ms crossfade/scale).
- Alert: alert band appears immediately; optional short `QSoundEffect`.
- Respect a single global status, not per-widget color spam.

## 10. Anti-patterns (do not)

- Translucent "glass" cards over live video.
- Neon cyan/green as data text; colored thin rules for semantics.
- Relying on color alone for locked/lost.
- Idle shimmer/scroll/breathing effects.
- More than two accent hues anywhere on the flight view.
- Non-tabular numerals for changing values.

## 11. Deltas after implementation (2026-09-07) — authoritative

Decisions made during implementation; where they differ from earlier sections,
these win.

### Single dark theme (shipped)
- Light theme removed entirely: `assets/style_light.qss` deleted, qrc has only
  `style_dark.qss`, `ThemeManager` is dark-only (`activeQssPrefix` only). No
  runtime theme toggle.
- `include/gui/theme.h` is dark-only; semantic colours are large-fill tokens,
  not thin text.

### Controls & module edges (QSS v2)
- Radius scale: cards / menus / popups = 10 px; status pill = 8 px;
  buttons / inputs (spin, combo, line edit, tool) = 6 px.
- Cards & group boxes & flight cards: bg `#121A22`, border `#2E3B47`,
  **1 px top light `#40505E`** to lift the module off the background (no glass).
- Hairline dividers `#222C37`; scrollbar handles `#3A4753`.
- **Buttons are neutral** (bg `#1A242E`, border `#2E3B47`, radius 6, ~26 px hit).
  Hover `#24303D`/border `#4A5A68`, pressed `#2A3642`, focus = 1 px white ring,
  disabled = desaturated. Semantic colours are NOT used on generic buttons.
- **The three system-bar buttons (开始 / 停止 / 模式切换) share one class
  `QPushButton#actionBtn`** — identical geometry/font/hover/pressed. Meaning is
  carried by icon glyph + text, icons are one neutral colour
  (`tintedIcon` in `main_window.cpp`: `play` / `stop` / `columns`).
- Primary action (`#applyButton`) = white fill, near-black text.

### Flight view (shipped)
- Two pages in a `QStackedWidget`: index 0 = Debug (existing tooling),
  index 1 = `FlightView` (read-only monitor). Switch via system-bar button
  or **Ctrl+1**; launch straight into it with **`--flight`**.
- `FlightView` (`include/gui/flight_view.h`) is the **数据显示 left column**:
  global status pill (未启动 / 搜索标签 / 已锁定 / 预测跟踪 / 信号丢失), a critical
  alert band on lock loss, and config-driven channel cards. It no longer hosts
  a PiP — live camera/3D live on `MonitorPage` (飞行·实时监控) and the debug
  bottom PIP strip. Live data is pushed to it even while hidden.
- Channels come from **`config/flight_channels.txt`** — `read_flight_channels()`
  (core, `include/core/flight_channels.h`). Changing labels/units/which channels
  are hero does not require recompiling.

## 11b. Current page architecture (2026-09-08, supersedes §11/§13/§14)

Two mode pages behind `modeStack_`; each has its own left rail (`#rail`, 84 px,
exclusive checkable `#railBtn` group). The system-bar mode button shows the
**current** mode name; clicking switches (Ctrl+1, `--flight` starts in flight).

- **调试模式** rail = `参数 / 串口` (two embedded tool pages, NOT dialogs). Main area
  shows the active tool page; an always-visible bottom PIP
  strip holds the live camera + 3D (`VideoWidget` + `Pose3DWidget`, both ~320×176).
  Charts full page removed (Qt6::Charts dropped). 标定没有常驻页：它只在
  「开始 / 打开摄像头 → 设备选择器 → 新建设备…/重新标定…」里由模态
  `CalibrationDialog` 发起（2026-09-20 起）。
- **飞行模式** rail = `实时监控 / 数据显示`，**没有**参数入口 —— 飞行是只读监视，
  改参数回调试模式（Ctrl+1 → rail「参数」页；运行中 PID 仍可热更）。
  - 实时监控: `MonitorPage` — large 3D + bottom-right camera PiP overlay.
  - 数据显示: left `FlightView` cards + right `SerialPanel` (跟随检测).
- Data routing: every frame feeds BOTH live views (`videoWidgetA_` debug PIP +
  `flightCamPiP_`) and BOTH 3D views; `flightView_` cards update always.
- 参数编辑 = `SettingsWidget`，唯一条目是调试 rail「参数」内嵌页（飞行侧那个模态
  `SettingsDialog` 已于 2026-09-20 删除）。标定 = `CalibrationWizardWidget`，唯一宿主是
  模态 `CalibrationDialog`（2026-09-20 起调试页无标定页；相机只在对话框打开期间被占用）。
- Serial connect feedback is a tri-state (Ok/Warn/Error) label in the system bar
  and in each `SerialPanel` state line; the worker auto-retries a failed/dropped
  link on a 2 s timer and reports a Chinese failure reason.
- `SerialPanel` (both instances) is **跟随检测 only** — no port/terminal mode.
  Live TX/RX hex text + 清空 + state line; `followTraffic` gates on `isVisible()`.

## 12. Follow-ups (not yet done)
- Per-button semantic tint option (e.g. faint red on 停止) intentionally left
  neutral for strict uniformity — revisit only if a flight test shows confusion.

## 13. Deltas — parameter & serial split, help (2026-09-07)

> Superseded by §11b (page architecture, 2026-09-08). Kept for history only.

- **参数设置 is separate from 设置 now.** `SettingsDialog` holds filter +
  detection parameters only. Serial (port/baud) moved to a new small
  `SerialDialog`.
  - Entries: 参数 → 文件 → 参数设置… or Debug-rail **参数** button.
    Serial → 设置 → 串口设置… or Debug-rail **串口** button.
  - Filter params still hot-update; detection + serial take effect next start.
    Dialogs lock while detection is running.
- The in-app help (帮助 → 使用说明, `src/gui/help_guide.cpp`) now documents the
  current UI: flight/debug modes, left rail, shortcuts (Ctrl+R / Ctrl+. /
  Ctrl+1), `--flight`, and the split param/serial entries.
- Debug rail tools are now 参数 / 串口 (标定页于 2026-09-20 移除：标定改为设备选择器里的模态对话框).

## 14. Deltas — serial monitor panel replaces the serial dialog (2026-09-07)

> Serial panel behavior superseded by §11b (2026-09-08): 独立终端 mode removed;
> the panel is 跟随检测 only. Kept for history only.

- Removed the top-menu entries `文件 → 参数设置…` and `设置 → 串口设置…`.
  - 参数: only via the Debug-rail **参数** button (`SettingsDialog`).
  - 串口: the modal `SerialDialog` is gone, superseded by a **persistent
    `SerialPanel`** docked at the bottom of the Debug view (rail **串口**
    toggles it). Modes: **跟随检测** (mirrors the live detection link) and
    **独立终端** (own `SerialLink`, manual text send + receive).
- Follow-detection live traffic: `FixedRateTransmitter::takeTraffic()` snapshots
  the last successfully-sent target-attitude frame (MSG_GUIDANCE_TARGET, hex) and raw RX bytes read by the
  transmitter loop thread; `DetectionWorker` polls it per frame and emits
  `serialTraffic(QString,QString)` (queued) → `SerialPanel::followTraffic`.
- 设置 menu now only holds 串口发送 / CSV 日志 toggles.

