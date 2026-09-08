#pragma once
#include <QColor>
#include <QString>
#include <QtGlobal>

// ============================================================================
// Global color token system — single dark theme (see design-system/MASTER.md)
// Flat, high-contrast, outdoor-flight OSD style. No glow/glass/neon, dark only.
// Every colour used anywhere in the UI MUST be referenced through token::
// (inline setStyleSheet with raw hex values is forbidden — use objectName +
// QSS so colours follow the one theme automatically).
// ============================================================================

namespace token {

// ── Single dark theme — every colour below is dark-only ──────────────

// ── Surfaces ───────────────────────────────────────────────────────────
inline QColor bgMain()          { return QColor("#0A0F14"); }
// Surface used by code-level panels (e.g. the QChart background).
inline QColor bgSurface()       { return QColor("#121A22"); }
inline QColor bgInput()         { return QColor("#1A242E"); }
inline QColor panelBorder()     { return QColor("#2A3642"); }   // hairline only
inline QColor focusRing()       { return QColor("#FFFFFF"); }

// ── Text ───────────────────────────────────────────────────────────────
// All tokens below meet WCAG AA on bgMain (#0A0F14). Data values MUST use
// textPrimary; textTertiary is never used for data.
inline QColor textPrimary()     { return QColor("#FFFFFF"); }   // ~16:1
inline QColor textSecondary()   { return QColor("#C6D0DA"); }   // ~9:1
inline QColor textTertiary()    { return QColor("#93A3B3"); }   // >=5:1

// ── Status — semantic (large fills / chips / dots only) ────────────────
inline QColor statusOk()        { return QColor("#34D399"); }
inline QColor statusWarn()      { return QColor("#FBBF24"); }
inline QColor statusError()     { return QColor("#F87171"); }

// ── Charts (debug view) — muted, not neon ──────────────────────────────
inline QColor chartDistance()   { return QColor("#48A7E8"); }
inline QColor chartGrid()       { return QColor(42,58,72,120); }

// ── Pose 3D view (debug) — flat dark scene ─────────────────────────────
inline QColor poseGridMajor()   { return QColor(58,74,92,150); }
inline QColor poseGridMinor()   { return QColor(58,74,92,70); }
inline QColor poseWallFill()    { return QColor(42,58,76,120); }

//  Axes — distinct hues for readability (debug only, not data text)
inline QColor poseAxisX()       { return QColor("#4FC3E8"); }
inline QColor poseAxisXDim()    { return QColor(79,195,232,60); }
inline QColor poseAxisY()       { return QColor("#3BD58C"); }
inline QColor poseAxisYDim()    { return QColor(59,213,140,60); }
inline QColor poseAxisZ()       { return QColor("#E3ECF6"); }

//  Tags
inline QColor poseTagDetected()     { return QColor("#34D399"); }
inline QColor poseTagDetectedTop()  { return QColor(180,232,208); }
inline QColor poseTagDetectedSide() { return QColor(38,168,114); }
inline QColor poseTagIdleFill()     { return QColor("#101820"); }
inline QColor poseTagIdleBorder()   { return QColor("#33424E"); }

//  Camera frustum
inline QColor poseCameraSolid()    { return QColor("#5AA7C9"); }
inline QColor poseCameraPredict()  { return QColor("#D89A44"); }
inline QColor poseCameraLine()     { return QColor(90,167,201,90); }
inline QColor poseCameraLinePred() { return QColor(216,154,68,90); }
inline QColor poseCameraToOrigin()      { return QColor(90,167,201,70); }
inline QColor poseCameraToOriginPred()  { return QColor(216,154,68,70); }

//  Trail
inline QColor poseTrail()        { return QColor(110,180,220,140); }

//  HUD (QPainter over GL)
inline QColor poseLegendX()      { return QColor("#4FC3E8"); }
inline QColor poseLegendY()      { return QColor("#3BD58C"); }
inline QColor poseLegendZ()      { return QColor("#E3ECF6"); }
inline QColor poseLegendClock()  { return QColor("#B9C7D6"); }
inline QColor poseHudBracket()   { return QColor(79,195,232,60); }
inline QColor poseHudFps()       { return QColor("#C6D0DA"); }

// ── Video ──────────────────────────────────────────────────────────────
inline QColor videoNoSignal()    { return QColor("#060A0E"); }
inline QColor videoLetterbox()   { return QColor("#04070A"); }
inline QColor videoOfflineIcon() { return QColor(92,108,122); }
inline QColor videoOfflineText() { return QColor("#93A3B3"); }

// ── Dialogs — preview placeholders & banners ───────────────────────────
inline QColor previewBg()        { return QColor("#121A22"); }
inline QColor previewBorder()    { return QColor(255,255,255,30); }

// ── Pose 3D background gradient (scene backdrop corners) ───────────────
inline QColor poseBgTopLeft()     { return QColor("#0D141C"); }
inline QColor poseBgTopRight()    { return QColor("#121B25"); }
inline QColor poseBgBottomRight() { return QColor("#0F1720"); }
inline QColor poseBgBottomLeft()  { return QColor("#0B1219"); }
inline QColor poseClearColor()    { return QColor(10,16,22); }

// ── Font stack — cross-platform CJK fallbacks ─────────────────────────
inline const char* fontUi()      { return "Microsoft YaHei UI, Microsoft YaHei, Segoe UI, PingFang SC, sans-serif"; }
inline const char* fontMono()    { return "Consolas, Microsoft YaHei, monospace"; }

// ── DPI-aware icon helper — logical px scaled by device pixel ratio ────
inline int iconSize(qreal dpr, int logical = 16) { return qMax(logical, qRound(logical * dpr)); }

} // namespace token

// ============================================================================
// Theme manager — dark-only. Kept as a thin static so existing callers
// (main_qt, main_window) resolve the active QSS resource.
// ============================================================================

class ThemeManager {
public:
    static const char* activeQssPrefix() { return ":/style/style_dark.qss"; }
};
