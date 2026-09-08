@echo off
setlocal EnableDelayedExpansion
cd /d "%~dp0\.."

set "BUILD_DIR=build_qt"
set "STAGING_DIR=%CD%\packaged\staging"
set "VERSION=2.0"

echo.
echo ========================================
echo   apriltag_vision_guidance 打包工具 v%VERSION%
echo ========================================
echo.

:: ── Find ISCC.exe ───────────────────────────────────────────────────
set "ISCC="
where ISCC.exe >nul 2>&1 && for /f "delims=" %%i in ('where ISCC.exe') do set "ISCC=%%i"
if not defined ISCC (
    for %%d in (
        "E:\SoftWare\Inno Setup 6"
        "C:\Program Files (x86)\Inno Setup 6"
        "C:\Program Files\Inno Setup 6"
        "D:\Program Files (x86)\Inno Setup 6"
        "E:\Program Files (x86)\Inno Setup 6"
    ) do if exist "%%~d\ISCC.exe" set "ISCC=%%~d\ISCC.exe"
)

if defined ISCC (
    echo [OK]  Inno Setup: !ISCC!
) else (
    echo [WARN] 未找到 Inno Setup — 仅生成便携版目录
    echo       下载: https://jrsoftware.org/isdl.php
)

:: ── Step 1: Build ───────────────────────────────────────────────────
echo.
echo [1/3] 编译 Release...
cmake --build "%BUILD_DIR%" --config Release
if %errorlevel% neq 0 (echo [ERROR] 编译失败 & exit /b 1)
echo       编译通过.

:: ── Step 2: Install to staging ──────────────────────────────────────
echo.
echo [2/3] 部署文件...
if exist "%STAGING_DIR%" rmdir /s /q "%STAGING_DIR%"
cmake --install "%BUILD_DIR%" --config Release --prefix "%STAGING_DIR%"
if %errorlevel% neq 0 (echo [ERROR] cmake --install 失败 & exit /b 1)
echo       部署完成: %STAGING_DIR%

:: ── Step 3: Inno Setup ──────────────────────────────────────────────
if not defined ISCC goto :done
echo.
echo [3/3] 生成安装包...
"%ISCC%" "packaged\setup.iss"
if %errorlevel% neq 0 (
    echo [ERROR] Inno Setup 打包失败，检查上方错误信息。
    exit /b 1
)

:done
echo.
echo ========================================
echo   打包完成！
if defined ISCC echo   安装包: packaged\apriltag_vision_guidance_Setup_v%VERSION%.exe
echo   便携版: %STAGING_DIR%\
echo ========================================
echo.

endlocal
