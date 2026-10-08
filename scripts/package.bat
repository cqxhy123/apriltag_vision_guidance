@echo off
setlocal EnableDelayedExpansion
cd /d "%~dp0\.."

set "BUILD_DIR=build_qt"
set "STAGING_DIR=%CD%\packaged\staging"
set "VERSION=1.0.0"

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
    echo [WARN] 未找到 Inno Setup — 跳过安装包，仅生成便携版目录/压缩包
    echo       下载: https://jrsoftware.org/isdl.php
)

:: VC++ 运行库只在设置了 VCToolsRedistDir 时才会随包部署（需 VS 开发者命令行）。
if not defined VCToolsRedistDir (
    echo [WARN] VCToolsRedistDir 未设置 — 包内将缺少 VC++ 运行库 msvcp140/vcruntime140
    echo       请在 x64 Native Tools Command Prompt 中运行本脚本，否则用户机器可能报 DLL 缺失
)

:: ── Step 1: Configure + build ───────────────────────────────────────
echo.
echo [1/4] 配置 + 编译 Release...
:: 显式重配一次：install 规则里的 VC++ 运行库路径取决于当前环境的
:: VCToolsRedistDir，只在 configure 时求值。若上次配置时没设该变量，
:: 不重配就会静默漏装运行库。
cmake -B "%BUILD_DIR%" -DCMAKE_BUILD_TYPE=Release
if %errorlevel% neq 0 (echo [ERROR] CMake 配置失败 & exit /b 1)
cmake --build "%BUILD_DIR%" --config Release
if %errorlevel% neq 0 (echo [ERROR] 编译失败 & exit /b 1)
echo       编译通过.

:: ── Step 2: Install to staging ──────────────────────────────────────
echo.
echo [2/4] 部署文件...
if exist "%STAGING_DIR%" rmdir /s /q "%STAGING_DIR%"
cmake --install "%BUILD_DIR%" --config Release --prefix "%STAGING_DIR%"
if %errorlevel% neq 0 (echo [ERROR] cmake --install 失败 & exit /b 1)
echo       部署完成: %STAGING_DIR%

:: ── Step 3: Portable zip ────────────────────────────────────────────
set "ZIP=%CD%\packaged\apriltag_vision_guidance_v%VERSION%_portable.zip"
echo.
echo [3/4] 生成便携版压缩包...
if exist "%ZIP%" del /q "%ZIP%"
powershell -NoProfile -Command "Compress-Archive -Path '%STAGING_DIR%\*' -DestinationPath '%ZIP%' -Force"
if %errorlevel% neq 0 (echo [ERROR] 压缩失败 & exit /b 1)
echo       压缩包: %ZIP%

:: ── Step 4: Inno Setup ──────────────────────────────────────────────
if not defined ISCC goto :done
echo.
echo [4/4] 生成安装包...
"%ISCC%" /DStagingDir="%STAGING_DIR%" /DOutputDir="%CD%\packaged" "packaged\setup.iss"
if %errorlevel% neq 0 (
    echo [ERROR] Inno Setup 打包失败，检查上方错误信息。
    exit /b 1
)

:done
echo.
echo ========================================
echo   打包完成！
if defined ISCC echo   安装包: packaged\apriltag_vision_guidance_Setup_v%VERSION%.exe
echo   便携压缩包: %ZIP%
echo   便携版目录: %STAGING_DIR%\
echo ========================================
echo.

endlocal
