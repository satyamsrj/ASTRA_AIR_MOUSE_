@echo off
setlocal
set "APP_DIR=%~dp0"
if exist "%APP_DIR%dist\win-unpacked\OffGrid GCS.exe" (
    start "" "%APP_DIR%dist\win-unpacked\OffGrid GCS.exe"
) else (
    cd /d "%APP_DIR%desktop"
    npm run dev
)
