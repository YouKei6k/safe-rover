@echo off
rem Copied elsewhere (e.g. Desktop)? Set this to your admin_pc folder.
set "ADMIN_DIR=C:\Users\COMPUTER\safe-rover\admin_pc"
if exist "%~dp0package.json" set "ADMIN_DIR=%~dp0"
cd /d "%ADMIN_DIR%" || (echo admin_pc folder not found: %ADMIN_DIR% & pause & exit /b 1)
if not exist node_modules\.bin\vite.cmd call npm.cmd install
start "SAFE ROVER server" /min cmd /c "npm.cmd run dev"
timeout /t 3 /nobreak >nul
start "" chrome --app=http://127.0.0.1:5173