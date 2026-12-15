@echo off
chcp 65001 >nul
cd /d "%~dp0"
"C:\Espressif\tools\python\v6.1\venv\Scripts\python.exe" capturar_datos.py COM7
if errorlevel 1 (
    pause
    exit /b 1
)
python graficar_datos.py
set /p TRIAL=<.last_trial
if exist "%TRIAL%.png" start "" "%TRIAL%.png"
echo.
echo Guardado como %TRIAL%.csv y %TRIAL%.png (sin sobrescribir pruebas anteriores).
echo Puedes volver a ejecutar este archivo para grabar otra prueba, o decirme "ya tengo las 3" en el chat.
pause
