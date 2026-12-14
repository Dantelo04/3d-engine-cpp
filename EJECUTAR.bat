@echo off
REM ==========================================================================
REM  Motor de Fisicas 3D + Ray Tracing  -  Instalar, compilar y ejecutar
REM  Doble clic en este archivo. La primera vez puede tardar (instala
REM  herramientas). Las siguientes veces abre el programa en segundos.
REM ==========================================================================
setlocal EnableExtensions
cd /d "%~dp0"
title Motor de Fisicas RT

set "EXE=build\Release\MotorFisicasRT.exe"
set "VSWHERE=%ProgramFiles(x86)%\Microsoft Visual Studio\Installer\vswhere.exe"
set "CMAKE_DIR=%ProgramFiles%\CMake\bin"

echo.
echo  ==== Motor de Fisicas 3D + Ray Tracing ====
echo.

REM ---------- 0) Comprobar que el ZIP esta descomprimido ----------
if exist "CMakeLists.txt" if exist "src\main.cpp" goto files_ok
echo  ************************************************************
echo   FALTAN LOS ARCHIVOS DEL PROYECTO.
echo.
echo   Parece que abriste este archivo DENTRO del ZIP sin descomprimirlo.
echo   Windows solo copia este .bat a una carpeta temporal y el resto
echo   del proyecto no esta ahi.
echo.
echo   Solucion:
echo    1. Cierra esta ventana.
echo    2. Clic derecho sobre el ZIP descargado - "Extraer todo..." - Extraer.
echo    3. Entra a la carpeta extraida y haz doble clic en EJECUTAR.bat
echo  ************************************************************
echo.
echo   Carpeta actual: %CD%
pause
exit /b 1
:files_ok

REM ---------- 1) CMake ----------
where cmake >nul 2>nul
if not errorlevel 1 goto have_cmake
if exist "%CMAKE_DIR%\cmake.exe" goto add_cmake_path
echo [1/4] CMake no esta instalado. Instalando con winget...
call :need_winget || goto fail
winget install --id Kitware.CMake -e --silent --accept-source-agreements --accept-package-agreements
if not exist "%CMAKE_DIR%\cmake.exe" (
    echo No se pudo instalar CMake automaticamente.
    echo Descargalo de https://cmake.org/download/ y vuelve a ejecutar este archivo.
    goto fail
)
:add_cmake_path
set "PATH=%CMAKE_DIR%;%PATH%"
:have_cmake
echo [1/4] CMake OK

REM ---------- 2) Compilador de C++ (Visual Studio Build Tools) ----------
set "VSPATH="
if exist "%VSWHERE%" call :find_vs
if defined VSPATH goto have_vs
echo [2/4] No se encontro el compilador de C++ de Microsoft.
echo       Se instalara "Visual Studio Build Tools 2022" (gratis, ~3 GB, 10-20 minutos).
echo       Acepta el aviso de permisos de Windows si aparece.
call :need_winget || goto fail
winget install --id Microsoft.VisualStudio.2022.BuildTools -e --accept-source-agreements --accept-package-agreements --override "--wait --passive --norestart --add Microsoft.VisualStudio.Workload.VCTools --includeRecommended"
if exist "%VSWHERE%" call :find_vs
if not defined VSPATH (
    echo.
    echo No se pudo instalar el compilador automaticamente.
    echo Instala "Build Tools para Visual Studio 2022" desde:
    echo    https://visualstudio.microsoft.com/es/downloads/
    echo marcando "Desarrollo para el escritorio con C++", y vuelve a ejecutar este archivo.
    goto fail
)
:have_vs
echo [2/4] Compilador C++ OK

REM ---------- 3) Configurar y compilar ----------
echo [3/4] Compilando (la primera vez descarga GLFW y tarda 1-2 minutos)...
if not exist "build\CMakeCache.txt" (
    cmake -S . -B build -A x64
    if errorlevel 1 goto fail
)
cmake --build build --config Release --parallel
if errorlevel 1 goto fail
if not exist "%EXE%" goto fail
echo [3/4] Compilacion OK

REM ---------- 4) Ejecutar ----------
echo [4/4] Abriendo el programa... (cierra la ventana o pulsa Alt+F4 para salir)
echo.
"%EXE%" %*
echo.
echo Programa cerrado.
pause
exit /b 0

:find_vs
for /f "usebackq tokens=*" %%i in (`"%VSWHERE%" -latest -products * -requires Microsoft.VisualStudio.Component.VC.Tools.x86.x64 -property installationPath`) do set "VSPATH=%%i"
exit /b 0

:need_winget
where winget >nul 2>nul
if not errorlevel 1 exit /b 0
echo.
echo No se encontro "winget" (Instalador de aplicaciones de Windows).
echo Instala "App Installer" desde Microsoft Store, o instala manualmente:
echo   - CMake: https://cmake.org/download/
echo   - Build Tools para Visual Studio 2022 (con "Desarrollo para el escritorio con C++"):
echo     https://visualstudio.microsoft.com/es/downloads/
exit /b 1

:fail
echo.
echo ************************************************************
echo  Algo fallo. Lee el mensaje de arriba. Si necesitas ayuda,
echo  copia el texto de esta ventana.
echo ************************************************************
pause
exit /b 1
