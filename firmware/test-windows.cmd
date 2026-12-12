@echo off
setlocal
if "%~1"=="" (
  echo Usage: firmware\test-windows.cmd C:\path\to\python.exe
  exit /b 2
)
set "PYTHON=%~1"
pushd "%~dp0.."
where cl >nul 2>nul
if errorlevel 1 (
  for /f "usebackq delims=" %%I in (`"%ProgramFiles(x86)%\Microsoft Visual Studio\Installer\vswhere.exe" -latest -requires Microsoft.VisualStudio.Component.VC.Tools.x86.x64 -property installationPath`) do call "%%I\VC\Auxiliary\Build\vcvars64.bat"
)
if not exist build mkdir build

cl /nologo /std:c++17 /EHsc /O2 /W4 /Isrc /Fobuild\ /Febuild\motor-sim.exe src\main.cpp src\motors.cpp src\simulation.cpp src\transport.cpp
if errorlevel 1 exit /b 1
cl /nologo /std:c++17 /EHsc /O2 /W4 /Isrc /Fobuild\ /Febuild\core-test.exe tests\core_test.cpp src\motors.cpp src\simulation.cpp src\transport.cpp
if errorlevel 1 exit /b 1
build\core-test.exe
if errorlevel 1 exit /b 1
cl /nologo /std:c++17 /EHsc /O2 /W4 /Isrc /Ifirmware /Fobuild\ /Febuild\firmware-test.exe tests\firmware_test.cpp src\transport.cpp firmware\control_loop.cpp
if errorlevel 1 exit /b 1
build\firmware-test.exe
if errorlevel 1 exit /b 1
set "MOTOR_SIM_BINARY=%CD%\build\motor-sim.exe"
"%PYTHON%" -m unittest discover -s tests -v
exit /b %ERRORLEVEL%
