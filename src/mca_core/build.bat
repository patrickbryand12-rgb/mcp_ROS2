@echo off
rem Builds motion_interface.exe (no SCANeR) with the Visual Studio 2022 Build Tools.
rem Usage:  build.bat            -> build\motion_interface.exe
rem         build.bat scaner     -> also compile the live SCANeR source (needs the SCANeR 1.9 API)
setlocal
set "VCVARS=C:\Program Files (x86)\Microsoft Visual Studio\2022\BuildTools\VC\Auxiliary\Build\vcvars64.bat"
if not exist "%VCVARS%" set "VCVARS=C:\Program Files\Microsoft Visual Studio\2022\Community\VC\Auxiliary\Build\vcvars64.bat"
if not exist "%VCVARS%" ( echo Visual Studio 2022 build tools not found & exit /b 1 )
call "%VCVARS%" >nul || exit /b 1

cd /d "%~dp0"
if not exist build mkdir build

set "DEFS="
set "INCS=/Iinclude"
set "LIBS="
if /i "%1"=="scaner" (
  set "DEFS=/DMCA_WITH_SCANER"
  set "SCANER=C:\OKTAL\SCANeRstudio_1.9\APIs"
  set "INCS=%INCS% /I%SCANER%\include /I%SCANER%\include\ScanerAPI"
  set "LIBS=/link /LIBPATH:%SCANER%\lib\x64\vs2013 SCANeR_API_C.lib"
)

cl /nologo /EHsc /O2 /std:c++17 /W3 %DEFS% %INCS% /Fo:build\ /Fe:build\motion_interface.exe ^
   apps\motion_interface.cpp src\mca.cpp src\filter.cpp src\optimizer.cpp src\config.cpp ^
   src\io\sources.cpp src\io\sinks.cpp src\io\scaner_source.cpp %LIBS%
if errorlevel 1 exit /b 1
copy /y build\motion_interface.exe "build\Motion Interface.exe" >nul
echo.
echo built build\motion_interface.exe
echo and a copy named "Motion Interface.exe" - the SimTools plugin detects the program by this name

