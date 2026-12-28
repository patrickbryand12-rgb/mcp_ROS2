@echo off
rem Builds and runs all tests:
rem   1. unit tests of the building blocks
rem   2. the ORIGINAL algorithm (Motion Interface.cpp 1.9, SCANeR replaced by a stub, original
rem      Simulink-generated Filters.cpp compiled with MATLAB's own headers) is run on
rem      deterministic signals, and the modular core must reproduce its output.
rem MATLAB headers: set MATLAB_INC if MATLAB is not R2026a in the default place.
setlocal
set "VCVARS=C:\Program Files (x86)\Microsoft Visual Studio\2022\BuildTools\VC\Auxiliary\Build\vcvars64.bat"
if not exist "%VCVARS%" set "VCVARS=C:\Program Files\Microsoft Visual Studio\2022\Community\VC\Auxiliary\Build\vcvars64.bat"
call "%VCVARS%" >nul || exit /b 1
if "%MATLAB_INC%"=="" set "MATLAB_INC=C:\Program Files\MATLAB\R2026a\simulink\include"

cd /d "%~dp0.."
set "T=tests\build"
if not exist %T% mkdir %T%
set "CORE=src\mca.cpp src\filter.cpp src\optimizer.cpp src\config.cpp src\io\sources.cpp src\io\sinks.cpp src\io\scaner_source.cpp"
set "CFG=config\mca_config_from_v1.9_folder.txt"
set "FINALCFG=config\mca_config_final_optimization.txt"
set FAIL=0

echo === build unit + equivalence tests
cl /nologo /EHsc /O2 /std:c++17 /W3 /Iinclude /Itests "/DTEST_CONFIG_PATH=\"%CFG:\=/%\"" "/DFINAL_CONFIG_PATH=\"%FINALCFG:\=/%\"" /Fo:%T%\ /Fe:%T%\test_unit.exe tests\test_unit.cpp %CORE% >%T%\build_unit.log || ( type %T%\build_unit.log & exit /b 1 )
cl /nologo /EHsc /O2 /std:c++17 /W3 /Iinclude /Itests /Fo:%T%\ /Fe:%T%\test_equivalence.exe tests\test_equivalence.cpp %CORE% >%T%\build_equiv.log || ( type %T%\build_equiv.log & exit /b 1 )

echo === build legacy reference (original 1.9 algorithm + original generated filters)
powershell -NoProfile -ExecutionPolicy Bypass -File tests\legacy\make_legacy_reference.ps1 -Out %T%\legacy_reference.cpp || exit /b 1
cl /nologo /EHsc /O2 /std:c++17 /W0 /Itests\legacy /Itests\legacy\generated "/I%MATLAB_INC%" /Fo:%T%\ /Fe:%T%\legacy_reference.exe %T%\legacy_reference.cpp tests\legacy\generated\Filters.cpp >%T%\build_legacy.log || ( type %T%\build_legacy.log & exit /b 1 )

echo.
echo === unit tests
%T%\test_unit.exe || set FAIL=1

echo.
echo === equivalence: modular core vs original algorithm
rem the legacy program reads this file name from its working directory
if not exist %T%\work mkdir %T%\work
set "EXE=%CD%\%T%\legacy_reference.exe"
rem the final optimisation parameters of the thesis (angle input)
for %%S in (0.05 1 10 40 200) do ( for %%K in (0 37) do call :compare %FINALCFG% %%S %%K )
rem config found in the 1.9 folder (older tuning), angle input
for %%S in (0.05 1 10 40 200) do ( for %%K in (0 37) do call :compare %CFG% %%S %%K )
rem integrator input mode (usingAngularPositionInput = 0)
for %%S in (1 10 60) do call :compare tests\configs\cfg_integrator_mode.txt %%S 37
rem boundary smoothing off + lower software bounds: reaches yaw case 2 and the adaptive filters
for %%S in (5 40 200) do call :compare tests\configs\cfg_no_smoothing_low_softbounds.txt %%S 37
echo.
echo === equivalence with exact decimal numbers in the config (expect tiny differences, still within 1e-12)
copy /y %CFG% %T%\work\ConfigurationMotionInterfaceSoftware2.txt >nul
pushd %T%\work
"%EXE%" --scale 1 --iters 3000 --skip 0 --out legacy_exact.tsv >nul 2>&1
popd
%T%\test_equivalence.exe %CFG% %T%\work\legacy_exact.tsv 1 3000 0 exact || set FAIL=1

echo.
echo === filter vs original generated Filters.cpp
cl /nologo /EHsc /O2 /std:c++17 /W0 /Iinclude /Itests\legacy\generated "/I%MATLAB_INC%" /Fo:%T%\ /Fe:%T%\test_filter.exe tests\test_filter_vs_generated.cpp src\filter.cpp tests\legacy\generated\Filters.cpp >%T%\build_filter.log || ( type %T%\build_filter.log & exit /b 1 )
%T%\test_filter.exe || set FAIL=1

echo.
if "%FAIL%"=="0" ( echo ALL TESTS PASSED ) else ( echo SOME TESTS FAILED & exit /b 1 )
exit /b 0

:compare
rem %1 = config file, %2 = amplitude scale, %3 = skip_every
copy /y %1 %T%\work\ConfigurationMotionInterfaceSoftware2.txt >nul
pushd %T%\work
"%EXE%" --scale %2 --iters 3000 --skip %3 --out legacy_cmp.tsv >nul 2>&1
popd
echo %~nx1:
%T%\test_equivalence.exe %1 %T%\work\legacy_cmp.tsv %2 3000 %3 || set FAIL=1
exit /b 0



