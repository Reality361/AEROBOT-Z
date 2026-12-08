@echo off
setlocal
pushd "%~dp0" || exit /b 1

where cmake >nul 2>&1
if errorlevel 1 (
    echo CMake 3.21 or later must be on PATH.
    goto :failed
)

if not defined VCPKG_ROOT (
    echo Set VCPKG_ROOT to the folder containing vcpkg before running this script.
    goto :failed
)
if not exist "%VCPKG_ROOT%\scripts\buildsystems\vcpkg.cmake" (
    echo VCPKG_ROOT does not point to a vcpkg installation.
    goto :failed
)

cmake -S . -B build -G "Visual Studio 17 2022" -A x64 ^
    "-DCMAKE_TOOLCHAIN_FILE=%VCPKG_ROOT%/scripts/buildsystems/vcpkg.cmake" ^
    -DVCPKG_TARGET_TRIPLET=x64-windows
if errorlevel 1 goto :failed

cmake --build build --config Release
if errorlevel 1 goto :failed

pushd build || goto :failed
".\Release\aerobot_z_test.exe"
set "simulation_status=%errorlevel%"
popd
if not "%simulation_status%"=="0" goto :failed

popd
exit /b 0

:failed
echo Build or launch failed. See the output above.
popd
exit /b 1
