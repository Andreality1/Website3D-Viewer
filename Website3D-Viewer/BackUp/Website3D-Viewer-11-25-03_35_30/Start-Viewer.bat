@echo off
rem Starts the surface test website and opens it in your browser.
rem Double-click this file. Close the window to stop the website.
cd /d "%~dp0"

where dotnet >nul 2>nul
if errorlevel 1 goto nodotnet

rem The code panel shows the website's copies of the Unity scripts (UnityCopy), copied again every time.
set SRC=UnityCopy
if not exist wwwroot\code mkdir wwwroot\code
copy /Y "%SRC%\Surface_3D_NURBS_22.cs" wwwroot\code\ >nul
if errorlevel 1 goto copyfailed
copy /Y "%SRC%\PanelNet.cs" wwwroot\code\ >nul
if errorlevel 1 goto copyfailed
copy /Y "%SRC%\ControlMeshFile.cs" wwwroot\code\ >nul
if errorlevel 1 goto copyfailed
copy /Y "%SRC%\ControlMeshImporter.cs" wwwroot\code\ >nul
if errorlevel 1 goto copyfailed
copy /Y "%SRC%\ShapeGridImporter.cs" wwwroot\code\ >nul
if errorlevel 1 goto copyfailed
copy /Y "%SRC%\Surface_3D_NURBS_22_Editor.cs.txt" "wwwroot\code\Surface_3D_NURBS_22_Editor.cs" >nul
if errorlevel 1 goto copyfailed
copy /Y "ViewerData.cs" wwwroot\code\ >nul
if errorlevel 1 goto copyfailed
copy /Y "G2Solver.cs" wwwroot\code\ >nul
if errorlevel 1 goto copyfailed
copy /Y "Remesh.cs" wwwroot\code\ >nul
if errorlevel 1 goto copyfailed
copy /Y "wwwroot\js\viewer.js" wwwroot\code\ >nul
if errorlevel 1 goto copyfailed

echo Building the website...
dotnet build -c Release
if errorlevel 1 goto failed

rem Opens the browser a few seconds after the server starts. Set NO_BROWSER=1 to skip this.
if not "%NO_BROWSER%"=="1" start "" cmd /c "ping -n 6 127.0.0.1 >nul & start http://localhost:5080"

echo.
echo The website runs at http://localhost:5080  (close this window to stop it)
dotnet run -c Release --no-build --urls http://localhost:5080
goto end

:nodotnet
echo The .NET 8 SDK was not found. Install it from https://dotnet.microsoft.com/download and run this file again.
goto end

:copyfailed
echo A file could not be copied into wwwroot\code. Check that the UnityCopy folder holds all of its files.
goto end

:failed
echo The build failed. The messages above say what is wrong.

:end
pause
