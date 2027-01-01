@echo off
setlocal
cd /d "%~dp0"
if exist "%USERPROFILE%\.jdks\ms-21.0.10\bin\java.exe" set "JAVA_HOME=%USERPROFILE%\.jdks\ms-21.0.10"
call gradlew.bat --offline runClient
if errorlevel 1 pause
