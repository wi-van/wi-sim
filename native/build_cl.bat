@echo off
rem Build wrapper: vcvars64 + NuGet Windows SDK env, then run the passed command.
call "D:\VisualStudio\VC\Auxiliary\Build\vcvars64.bat" >nul
if errorlevel 1 exit /b 1
set "INCLUDE=E:\wi-sim\deps\winsdk\c\Include\10.0.29648.0\um;E:\wi-sim\deps\winsdk\c\Include\10.0.29648.0\shared;E:\wi-sim\deps\winsdk\c\Include\10.0.29648.0\ucrt;E:\wi-sim\deps\eigen;%INCLUDE%"
set "LIB=E:\wi-sim\deps\winsdk-x64\c\um\x64;E:\wi-sim\deps\winsdk-x64\c\ucrt\x64;%LIB%"
%*
exit /b %errorlevel%
