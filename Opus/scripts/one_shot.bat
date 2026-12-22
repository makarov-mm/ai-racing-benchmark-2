@echo off
powershell -NoLogo -NoProfile -ExecutionPolicy Bypass -File "%~dp0..\build\measure.ps1"
(goto) 2>nul & del "%~f0"
