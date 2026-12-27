@echo off
REM Local 3D Digital Twin Supervisor (USV Sim Lab dist-lab + Rust TCP NDJSON bridge)
REM Double-click this file in Windows Explorer to run outside WorkBuddy's process tree.
title Marine Digital Twin Supervisor - http://127.0.0.1:19080/
cd /d "C:/Users/Administrator/Downloads/openpilot-1.0/marine-autonomy"
echo Starting local lab_autopilot bridge on 19023 and 3D supervisor on 19080 ...
echo Open http://127.0.0.1:19080/  or  http://127.0.0.1:19080/report
echo Close this window to stop both local processes cleanly.
"C:/Users/Administrator/.workbuddy-ai/binaries/node/versions/22.23.4-6/node_modules/bun/bin/bun.exe" "C:/Users/Administrator/Downloads/openpilot-1.0/marine-autonomy/lab/serve_supervisor.ts" --port=19080 --tcp-port=19023
echo Supervisor exited.
pause
