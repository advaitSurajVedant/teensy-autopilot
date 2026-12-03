@echo off
rem Starts Gemini CLI in this project, working on its own from AGENTS.md / AGENT_LOG.md.
rem Run only one agent at a time (they share the Teensy's serial port).
cd /d "%~dp0\..\.."
where gemini >nul 2>nul
if errorlevel 1 (
  echo Gemini CLI not found, installing it with npm...
  call npm install -g @google/gemini-cli
)
echo The first time, Gemini asks you to sign in with Google in the browser.
call gemini --yolo -i "Read AGENTS.md and AGENT_LOG.md in this folder, then continue the plan in AGENTS.md from where AGENT_LOG.md stops. Work on your own until the plan is done or you hit a rule that says to stop; keep AGENT_LOG.md up to date as you go."
pause
