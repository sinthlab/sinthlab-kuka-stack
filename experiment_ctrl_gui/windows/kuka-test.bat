@echo off
rem Double-click on the rig: asks for a branch (Enter = the one ~/lbr-test-full has), updates it, rebuilds, starts the test dashboard on http://localhost:8081
rem Install: README, "Rig shortcuts". Add -d <distro> after wsl.exe if WSL has more than one distro (wsl -l -v).
set "BRANCH="
set /p BRANCH=Branch to test (Enter = the one last tested): 
wsl.exe -- bash -lc "~/bin/kuka test %BRANCH%"
pause
