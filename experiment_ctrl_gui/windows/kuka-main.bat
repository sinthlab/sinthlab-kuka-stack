@echo off
rem Double-click on the rig: update ~/lbr-stack (main), rebuild, start the dashboard on http://localhost:8080
rem Install: README, "Rig shortcuts". Add -d <distro> after wsl.exe if WSL has more than one distro (wsl -l -v).
wsl.exe -- bash -lc "~/bin/kuka main"
pause
