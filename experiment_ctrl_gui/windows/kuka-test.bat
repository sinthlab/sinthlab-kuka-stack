@echo off
rem Double-click on the rig: update ~/lbr-test-full (zach_testing), rebuild, start the test dashboard on http://localhost:8081
rem Install: README, "Rig shortcuts". Add -d <distro> after wsl.exe if WSL has more than one distro (wsl -l -v).
wsl.exe -- bash -lc "~/bin/kuka test"
pause
