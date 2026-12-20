@echo off
cd /d "%~dp0"
echo ==================================================
echo   Saving Robot v1 to GitHub
echo ==================================================
git --version >nul 2>&1 || (echo Git was not found. & pause & exit /b 1)
echo Copying the final course documents into docs\v1-submission ...
if not exist "docs\v1-submission" mkdir "docs\v1-submission"
copy /Y "..\Submissions\*.pdf" "docs\v1-submission\" >nul
copy /Y "..\Submissions\Decentralized Multi-Robot Path Planning (final).pptx" "docs\v1-submission\" >nul
echo. > release_v1_log.txt
git add -A >> release_v1_log.txt 2>&1
git commit -m "Robot v1 (firmware v3.11-route): goal and route missions, auto return home, dashboard, OTA, brain bridge, final tests and course documents" >> release_v1_log.txt 2>&1
git tag -a robot-v1.0 -m "Robot v1: first complete robot, firmware v3.11-route (SE-331 final, 15 Dec 2026)" >> release_v1_log.txt 2>&1
git branch -f robot-v1 HEAD >> release_v1_log.txt 2>&1
echo Uploading to GitHub (a GitHub sign-in window may open) ...
git push origin main >> release_v1_log.txt 2>&1
git push origin robot-v1.0 >> release_v1_log.txt 2>&1
git push origin robot-v1 >> release_v1_log.txt 2>&1
git log --oneline -3 >> release_v1_log.txt 2>&1
git status --short >> release_v1_log.txt 2>&1
type release_v1_log.txt
echo.
echo Done. Tell Claude "done".
pause
