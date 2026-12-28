@echo off
cd /d "%~dp0"
rem Newer Python versions may be installed too, so ask for a supported one by number.
for %%V in (3.13 3.14 3.12 3.11 3.10) do (
  py -%%V -c "import sys" >nul 2>nul && (
    echo Using Python %%V
    py -%%V start.py %*
    goto done
  )
)
python -c "import sys; sys.exit(not (3,10) <= sys.version_info[:2] <= (3,14))" >nul 2>nul && (
  python start.py %*
  goto done
)
echo.
echo No compatible Python was found. This app needs Python 3.10 to 3.14, 64-bit.
echo Newer versions such as 3.15 do not work yet, but they can stay installed.
echo.
echo Install Python 3.14 with this link, then start this file again:
echo https://www.python.org/ftp/python/3.14.11/python-3.14.11-amd64.exe
echo.
pause
exit /b 1

:done
if errorlevel 1 pause
