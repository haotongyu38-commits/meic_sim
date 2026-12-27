@echo off
setlocal EnableExtensions DisableDelayedExpansion
"%SystemRoot%\System32\chcp.com" 65001 >nul
pushd "%~dp0" 2>nul || (
    echo 无法进入程序所在目录。请在本机文件夹中完整解压后重试。
    goto :report
)

if not exist "server.py" goto :missing
if not exist "dist\index.html" goto :missing
if not exist "dist\assets\index-*.js" goto :missing
if not exist "dist\assets\index-*.css" goto :missing
if not exist "dist\assets\garage-*.js" goto :missing
if not exist "dist\step-worker.js" goto :missing
if not exist "dist\cad\occt-import-js.js" goto :missing
if not exist "dist\cad\occt-import-js.wasm" goto :missing

rem Search PATH only. Skip the Store aliases that can open a download prompt.
for /f "delims=" %%P in ('%SystemRoot%\System32\where.exe $PATH:py.exe 2^>nul') do (
    if /i not "%%~dpP"=="%LOCALAPPDATA%\Microsoft\WindowsApps\" (
        "%%P" -3 -I -X utf8 -c "import sys; sys.exit(sys.version_info < (3,8))" >nul 2>&1
        if not errorlevel 1 (
            set "runtime=%%P"
            set "args=-3"
            goto :run
        )
    )
)
for /f "delims=" %%P in ('%SystemRoot%\System32\where.exe $PATH:python.exe 2^>nul') do (
    if /i not "%%~dpP"=="%LOCALAPPDATA%\Microsoft\WindowsApps\" (
        "%%P" -I -X utf8 -c "import sys; sys.exit(sys.version_info < (3,8))" >nul 2>&1
        if not errorlevel 1 (
            set "runtime=%%P"
            set "args="
            goto :run
        )
    )
)
echo 未找到可用的 Python 3.8 或更高版本，无法启动 SOLIDWORKS 本地导入服务。
goto :offline

:run
echo 正在启动女娲补天模拟器。服务运行时请保留此窗口。
"%runtime%" %args% -I -X utf8 "server.py"
if "%errorlevel%"=="0" goto :done
echo 本地服务启动失败，错误代码为 %errorlevel%。具体原因请看上方提示。
goto :offline

:missing
echo 未找到 server.py 或 dist 下的网页文件。请先完整解压，再从解压后的目录启动。

:offline
if not exist "Nuwa-R1.html" goto :missingHtml
echo 将在默认浏览器中打开免安装版。直接双击 Nuwa-R1.html 也可进入比赛。
start "" "%CD%\Nuwa-R1.html" || goto :browserError
"%SystemRoot%\System32\timeout.exe" /t 5 >nul 2>&1

:done
popd
exit /b 0

:browserError
echo 浏览器未能自动打开，请用 Edge 或 Chrome 打开 Nuwa-R1.html。
goto :failed

:missingHtml
echo 同一目录中也没有 Nuwa-R1.html。请重新解压完整包，或下载免安装分享版。

:failed
popd
:report
echo 若仍无法启动，请截图此窗口中的全部提示。
pause
exit /b 1
