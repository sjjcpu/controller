@echo off
rem 清掉所有残留的 openocd / gdb，释放 3333 4444 6666
taskkill /F /IM openocd.exe >nul 2>&1
taskkill /F /IM arm-none-eabi-gdb.exe >nul 2>&1
taskkill /F /IM ST-LINK_gdbserver.exe >nul 2>&1
echo.
echo 已清理，端口状态：
netstat -ano | findstr ":3333 :4444 :6666" || echo   全部空闲
echo.
timeout /t 2 >nul