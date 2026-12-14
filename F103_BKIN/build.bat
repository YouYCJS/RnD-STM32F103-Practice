@echo off
rem build: build.bat   /  flash: build.bat flash
set GCC=C:\ST\STM32CubeIDE_2.3.0\STM32CubeIDE\plugins\com.st.stm32cube.ide.mcu.externaltools.gnu-tools-for-stm32.14.3.rel1.win32_1.0.100.202602081740\tools\bin
set CLI=C:\ST\STM32CubeIDE_2.3.0\STM32CubeIDE\plugins\com.st.stm32cube.ide.mcu.externaltools.cubeprogrammer.win32_2.2.600.202608181627\tools\bin\STM32_Programmer_CLI.exe
cd /d %~dp0
"%GCC%\arm-none-eabi-gcc" -mcpu=cortex-m3 -mthumb -O1 -g -Wall -ffunction-sections -fdata-sections main.c startup.c -T f103rb.ld --specs=nano.specs --specs=nosys.specs -Wl,--gc-sections -Wl,-Map=app.map -o app.elf || exit /b 1
"%GCC%\arm-none-eabi-size" app.elf
if "%1"=="flash" "%CLI%" -c port=SWD mode=UR -w app.elf -v -rst
