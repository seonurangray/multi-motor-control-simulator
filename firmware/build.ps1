param(
    [Parameter(Mandatory)][string]$CubeG4,
    [Parameter(Mandatory)][string]$Toolchain,
    [string]$OutputDir = 'build/stm32',
    [string]$CommissioningHeader
)

$ErrorActionPreference = 'Stop'
$root = Split-Path -Parent $PSScriptRoot
$CubeG4 = (Resolve-Path -LiteralPath $CubeG4).Path
$Toolchain = (Resolve-Path -LiteralPath $Toolchain).Path
$OutputDir = $ExecutionContext.SessionState.Path.GetUnresolvedProviderPathFromPSPath($OutputDir)
if ($CommissioningHeader) {
    $commissioningPath = (Resolve-Path -LiteralPath $CommissioningHeader).Path.Replace('\', '/')
}
New-Item -ItemType Directory -Path $OutputDir -Force | Out-Null

$gcc = Join-Path $Toolchain 'arm-none-eabi-gcc.exe'
$gxx = Join-Path $Toolchain 'arm-none-eabi-g++.exe'
$objcopy = Join-Path $Toolchain 'arm-none-eabi-objcopy.exe'
$size = Join-Path $Toolchain 'arm-none-eabi-size.exe'
$device = Join-Path $CubeG4 'Drivers/CMSIS/Device/ST/STM32G4xx'
$hal = Join-Path $CubeG4 'Drivers/STM32G4xx_HAL_Driver'
$rtos = Join-Path $CubeG4 'Middlewares/Third_Party/FreeRTOS/Source'
$port = Join-Path $rtos 'portable/GCC/ARM_CM4F'
$linker = Join-Path $CubeG4 'Projects/NUCLEO-G431RB/Applications/FreeRTOS/FreeRTOS_Queues/STM32CubeIDE/STM32G431RBTX_FLASH.ld'

function Invoke-Checked([string]$Program, [string[]]$Arguments) {
    & $Program @Arguments
    if ($LASTEXITCODE -ne 0) { throw "$Program exited with code $LASTEXITCODE" }
}

Invoke-Checked $gcc @('--version')
Write-Host 'Target: NUCLEO-G431RB | STM32G431RB | Cortex-M4F | FreeRTOS'
$cpu = @('-mcpu=cortex-m4', '-mthumb', '-mfpu=fpv4-sp-d16', '-mfloat-abi=hard')
$common = $cpu + @('-Os', '-g3', '-ffunction-sections', '-fdata-sections', '-DSTM32G431xx', '-DUSE_HAL_DRIVER')
$includes = @(
    "$root/src", "$PSScriptRoot", "$PSScriptRoot/board", "$device/Include",
    "$CubeG4/Drivers/CMSIS/Core/Include", "$hal/Inc", "$rtos/include", $port
) | ForEach-Object { "-I$_" }
$common += $includes
if ($commissioningPath) {
    # Supplying an absolute include macro through Windows native argument parsing is fragile.
    # Generate a local wrapper whose include resolves to the caller's immutable calibration file.
    $wrapper = Join-Path $OutputDir 'board_profile_override.h'
    [IO.File]::WriteAllText($wrapper, '#define MOTOR_COMMISSIONING_HEADER "' + $commissioningPath + '"' + [Environment]::NewLine)
    $common += @('-include', $wrapper)
}

$sources = @(
    "$PSScriptRoot/main.cpp", "$PSScriptRoot/control_loop.cpp", "$PSScriptRoot/board/io.cpp",
    "$PSScriptRoot/board/communication.cpp",
    "$device/Source/Templates/system_stm32g4xx.c",
    "$device/Source/Templates/gcc/startup_stm32g431xx.s",
    "$rtos/tasks.c", "$rtos/list.c", "$port/port.c"
)
$halSources = @(
    'hal', 'hal_adc', 'hal_adc_ex', 'hal_cortex', 'hal_dma', 'hal_dma_ex',
    'hal_fdcan', 'hal_flash', 'hal_flash_ex', 'hal_gpio', 'hal_pwr', 'hal_pwr_ex',
    'hal_rcc', 'hal_rcc_ex', 'hal_tim', 'hal_tim_ex', 'hal_uart', 'hal_uart_ex'
)
$sources += $halSources | ForEach-Object { "$hal/Src/stm32g4xx_$_.c" }

$objects = foreach ($source in $sources) {
    if (!(Test-Path -LiteralPath $source)) { throw "Missing STM32CubeG4 source: $source" }
    $name = [IO.Path]::GetFileName($source)
    $obj = Join-Path $OutputDir "$name.o"
    Write-Host "Compile $name"
    if ($source.EndsWith('.cpp')) {
        Invoke-Checked $gxx ($common + @('-std=c++17', '-Wall', '-Wextra', '-Werror', '-fno-exceptions',
                        '-fno-rtti', '-fno-threadsafe-statics', '-c', $source, '-o', $obj))
    } else {
        Invoke-Checked $gcc ($common + @('-c', $source, '-o', $obj))
    }
    $obj
}

# CubeG4 maps these sections into FLASH. Strip its optional type annotation
# in the build copy so GNU ld versions before GCC 11 read the same placement.
$compatibleLinker = Join-Path $OutputDir 'STM32G431RBTX_FLASH.ld'
[IO.File]::WriteAllText($compatibleLinker, [IO.File]::ReadAllText($linker).Replace(' (READONLY)', ''))
$elf = Join-Path $OutputDir 'motor-control-g431rb.elf'
$map = Join-Path $OutputDir 'motor-control-g431rb.map'
$hex = Join-Path $OutputDir 'motor-control-g431rb.hex'
Invoke-Checked $gxx ($cpu + @('--specs=nano.specs', '--specs=nosys.specs', '-T', $compatibleLinker,
    '-Wl,--gc-sections', "-Wl,-Map=$map", '-Wl,--print-memory-usage', '-o', $elf) + $objects + @('-lm'))
Invoke-Checked $objcopy @('-O', 'ihex', $elf, $hex)
Invoke-Checked $size @($elf)
Write-Host "ELF: $elf"
Write-Host "HEX: $hex"
