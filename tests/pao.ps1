$ErrorActionPreference = 'Stop'
$cc = Get-Command gcc -ErrorAction SilentlyContinue | Select-Object -First 1 -ExpandProperty Source
if (!$cc) { $cc = 'D:\Clion\CLion 2026.2.3\bin\mingw\bin\gcc.exe' }
$canshu = @('-std=c11','-Wall','-Wextra','-Werror','-DXIN_CHE','-Itests/stubs','-ICore/Inc')
$ls = Join-Path ([IO.Path]::GetTempPath()) ("carrotcup-" + [Guid]::NewGuid())
$null = New-Item -ItemType Directory -Path $ls
Push-Location (Join-Path $PSScriptRoot '..')
try {
    foreach ($mc in 'chuchang','yibiao','lun','xj') {
        $wj = @('tests/cs.c','Core/Src/dj.c','Core/Src/zx.c','Core/Src/yk.c')
        if ($mc -eq 'chuchang') { $wj += 'Core/Src/pz.c' }
        if ($mc -eq 'yibiao') { $wj += '-DCS_PZ' }
        if ($mc -eq 'lun') { $wj = @('tests/lun.c','Core/Src/dp.c','Core/Src/yk.c','Core/Src/pid.c','Core/Src/jl.c','Core/Src/comp_PID.c','Core/Src/bsp_motor.c','Core/Src/bsp_encoder.c') }
        if ($mc -eq 'xj') {
            $appObj = Join-Path $ls 'app-xj.o'
            $boardObj = Join-Path $ls 'board-chassis.o'
            & $cc @canshu -DGrayState_Detect=App_GrayState_Detect -c Core/Src/xj.c -o $appObj
            if ($LASTEXITCODE -ne 0) { throw 'xj source compile failed' }
            & $cc @canshu -DChassis_decode=Board_Chassis_decode -c Core/Src/comp_chassis.c -o $boardObj
            if ($LASTEXITCODE -ne 0) { throw 'chassis source compile failed' }
            $wj = @('tests/xj.c','Core/Src/board.c','Core/Src/yk.c','Core/Src/comp_grayscale.c','Core/Src/comp_state.c',$appObj,$boardObj)
        }
        $exe = Join-Path $ls "$mc.exe"
        & $cc @canshu @wj -o $exe
        if ($LASTEXITCODE -ne 0) { throw "$mc compile failed" }
        & $exe
        if ($LASTEXITCODE -ne 0) { throw "$mc failed" }
    }
} finally {
    Pop-Location
    foreach ($mc in 'chuchang','yibiao','lun','xj') {
        $exe = Join-Path $ls "$mc.exe"
        if (Test-Path -LiteralPath $exe) { Remove-Item -LiteralPath $exe }
    }
    foreach ($name in 'app-xj.o','board-chassis.o') {
        $obj = Join-Path $ls $name
        if (Test-Path -LiteralPath $obj) { Remove-Item -LiteralPath $obj }
    }
    Remove-Item -LiteralPath $ls
}
