param([string]$VivadoBin = 'D:/vivado/2025.1/Vivado/bin')
$ErrorActionPreference = 'Stop'
$testRoot = $PSScriptRoot
$cpuRoot = Join-Path $testRoot '../myCPU'
$simRoot = Join-Path $env:TEMP 'ucas_exp18_directed'
New-Item -ItemType Directory -Force -Path $simRoot | Out-Null
Push-Location $simRoot
try {
    $sources = @('alu.v', 'regfile.v', 'tools.v', 'csr.v', 'tlb.v', 'mycpu_top.v') |
        ForEach-Object { Join-Path $cpuRoot $_ }
    & "$VivadoBin/xvlog.bat" @sources "$testRoot/tlb_cpu_tb.v"
    if ($LASTEXITCODE) { throw 'Verilog compilation failed' }
    & "$VivadoBin/xelab.bat" work.tlb_cpu_tb -s tlb_cpu_test --timescale 1ns/1ps
    if ($LASTEXITCODE) { throw 'Elaboration failed' }
    & "$VivadoBin/xsim.bat" tlb_cpu_test -runall -log directed.log
    if ($LASTEXITCODE -or !(Select-String -Quiet -Path directed.log -Pattern '^PASS:')) {
        throw "Directed tests failed; see $simRoot/directed.log"
    }
} finally { Pop-Location }
