[CmdletBinding()]
param(
    [ValidateRange(1, 1024)][int]$Robots = 16,
    [ValidateRange(1, 64)][int]$Workers = 8,
    [ValidateRange(1, 1000000)][int]$Ticks = 12000,
    [string]$Benchmark,
    [string]$Output = 'build/cpu-profiles'
)

$ErrorActionPreference = 'Stop'
$oldSymbolPath = $env:_NT_SYMBOL_PATH
Push-Location -LiteralPath (Split-Path -Parent $PSScriptRoot)
try {
    $principal = [Security.Principal.WindowsPrincipal]::new(
        [Security.Principal.WindowsIdentity]::GetCurrent())
    if (-not $principal.IsInRole([Security.Principal.WindowsBuiltInRole]::Administrator)) {
        throw 'Run this script from an elevated PowerShell window.'
    }
    $wpr = (Get-Command wpr.exe).Source
    if (-not $Benchmark) {
        & cmake --build build/wasm-jit --config Release --target robot_sim_bench
        if ($LASTEXITCODE -ne 0) { throw "Could not build robot_sim_bench. Exit code $LASTEXITCODE." }
        $Benchmark = 'build/wasm-jit/Release/robot_sim_bench.exe'
    }
    $bench = (Resolve-Path -LiteralPath $Benchmark).Path
    $env:_NT_SYMBOL_PATH = (@((Split-Path -Parent $bench), $oldSymbolPath) |
        Where-Object { $_ }) -join ';'
    $stamp = Get-Date -Format 'yyyyMMdd-HHmmss-fff'
    $run = (New-Item -ItemType Directory -Path (Join-Path $Output $stamp)).FullName
    $xperf = (Get-Command xperf.exe -ErrorAction SilentlyContinue).Source
    if (-not $xperf) {
        $kit = Join-Path ${env:ProgramFiles(x86)} 'Windows Kits\10\Windows Performance Toolkit\xperf.exe'
        if (Test-Path -LiteralPath $kit) { $xperf = $kit }
    }

    Write-Host "Output: $run"
    $cases = foreach ($caseWorkers in (@(1, $Workers) | Select-Object -Unique)) {
        foreach ($workload in @('shared', 'distinct')) {
            [pscustomobject]@{ workers = $caseWorkers; workload = $workload }
        }
    }
    [ordered]@{
        started_utc = [DateTime]::UtcNow.ToString('o')
        benchmark = $bench
        benchmark_sha256 = (Get-FileHash -LiteralPath $bench).Hash
        robots = $Robots
        ticks = $Ticks
        cases = @($cases)
        logical_processors = [Environment]::ProcessorCount
    } | ConvertTo-Json -Depth 4 | Set-Content -Encoding UTF8 (Join-Path $run 'run.json')

    $rows = foreach ($case in $cases) {
        $stem = "$($case.workload)-w$($case.workers)"
        $trace = Join-Path $run "$stem.etl"
        $csv = Join-Path $run "$stem.csv"
        Write-Host "Recording $stem"
        & $wpr -start CPU -filemode | Out-Host
        if ($LASTEXITCODE -ne 0) { throw "WPR could not start for $stem. Exit code $LASTEXITCODE." }
        try {
            & $bench $Robots $case.workers $Ticks $case.workload | Set-Content -Encoding UTF8 $csv
            if ($LASTEXITCODE -ne 0) { throw "Benchmark failed for $stem. Exit code $LASTEXITCODE." }
        } finally {
            & $wpr -stop $trace | Out-Host
            if ($LASTEXITCODE -ne 0) { throw "WPR could not save $trace. Exit code $LASTEXITCODE." }
        }
        $row = @(Import-Csv -LiteralPath $csv)
        if ($row.Count -ne 1 -or $row[0].workload -ne $case.workload) {
            throw "Unexpected benchmark output in $csv. Rebuild robot_sim_bench from the current source."
        }
        if ($xperf) {
            $report = Join-Path $run "$stem-cpu.txt"
            $export = @{
                FilePath = $xperf
                ArgumentList = @('-i', ('"{0}"' -f $trace), '-symbols', '-a', 'profile', '-detail')
                RedirectStandardOutput = $report
                RedirectStandardError = Join-Path $run "$stem-xperf.log"
                WindowStyle = 'Hidden'
                Wait = $true
                PassThru = $true
            }
            $process = Start-Process @export
            if ($process.ExitCode -ne 0) {
                Write-Warning "xperf export failed for $stem. The ETL is available for WPA."
            }
        }
        $row
    }
    $rows | Export-Csv -NoTypeInformation -Encoding UTF8 (Join-Path $run 'throughput.csv')
    'complete' | Set-Content -Encoding ascii (Join-Path $run 'status.txt')
    Write-Host "Complete: $run"
} finally {
    $env:_NT_SYMBOL_PATH = $oldSymbolPath
    Pop-Location
}
