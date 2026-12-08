[CmdletBinding()]
param(
    [ValidateRange(1, 1000000)][int]$Ticks = 600,
    [ValidateRange(1, 20)][int]$Repeats = 2,
    [ValidateRange(30, 10000000)][int]$LowCu = 50000,
    [string]$Output = 'build/capacity'
)

$ErrorActionPreference = 'Stop'
Push-Location -LiteralPath (Split-Path -Parent $PSScriptRoot)
try {
    & cmake --build build/wasm-jit --config Release --target robot_sim_bench
    if ($LASTEXITCODE -ne 0) { throw "Benchmark build failed ($LASTEXITCODE)." }
    $bench = (Resolve-Path -LiteralPath 'build/wasm-jit/Release/robot_sim_bench.exe').Path
    $stamp = Get-Date -Format 'yyyyMMdd-HHmmss-fff'
    $run = (New-Item -ItemType Directory -Path (Join-Path $Output $stamp)).FullName
    $csv = Join-Path $run 'capacity.csv'
    $cpu = Get-CimInstance Win32_Processor -ErrorAction SilentlyContinue |
        Select-Object Name, NumberOfCores, NumberOfLogicalProcessors
    [ordered]@{
        processors = @($cpu)
        logical_processors_available = [Environment]::ProcessorCount
        ticks_per_run = $Ticks
        repeats = $Repeats
        low_cu_per_second = $LowCu
        benchmark_sha256 = (Get-FileHash -LiteralPath $bench).Hash
        tick_rate = 30
    } | ConvertTo-Json -Depth 4 | Set-Content -Encoding UTF8 (Join-Path $run 'run.json')

    function Measure-CapacityCase($Name, $Robots, $Workers, $Cu, $Pages, $Workload) {
        $allPassed = $true
        for ($repeat = 1; $repeat -le $Repeats; ++$repeat) {
            $raw = & $bench $Robots $Workers $Ticks $Workload $Cu $Pages
            if ($LASTEXITCODE -ne 0) { throw "Benchmark failed for $Name ($LASTEXITCODE)." }
            $row = $raw | ConvertFrom-Csv
            if ($null -eq $row.deadline_misses -or [double]$row.jit_pct -le 0) {
                throw 'Expected tick statistics and a working JIT in the Release benchmark.'
            }
            $row | Select-Object @{n='case';e={$Name}}, @{n='repeat';e={$repeat}}, * |
                Export-Csv -LiteralPath $csv -NoTypeInformation -Encoding UTF8 -Append
            if ([int]$row.deadline_misses -gt 0) { $allPassed = $false }
            Write-Host "$Name robots=$Robots repeat=$repeat p99=$($row.p99_tick_ms)ms max=$($row.max_tick_ms)ms misses=$($row.deadline_misses)"
        }
        return $allPassed
    }

    Write-Host "Output: $run"
    foreach ($pages in 1, 16) {
        foreach ($workload in 'shared', 'distinct') {
            [void](Measure-CapacityCase 'default-100' 100 4 $LowCu $pages $workload)
        }
    }
    $steps = @(16, 32, 64, 100, 128, 192, 256, 384, 512, 768, 1024)
    $summary = foreach ($profile in @(
        @{ Name = '8w-baseline-cu'; Cu = 900000; Pages = 1 },
        @{ Name = '8w-low-cu'; Cu = $LowCu; Pages = 1 },
        @{ Name = '8w-low-cu-16-pages'; Cu = $LowCu; Pages = 16 }
    )) {
        $lastPass = 0
        $firstMiss = $null
        foreach ($robots in $steps) {
            if (-not (Measure-CapacityCase $profile.Name $robots 8 $profile.Cu $profile.Pages 'shared')) {
                $firstMiss = $robots
                break
            }
            $lastPass = $robots
        }
        [pscustomobject]@{ case = $profile.Name; last_zero_misses = $lastPass; first_with_misses = $firstMiss }
    }
    $summary | Export-Csv -NoTypeInformation -Encoding UTF8 (Join-Path $run 'capacity-bounds.csv')
    Write-Host "Complete: $run"
} finally {
    Pop-Location
}
