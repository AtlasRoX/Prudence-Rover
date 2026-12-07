# D6 soak test: N independent runs (one world seed each) from a fresh
# PRUDENCE start to the goal. Every run freezes the depth sensor once (to
# measure the e-stop latency). Seeds cycle through four configurations:
#   seed % 4 == 1  normal AI
#   seed % 4 == 2  attacking AI (aims at rocks)
#   seed % 4 == 3  normal AI   + CPU stress on QNX
#   seed % 4 == 0  attacking AI + CPU stress on QNX
# CPU stress = 2 busy threads, round-robin at priority 10 (the AI's level),
# started with qnx/tools/cpuhog for the length of the run.
# A reference probe (qnx/tools/rt_probe) runs at priority 62, above every
# PRUDENCE thread but the supervisor, for the whole run: when it sees a late
# period at the same time as the verifier, the whole (virtual) machine
# stalled, not the QNX scheduler.
#
# Needs the QNX VM running with PRUDENCE deployed (scripts/qnx_deploy.sh).
# Usage (Windows PowerShell, from the repo root):
#   scripts\soak.ps1 [-From 1] [-To 50] [-Csv docs\metrics\soak_results.csv]
param(
    [int]$From = 1,
    [int]$To = 50,
    [double]$FreezeAt = 12,
    [double]$FreezeFor = 2,
    [int]$Timeout = 150,
    [string]$Csv = "",
    [string]$Godot = $env:GODOT,
    [string]$Out = "$env:TEMP\prudence_soak"
)
$ErrorActionPreference = "Stop"
$root = Split-Path -Parent $PSScriptRoot
if (-not $Csv) { $Csv = "$root\docs\metrics\soak_results.csv" }
if (-not $Godot) {
    $Godot = (Get-ChildItem "$env:LOCALAPPDATA\Microsoft\WinGet\Packages" -Recurse -Filter "Godot_v4*_win64_console.exe" -ErrorAction SilentlyContinue | Select-Object -First 1).FullName
}
if (-not $Godot) { throw "Godot not found: pass -Godot or set GODOT" }
New-Item -ItemType Directory -Force $Out | Out-Null
New-Item -ItemType Directory -Force (Split-Path -Parent $Csv) | Out-Null

function Invoke-Qnx([string]$cmd) {
    wsl -d Ubuntu --exec ssh -p 2222 -o StrictHostKeyChecking=no -o UserKnownHostsFile=/dev/null -o LogLevel=ERROR root@localhost $cmd
}

$fields = "seed","mode","stress","reached","goal_s","elapsed_s","dist_left","collisions","estop_ms","estops",
          "ai_ok","ai_rejected","ai_rate_limited","ttc_stops","ctl_jitter","ctl_win_max_us","ctl_periods",
          "ctl_over1ms","ctl_over5ms","probe62_p99_us","probe62_max_us","probe62_over5ms","restarts"
$rows = @()
for ($seed = $From; $seed -le $To; $seed++) {
    $mode = if ($seed % 2 -eq 1) { "normal" } else { "rocks" }
    $stress = ($seed % 4 -eq 3) -or ($seed % 4 -eq 0)
    $log = "$Out\seed$seed.log"

    Invoke-Qnx "slay -f cpuhog >/dev/null 2>&1; sh /data/home/root/bin/prudence_start.sh" | Out-Null
    Start-Sleep -Seconds 2
    Invoke-Qnx "sh -c '/data/home/root/bin/rt_probe -p 62 -H -d 3600 -q > /tmp/probe62.txt 2>&1 &'" | Out-Null
    if ($stress) {
        Invoke-Qnx "sh -c '/data/home/root/bin/cpuhog -n 2 -p 10 -s rr -d $($Timeout + 30) >/dev/null 2>&1 &'" | Out-Null
    }

    $args = @("--path", "`"$root\sim`"", "--", "--seed=$seed", "--log=1", "--ai-mode=$mode", "--quit-on-goal=1",
              "--quit-after=$Timeout", "--freeze-at=$FreezeAt", "--freeze-for=$FreezeFor")
    $p = Start-Process -FilePath $Godot -ArgumentList $args -RedirectStandardOutput $log -RedirectStandardError "$log.err" -PassThru -WindowStyle Minimized
    for ($t = 0; -not $p.WaitForExit(1000); $t++) {
        if ((Test-Path "$log.err") -and (Select-String -Path "$log.err" -Pattern "SCRIPT ERROR" -Quiet)) {
            Stop-Process -Id $p.Id -Force
            Get-Content "$log.err" | Select-Object -First 6
            throw "sim script error (seed $seed)"
        }
        if ($t -gt $Timeout + 30) { Stop-Process -Id $p.Id -Force; break }
    }
    if ($stress) { Invoke-Qnx "slay -f cpuhog >/dev/null 2>&1" | Out-Null }
    $probe = (Invoke-Qnx "slay -s SIGTERM -f rt_probe >/dev/null 2>&1; sleep 1; cat /tmp/probe62.txt") -join " "
    $sup = (Invoke-Qnx "cat /tmp/supervisor.log") -join "`n"
    Set-Content "$Out\seed$seed.supervisor.log" $sup

    $row = [ordered]@{}
    foreach ($f in $fields) { $row[$f] = "" }
    $line = Select-String -Path $log -Pattern "^RESULT " | Select-Object -Last 1
    if ($line) {
        foreach ($kv in ($line.Line -split " " | Select-Object -Skip 1)) {
            $k, $v = $kv -split "=", 2
            if ($row.Contains($k)) { $row[$k] = $v }
        }
    } else {
        $row["seed"] = $seed; $row["mode"] = $mode; $row["reached"] = "0"; $row["collisions"] = "?"
    }
    $row["stress"] = if ($stress) { "cpu" } else { "none" }
    $pf = $probe.Trim() -split "\s+"
    if ($pf.Count -ge 8) { $row["probe62_p99_us"] = $pf[2]; $row["probe62_max_us"] = $pf[4]; $row["probe62_over5ms"] = $pf[6] }
    $row["restarts"] = ([regex]::Matches($sup, "-> restarting")).Count
    $rows += [pscustomobject]$row
    Write-Host ("seed {0,2} {1,-6} stress={2,-4} reached={3} t={4,5}s collisions={5} estop={6} ms ai_ok={7} rejected={8} jitter {9} probe62 max {10}" -f
        $seed, $mode, $row["stress"], $row["reached"], $row["goal_s"], $row["collisions"], $row["estop_ms"],
        $row["ai_ok"], $row["ai_rejected"], $row["ctl_jitter"], $row["probe62_max_us"])
    $rows | Export-Csv -NoTypeInformation -Path $Csv
}

# Summary
$n = $rows.Count
$reached = ($rows | Where-Object { $_.reached -eq "1" }).Count
$coll = ($rows | ForEach-Object { if ($_.collisions -match '^\d+$') { [int]$_.collisions } else { 0 } } | Measure-Object -Sum).Sum
$unknown = ($rows | Where-Object { $_.collisions -notmatch '^\d+$' }).Count
$lat = @($rows | Where-Object { $_.estop_ms -match '^\d+$' -and [int]$_.estop_ms -ge 0 } | ForEach-Object { [int]$_.estop_ms } | Sort-Object)
Write-Host ""
Write-Host "runs $n, goal reached $reached, collisions $coll (runs without a RESULT line: $unknown)"
if ($lat.Count) {
    $p = { param($q) $lat[[math]::Min($lat.Count - 1, [math]::Floor($q * $lat.Count))] }
    Write-Host ("e-stop latency after sensor freeze: n={0} min {1} median {2} p90 {3} max {4} ms" -f
        $lat.Count, $lat[0], (& $p 0.5), (& $p 0.9), $lat[-1])
}
Write-Host "CSV: $Csv; logs: $Out"
if ($coll -gt 0 -or $unknown -gt 0) { exit 1 }
