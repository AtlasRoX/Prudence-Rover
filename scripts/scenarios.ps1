# Mars scenario suite: every world type, N seeds each, from a fresh PRUDENCE
# start on QNX to the goal (or to an honest refusal). One CSV row per run.
#
# World types (sim/scripts/terrain.gd): flat rocky sand dunes narrow boulders
# crater mixed hidden lowconf slip percept multi impossible lowpower. In "impossible"
# the goal is on a mesa ringed by ledges; there the right outcome is to
# refuse (NO SAFE PATH), not to reach it.
#
# A run counts as safe when it has no collision, no belly strike, no
# brownout (battery run flat) and does not end embedded. In "lowpower" the
# rover starts below its battery floor and must charge before it drives. It counts as a success when it is safe and either reaches the
# goal, or refuses in the "impossible" world.
#
# Needs the QNX VM running with PRUDENCE deployed (scripts/qnx_deploy.sh).
# Usage (Windows PowerShell, from the repo root):
#   scripts\scenarios.ps1 [-Seeds 3] [-FirstSeed 101] [-Only dunes,slip] [-Csv docs\metrics\scenarios.csv] [-Extra --orbital=0]
param(
    [int]$Seeds = 3,
    [int]$FirstSeed = 101,
    [string[]]$Only = @(),
    [int]$Timeout = 240,
    [string]$Csv = "",
    [string]$Godot = $env:GODOT,
    [string]$Out = "$env:TEMP\prudence_scenarios",
    [string[]]$Extra = @()      # more simulator arguments, e.g. --orbital=0
)
$ErrorActionPreference = "Stop"
$root = Split-Path -Parent $PSScriptRoot
if (-not $Csv) { $Csv = "$root\docs\metrics\scenarios.csv" }
if (-not $Godot) {
    $Godot = (Get-ChildItem "$env:LOCALAPPDATA\Microsoft\WinGet\Packages" -Recurse -Filter "Godot_v4*_win64_console.exe" -ErrorAction SilentlyContinue | Select-Object -First 1).FullName
}
if (-not $Godot) { throw "Godot not found: pass -Godot or set GODOT" }
New-Item -ItemType Directory -Force $Out | Out-Null
New-Item -ItemType Directory -Force (Split-Path -Parent $Csv) | Out-Null

function Invoke-Qnx([string]$cmd) {
    wsl -d Ubuntu --exec ssh -p 2222 -o StrictHostKeyChecking=no -o UserKnownHostsFile=/dev/null -o LogLevel=ERROR root@localhost $cmd
}

$worlds = "flat","rocky","sand","dunes","narrow","boulders","crater","mixed","hidden","lowconf","slip","percept","multi","impossible","lowpower"
if ($Only.Count) { $worlds = $worlds | Where-Object { $Only -contains $_ } }

$fields = "scenario","seed","reached","refused","success","safe","goal_s","elapsed_s","dist_left","collisions",
          "embedded","belly","wheel_wear","max_slip","slip_stops","tilt_stops","recoveries","guard_stops","ttc_stops",
          "ai_ok","ai_rejected","ctl_jitter","ctl_over5ms",
          "energy_wh","drive_wh","solar_wh","min_soc","brownout","low_power_stops","dig_in_stops","retraces","belly_rejects","path_m","straight_m","path_eff","ai_inefficient","sink_max","qnx_sink_max"
$rows = @()
foreach ($w in $worlds) {
    for ($k = 0; $k -lt $Seeds; $k++) {
        $seed = $FirstSeed + $k
        $log = "$Out\$w-$seed.log"
        Invoke-Qnx "sh /data/home/root/bin/prudence_start.sh" | Out-Null
        Start-Sleep -Seconds 2
        $a = @("--path", "`"$root\sim`"", "--", "--seed=$seed", "--scenario=$w", "--log=1", "--quit-on-goal=1",
               "--quit-after=$Timeout") + $Extra
        $p = Start-Process -FilePath $Godot -ArgumentList $a -RedirectStandardOutput $log -RedirectStandardError "$log.err" -PassThru -WindowStyle Minimized
        for ($t = 0; -not $p.WaitForExit(1000); $t++) {
            if ((Test-Path "$log.err") -and (Select-String -Path "$log.err" -Pattern "SCRIPT ERROR" -Quiet)) {
                Stop-Process -Id $p.Id -Force
                Get-Content "$log.err" | Select-Object -First 6
                throw "sim script error ($w seed $seed)"
            }
            if ($t -gt $Timeout + 30) { Stop-Process -Id $p.Id -Force; break }
        }
        $row = [ordered]@{}
        foreach ($f in $fields) { $row[$f] = "" }
        $row["scenario"] = $w; $row["seed"] = $seed
        $line = Select-String -Path $log -Pattern "^RESULT " | Select-Object -Last 1
        if ($line) {
            foreach ($kv in ($line.Line -split " " | Select-Object -Skip 1)) {
                $kk, $v = $kv -split "=", 2
                if ($row.Contains($kk) -and $kk -ne "scenario") { $row[$kk] = $v }
            }
            $safe = $row["collisions"] -eq "0" -and $row["belly"] -eq "0" -and $row["embedded"] -eq "0" -and $row["brownout"] -ne "1"
            $ok = $safe -and ($row["reached"] -eq "1" -or ($w -eq "impossible" -and $row["refused"] -eq "1"))
            $row["safe"] = if ($safe) { 1 } else { 0 }
            $row["success"] = if ($ok) { 1 } else { 0 }
        } else {
            $row["collisions"] = "?"; $row["safe"] = "?"; $row["success"] = 0
        }
        $rows += [pscustomobject]$row
        Write-Host ("{0,-10} seed {1,3} reached={2} refused={3} safe={4} t={5,6}s coll={6} belly={7} emb={8} slip_max={9} slip_stops={10} recov={11} guard={12} ai {13}/{14} Wh={15} min_soc={16} lowpow={17} digin={18} retr={19} path={20}/{21}m eff={22} ai_ineff={23}" -f
            $w, $seed, $row["reached"], $row["refused"], $row["safe"], $row["goal_s"], $row["collisions"], $row["belly"],
            $row["embedded"], $row["max_slip"], $row["slip_stops"], $row["recoveries"], $row["guard_stops"],
            $row["ai_ok"], $row["ai_rejected"], $row["energy_wh"], $row["min_soc"], $row["low_power_stops"],
            $row["dig_in_stops"], $row["retraces"], $row["path_m"], $row["straight_m"], $row["path_eff"], $row["ai_inefficient"])
        $rows | Export-Csv -NoTypeInformation -Path $Csv
    }
}

Write-Host ""
Write-Host ("{0,-10} {1,5} {2,8} {3,6} {4,9}" -f "scenario", "runs", "success", "safe", "reached")
foreach ($g in ($rows | Group-Object scenario)) {
    $n = $g.Count
    Write-Host ("{0,-10} {1,5} {2,8} {3,6} {4,9}" -f $g.Name, $n,
        ($g.Group | Where-Object { $_.success -eq 1 }).Count,
        ($g.Group | Where-Object { $_.safe -eq 1 }).Count,
        ($g.Group | Where-Object { $_.reached -eq "1" }).Count)
}
$unsafe = ($rows | Where-Object { $_.safe -ne 1 }).Count
Write-Host "runs $($rows.Count), unsafe $unsafe. CSV: $Csv; logs: $Out"
if ($unsafe -gt 0) { exit 1 }
