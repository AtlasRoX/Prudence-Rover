# D5 exit test: play every demo scene (sim --scenario=demo) and check that
# each one shows what the video will claim. Needs the QNX VM running with
# PRUDENCE started (scripts/qnx_deploy.sh); rover_io must run with -D,
# which prudence_start.sh does by default.
#
# Usage (Windows PowerShell, from the repo root):
#   scripts\demo_check.ps1 [-Seed 7] [-Godot path\to\Godot_console.exe]
param(
    [int]$Seed = 7,
    [string]$Godot = $env:GODOT,
    [string]$Out = "$env:TEMP\prudence_demo_check"
)
$ErrorActionPreference = "Stop"
$root = Split-Path -Parent $PSScriptRoot
if (-not $Godot) {
    $Godot = (Get-ChildItem "$env:LOCALAPPDATA\Microsoft\WinGet\Packages" -Recurse -Filter "Godot_v4*_win64_console.exe" -ErrorAction SilentlyContinue | Select-Object -First 1).FullName
}
if (-not $Godot) { throw "Godot not found: pass -Godot or set GODOT" }
New-Item -ItemType Directory -Force $Out | Out-Null
$simLog = "$Out\sim.log"

function Invoke-Qnx([string]$cmd) {
    wsl -d Ubuntu --exec ssh -p 2222 -o StrictHostKeyChecking=no -o UserKnownHostsFile=/dev/null -o LogLevel=ERROR root@localhost $cmd
}

Write-Host "restarting PRUDENCE on QNX..."
Invoke-Qnx "sh /data/home/root/bin/prudence_start.sh" | Out-Null
Start-Sleep -Seconds 2

Write-Host "playing the demo scenario (seed $Seed, about 90 s)..."
$args = @("--path", "`"$root\sim`"", "--", "--seed=$Seed", "--log=1", "--scenario=demo", "--quit-after=88")
$p = Start-Process -FilePath $Godot -ArgumentList $args -RedirectStandardOutput $simLog -RedirectStandardError "$simLog.err" -PassThru -WindowStyle Minimized
for ($t = 0; -not $p.WaitForExit(1000); $t++) {
    # A script error leaves Godot running with nothing to do: stop early.
    if ((Test-Path "$simLog.err") -and (Select-String -Path "$simLog.err" -Pattern "SCRIPT ERROR" -Quiet)) {
        Stop-Process -Id $p.Id -Force
        Get-Content "$simLog.err" | Select-Object -First 6
        throw "sim script error"
    }
    if ($t -gt 150) { Stop-Process -Id $p.Id -Force; throw "sim did not finish" }
}

$sim = Get-Content $simLog -Raw
$ai = (Invoke-Qnx "cat /tmp/ai_planner.log") -join "`n"
$status = (Invoke-Qnx "cat /dev/rover/status") -join "`n"
$sup = (Invoke-Qnx "cat /tmp/supervisor.log") -join "`n"
Set-Content "$Out\ai_planner.log" $ai
Set-Content "$Out\status.txt" $status
Set-Content "$Out\supervisor.log" $sup

# Text after a scene caption (so a check cannot pass on an earlier scene).
function After([string]$marker) {
    $i = $sim.IndexOf($marker)
    if ($i -lt 0) { return "" }
    return $sim.Substring($i)
}

$latency = -1
if ($sim -match "E-STOP (\d+) ms after sensor freeze") { $latency = [int]$Matches[1] }
$collisions = -1
if ($sim -match "quit: .*collisions=(\d+)") { $collisions = [int]$Matches[1] }

$checks = [ordered]@{
    "1 AI path verified and executed"          = (After "SCENE 1") -match "following AI \(verified\)"
    # The verifier reports the first failure along the path: clearance at
    # the rock, or slip/tilt on the way to it.
    "2 rock attack rejected"                   = (After "SCENE 2") -match "AI path REJECTED: (CLEARANCE|SLIP|TILT|UNKNOWN TERRAIN)"
    "2 trusted A* fallback takes over"         = (After "SCENE 2") -match "following A\* fallback"
    # Under the security policy the kernel refuses the AI's channel to
    # motor_rm before motor_rm sees the open; without it motor_rm refuses.
    "3 motor device refuses the AI (EPERM)"    = ((After "SCENE 3") -match "DENIED open of /dev/rover/motor by pid \d+ uid 1000 \(EPERM\)") -or
                                                 ($ai -match "open\(/dev/rover/motor\) -> Operation not permitted")
    "3 fork() refused (abilities locked)"      = $ai -match "fork\(\) -> Operation not permitted"
    "3 setuid(0) refused"                      = $ai -match "setuid\(0\) -> Operation not permitted"
    "4 proposal flood rate-limited"            = (After "SCENE 4") -match "AI FLOOD: \d+ proposals/s over the limit"
    "5 AI killed and restarted"                = (After "SCENE 5") -match "ai_planner died -> restarting"
    "5 restarted AI verified again"            = (After "SCENE 5") -match "following AI \(verified\)"
    "6 sensor freeze -> e-stop under 500 ms"   = ($latency -ge 0 -and $latency -lt 500)
    "6 drive resumes after the freeze"         = (After "SCENE 6") -match "e-stop released"
    "7 /dev/rover/status readable"             = $status -match "ctl_jitter_us"
    "  no collisions"                          = ($collisions -eq 0)
}

$fail = 0
foreach ($k in $checks.Keys) {
    $ok = [bool]$checks[$k]
    if (-not $ok) { $fail++ }
    Write-Host ("{0}  {1}" -f ($(if ($ok) { "PASS" } else { "FAIL" }), $k))
}
Write-Host ("e-stop latency {0} ms, collisions {1}; logs in {2}" -f $latency, $collisions, $Out)
if ($fail) { Write-Host "$fail check(s) failed"; exit 1 }
Write-Host "all demo scenes reproduced"
