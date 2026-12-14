# Read-only smoke test for the working Gazebo + PX4 + ROS 2 stack.
# Avoid PowerShell 5.1 NativeCommandError from ROS warning messages on stderr.
$ErrorActionPreference = 'Continue'
$log = Join-Path $PSScriptRoot ('smoke-test-' + (Get-Date -Format 'yyyyMMdd-HHmmss') + '.txt')
function Record([string]$Text) {
    Write-Host $Text
    Add-Content -LiteralPath $log -Value $Text -Encoding UTF8
}
function DockerText([string[]]$DockerArgs) {
    # Redirect stderr INSIDE the container for ROS commands if necessary;
    # PowerShell 5.1 may otherwise interpret native stderr as an exception.
    $result = & docker @DockerArgs 2>&1 | Out-String
    return $result
}
Record 'SWARM RESEARCH - smoke test (read only)'
Record ('Date: ' + (Get-Date -Format 'yyyy-MM-dd HH:mm:ss'))
$containers = @(docker ps --format '{{.Names}}')
Record ('Running containers:' + "`n" + ($containers -join "`n"))
if ($containers -notcontains 'swarm-gazebo' -or $containers -notcontains 'swarm-ros2') {
    Record 'FINAL RESULT: FAIL - both Gazebo and ROS 2 must be running.'
    exit 1
}
$gzNet = (docker exec swarm-gazebo readlink /proc/self/ns/net | Out-String).Trim()
$rosNet = (docker exec swarm-ros2 readlink /proc/self/ns/net | Out-String).Trim()
$networkOk = ($gzNet -eq $rosNet -and $gzNet -match '^net:\[\d+\]$')
Record "`nGazebo netns: $gzNet"
Record "ROS 2 netns: $rosNet"
Record ('Network shared: ' + $networkOk)

# Query PX4 binary directly. Its output should include Running, connected.
$client = DockerText @('exec','swarm-gazebo','sh','-lc','cd /opt/PX4-Autopilot && ./build/px4_sitl_default/bin/px4-uxrce_dds_client status')
$connected = $client -match 'Running, connected'
Record "`nPX4 DDS client:`n$client"
Record ('DDS connected: ' + $connected)

# Timeout inside Linux. Redirect ROS warnings (stderr) before they reach PS 5.1.
$telemetry = DockerText @('exec','swarm-ros2','bash','-lc','timeout 20s ros2 topic echo /fmu/out/vehicle_local_position --qos-reliability best_effort --once 2>/dev/null')
$telemetryOk = ($telemetry -match '(?m)^x:' -and $telemetry -match '(?m)^y:' -and $telemetry -match '(?m)^z:' -and $telemetry -match '(?m)^xy_valid:\s*true')
Record "`nVehicle local position:`n$telemetry"
Record ('Telemetry received: ' + $telemetryOk)
Record "`nLog: $log"
if ($networkOk -and $connected -and $telemetryOk) {
    Record 'FINAL RESULT: PASS - PX4 to ROS 2 telemetry confirmed'
    exit 0
}
Record 'FINAL RESULT: FAIL - inspect the log above'
exit 1
