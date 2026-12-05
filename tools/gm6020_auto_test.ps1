param(
    [Parameter(Mandatory = $true)] [string]$Port,
    [switch]$Run
)

$ErrorActionPreference = 'Stop'
$columns = 'board_ms,target_rpm,filtered_rpm,rotor_rpm,ecd,command_raw,feedback_raw,temp,online,speed_fault,test_stop,tx_ok,tx_failed,tx_unobserved,tx_rejected,can_esr_hex,tx_arbitration_lost,tx_transmit_errors'
$serial = [System.IO.Ports.SerialPort]::new($Port, 115200)
$serial.NewLine = "`n"
$serial.ReadTimeout = 100
$serial.WriteTimeout = 200
$clock = [System.Diagnostics.Stopwatch]::StartNew()
$capture = $null
$logPath = $null
$stopCode = 0

function Send-BoardCommand([string]$Command) {
    $serial.Write($Command + "`r`n")
}

try {
    $serial.Open()
    Send-BoardCommand '$STOP'
    Start-Sleep -Milliseconds 100
    $serial.DiscardInBuffer()
    Send-BoardCommand '$CFG,5,3'
    Send-BoardCommand '$P,5,3000,2000,0'

    $lastFrame = $clock.ElapsedMilliseconds
    $deadline = $lastFrame + 4000
    $testStart = -1
    $nextCommand = 0
    $stationarySince = -1
    $stoppedSince = -1
    while ($clock.ElapsedMilliseconds -lt $deadline) {
        $now = $clock.ElapsedMilliseconds
        if ($testStart -ge 0 -and $now - $lastFrame -ge 400) {
            throw 'Diagnostic serial stream stopped during the test.'
        }
        if ($testStart -ge 0 -and $stopCode -eq 0 -and $now -ge $nextCommand) {
            Send-BoardCommand '$S,5,100'
            $nextCommand = $now + 200
        }
        try {
            $line = $serial.ReadLine().Trim()
        } catch [System.TimeoutException] {
            continue
        }
        if ($line -notmatch '^\$D,(-?\d+,){15}[0-9a-fA-F]+,\d+,\d+$') { continue }

        $lastFrame = $clock.ElapsedMilliseconds
        $fields = $line.Split(',')
        if ($testStart -lt 0) {
            if ([int]$fields[11] -ne 0) { throw 'The diagnostic firmware requires a reset before a new test.' }
            $stationary = ([int]$fields[9] -eq 1 -and [int]$fields[2] -eq 0 -and
                           [Math]::Abs([int]$fields[3]) -le 5 -and [long]$fields[12] -gt 0)
            if (!$stationary) {
                $stationarySince = -1
                continue
            }
            if ($stationarySince -lt 0) { $stationarySince = [long]$fields[1] }
            if ([long]$fields[1] - $stationarySince -lt 200) { continue }
            Write-Output "M5 online and stopped on $Port, CAN TXOK=$($fields[12])"
            if (!$Run) { return }
            $logDirectory = Join-Path $PSScriptRoot 'logs'
            [void][System.IO.Directory]::CreateDirectory($logDirectory)
            $logPath = Join-Path $logDirectory ('gm6020_auto_{0:yyyyMMdd_HHmmss}.csv' -f [DateTime]::Now)
            $capture = [System.IO.StreamWriter]::new($logPath)
            $capture.AutoFlush = $true
            $capture.WriteLine($columns)
            Write-Output $logPath
            $testStart = $lastFrame
            $deadline = $testStart + 69000
        }

        $capture.WriteLine($line.Substring(3))
        if ($stopCode -eq 0 -and [int]$fields[11] -ne 0) {
            $stopCode = [int]$fields[11]
            Send-BoardCommand '$STOP'
            Write-Output "Firmware ended the run with code $stopCode at board_ms=$($fields[1])."
        }
        if ($stopCode -ne 0) {
            if ([int]$fields[2] -eq 0 -and [int]$fields[6] -eq 0 -and
                [int]$fields[9] -eq 1 -and [Math]::Abs([int]$fields[3]) -le 5) {
                if ($stoppedSince -lt 0) { $stoppedSince = $lastFrame }
                if ($lastFrame - $stoppedSince -ge 500) {
                    Write-Output 'M5 stopped. Recorded 500 ms of stationary feedback.'
                    return
                }
            } else {
                $stoppedSince = -1
            }
        }
    }
    if ($testStart -lt 0) { throw 'No stationary M5 feedback with CAN TXOK from the diagnostic firmware.' }
    throw "Test deadline reached. Stop confirmation unavailable. See $logPath"
} finally {
    try {
        if ($serial.IsOpen) { Send-BoardCommand '$STOP' }
    } finally {
        $serial.Dispose()
        if ($null -ne $capture) { $capture.Dispose() }
    }
}
