# Sync the Teensy RTC once from the PC clock (Windows PowerShell 5.1).
# Close other serial monitors before running. Example: .\sync_rtc.ps1 -Port COM5
[CmdletBinding()]
param(
    [string]$Port,
    [ValidateRange(1, 30)]
    [int]$TimeoutSeconds = 5
)

$ErrorActionPreference = 'Stop'
if (-not $Port) {
    $devices = @(Get-CimInstance Win32_PnPEntity -Filter "PNPClass='Ports'" |
        Where-Object { $_.PNPDeviceID -match 'VID_16C0&PID_0483' -and $_.Name -match '\((COM\d+)\)' })
    if ($devices.Count -ne 1) {
        throw 'Specify -Port COMx (exactly one Teensy must be connected for auto-detection).'
    }
    $null = $devices[0].Name -match '\((COM\d+)\)'
    $Port = $Matches[1]
}

$serial = New-Object System.IO.Ports.SerialPort $Port, 115200
$serial.DtrEnable = $true
$serial.NewLine = "`n"
$serial.ReadTimeout = 250
$serial.WriteTimeout = 1000
try {
    $serial.Open()
    # Allow DTR/banner handling to finish before sending the fresh PC time.
    Start-Sleep -Milliseconds 300
    $serial.DiscardInBuffer()
    # Clear an unfinished RTC command, if any, before starting a new one.
    $serial.Write("`n")
    $unix = [DateTimeOffset]::UtcNow.ToUnixTimeSeconds()
    $serial.WriteLine(('T{0}' -f $unix))
    $timer = [Diagnostics.Stopwatch]::StartNew()
    while ($timer.Elapsed.TotalSeconds -lt $TimeoutSeconds) {
        try { $line = $serial.ReadLine().TrimEnd("`r") }
        catch [TimeoutException] { continue }
        if ($line -eq ('RTC SYNC OK unix={0}' -f $unix)) {
            Write-Output ('RTC synchronized on {0}: {1} UTC' -f $Port,
                [DateTimeOffset]::FromUnixTimeSeconds($unix).ToString('yyyy-MM-dd HH:mm:ss'))
            return
        }
    }
    throw 'RTC sync acknowledgement timed out. Upload the RTC-enabled firmware and close other monitors.'
}
finally {
    if ($serial.IsOpen) { $serial.Close() }
    $serial.Dispose()
}