param(
    [ValidateSet('JustFloat','FireWater')][string]$OutputProtocol = 'JustFloat',
    [int]$ListenPort = 18581,
    [int]$RunSeconds = 0
)

$ErrorActionPreference = 'Stop'
$serial = [System.IO.Ports.SerialPort]::new('COM8', 115200)
$serial.DtrEnable = $false
$serial.RtsEnable = $false
$serial.ReadTimeout = 150
$udp = [System.Net.Sockets.UdpClient]::new()
$pending = [System.Collections.Generic.List[byte]]::new()
$readBuffer = [byte[]]::new(4096)
$payloadSizes = (55 * 4), (62 * 4)
$maxFrameSize = 62 * 4 + 4
$frames = 0
$clock = [Diagnostics.Stopwatch]::StartNew()

try {
    $udp.Connect('127.0.0.1', $ListenPort)
    $serial.Open()
    Write-Output "COM8 receive only -> UDP 127.0.0.1:${ListenPort} ($OutputProtocol)"
    while ($RunSeconds -eq 0 -or $clock.Elapsed.TotalSeconds -lt $RunSeconds) {
        try {
            $n = $serial.Read($readBuffer, 0, $readBuffer.Length)
        } catch [TimeoutException] {
            continue
        }
        $pending.AddRange([byte[]]$readBuffer[0..($n - 1)])
        $start = 0
        for ($i = 0; $i + 3 -lt $pending.Count; $i++) {
            if ($pending[$i] -ne 0 -or $pending[$i+1] -ne 0 -or
                $pending[$i+2] -ne 128 -or $pending[$i+3] -ne 127) {
                continue
            }
            $payloadSize = $i - $start
            if ($payloadSize -in $payloadSizes) {
                $packet = $pending.GetRange($start, $payloadSize + 4).ToArray()
                $ch31 = [BitConverter]::ToSingle($packet, 31*4)
                $ch32 = [BitConverter]::ToSingle($packet, 32*4)
                if ($OutputProtocol -eq 'FireWater') {
                    $values = for ($ch = 0; $ch -lt $payloadSize / 4; $ch++) {
                        [BitConverter]::ToSingle($packet, $ch*4).ToString(
                            'R', [Globalization.CultureInfo]::InvariantCulture)
                    }
                    $packet = [Text.Encoding]::ASCII.GetBytes(($values -join ',') + "`n")
                }
                $null = $udp.Send($packet, $packet.Length)
                $frames++
                if ($frames -eq 1 -or $frames % 200 -eq 0) {
                    Write-Output "Raw frame ${frames}: CH31=$ch31 CH32=$ch32"
                }
            }
            $start = $i + 4
            $i += 3
        }
        if ($start -gt 0) {
            $pending.RemoveRange(0, $start)
        }
        if ($pending.Count -gt $maxFrameSize) {
            $pending.RemoveRange(0, $pending.Count - 3)
        }
    }
} finally {
    $serial.Dispose()
    $udp.Dispose()
}
