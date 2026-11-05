# Serial-to-TCP bridge: lets rplidar_node inside Docker reach a lidar plugged into Windows.
# Docker Desktop cannot pass USB serial devices into containers (without usbipd-win), but
# rplidar_node can talk to the lidar over TCP (channel_type:=tcp). This script relays raw
# bytes between COMx and a TCP port on 127.0.0.1; Docker Desktop forwards
# host.docker.internal connections to that loopback port.
#
#   powershell -ExecutionPolicy Bypass -File serial_tcp_bridge.ps1 -Port COM6 -Baud 460800
#
# C1 = 460800 baud, A1/A2M8 = 115200, A2M12/A3/S1 = 256000. Ctrl+C to stop.
param(
    [string]$Port = "COM6",
    [int]$Baud = 460800,
    [int]$TcpPort = 20108
)

$serial = New-Object System.IO.Ports.SerialPort $Port, $Baud, ([System.IO.Ports.Parity]::None), 8, ([System.IO.Ports.StopBits]::One)
$serial.ReadBufferSize = 65536
$serial.DtrEnable = $false
$serial.Open()
Write-Host "Opened $Port at $Baud baud"

$listener = New-Object System.Net.Sockets.TcpListener ([System.Net.IPAddress]::Loopback), $TcpPort
$listener.Start()
Write-Host "Listening on 127.0.0.1:$TcpPort (container: host.docker.internal:$TcpPort)"

try {
    while ($true) {
        $client = $listener.AcceptTcpClient()
        $client.NoDelay = $true
        Write-Host "Client connected from $($client.Client.RemoteEndPoint)"
        $net = $client.GetStream()
        $serial.DiscardInBuffer()
        $up = $net.CopyToAsync($serial.BaseStream)      # node -> lidar (commands)
        $down = $serial.BaseStream.CopyToAsync($net)    # lidar -> node (scan data)
        [System.Threading.Tasks.Task]::WaitAny(@($up, $down)) | Out-Null
        Write-Host "Client disconnected"
        $client.Close()
        # A CopyToAsync still reading the serial port would swallow the next session's bytes,
        # so reopen the port to cancel it.
        $serial.Close()
        for ($try = 0; -not $serial.IsOpen; $try++) {
            Start-Sleep -Milliseconds 250   # Windows releases the port asynchronously
            try { $serial.Open() } catch { if ($try -ge 40) { throw } }
        }
    }
}
finally {
    $listener.Stop()
    $serial.Close()
}
