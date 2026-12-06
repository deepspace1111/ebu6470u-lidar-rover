param([string]$Cmd = "D", [int]$Seconds = 10)
$port = New-Object System.IO.Ports.SerialPort "COM6",115200,"None",8,"One"
$port.ReadTimeout = 200
$port.NewLine = "`r`n"
$port.Encoding = [System.Text.Encoding]::ASCII
$port.Open()
Start-Sleep -Milliseconds 300
$port.Write("$Cmd`n")
$sw = [System.Diagnostics.Stopwatch]::StartNew()
$buf = New-Object System.Text.StringBuilder
while ($sw.Elapsed.TotalSeconds -lt $Seconds) {
    try { $buf.Append($port.ReadExisting()) | Out-Null } catch { }
    Start-Sleep -Milliseconds 50
}
$port.Close()
[Console]::Out.Write($buf.ToString())
