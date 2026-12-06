param(
    [string]$Cmd = "?",
    [int]$Listen = 5
)
$ErrorActionPreference = "Stop"
Add-Type -AssemblyName System.Runtime.WindowsRuntime
$asTaskOp = ([System.WindowsRuntimeSystemExtensions].GetMethods() | Where-Object {
    $_.Name -eq 'AsTask' -and $_.GetParameters().Count -eq 1 -and
    $_.GetParameters()[0].ParameterType.Name -eq 'IAsyncOperation`1' })[0]
$asTaskAct = ([System.WindowsRuntimeSystemExtensions].GetMethods() | Where-Object {
    $_.Name -eq 'AsTask' -and $_.GetParameters().Count -eq 1 -and
    $_.GetParameters()[0].ParameterType.Name -eq 'IAsyncAction' })[0]
function AwaitOp($op, $type, $ms) {
    $m = $asTaskOp.MakeGenericMethod($type)
    $t = $m.Invoke($null, @($op))
    if (-not $t.Wait($ms)) { return $null }
    return $t.Result
}
function AwaitAct($act, $ms) {
    $t = $asTaskAct.Invoke($null, @($act))
    if (-not $t.Wait($ms)) { return $false }
    return $true
}
[Windows.Devices.Bluetooth.BluetoothDevice, Windows.Devices.Bluetooth, ContentType = WindowsRuntime] | Out-Null
[Windows.Devices.Bluetooth.Rfcomm.RfcommDeviceServicesResult, Windows.Devices.Bluetooth, ContentType = WindowsRuntime] | Out-Null
[Windows.Networking.Sockets.StreamSocket, Windows.Networking.Sockets, ContentType = WindowsRuntime] | Out-Null
[Windows.Storage.Streams.DataReader, Windows.Storage.Streams, ContentType = WindowsRuntime] | Out-Null
[Windows.Storage.Streams.DataWriter, Windows.Storage.Streams, ContentType = WindowsRuntime] | Out-Null
$inType = [Windows.Storage.Streams.IInputStream, Windows.Storage.Streams, ContentType = WindowsRuntime]
$outType = [Windows.Storage.Streams.IOutputStream, Windows.Storage.Streams, ContentType = WindowsRuntime]

$addr = [uint64]0x04260317056E
$dev = AwaitOp ([Windows.Devices.Bluetooth.BluetoothDevice]::FromBluetoothAddressAsync($addr)) ([Windows.Devices.Bluetooth.BluetoothDevice]) 10000
if ($null -eq $dev) { Write-Output "DEV-NULL"; exit 1 }
$res = AwaitOp ($dev.GetRfcommServicesAsync([Windows.Devices.Bluetooth.BluetoothCacheMode]::Uncached)) ([Windows.Devices.Bluetooth.Rfcomm.RfcommDeviceServicesResult]) 15000
$sp = $null
foreach ($s in $res.Services) { if ($s.ServiceId.Uuid -eq [guid]"00001101-0000-1000-8000-00805f9b34fb") { $sp = $s } }
if ($null -eq $sp) { Write-Output "NO-SPP"; exit 1 }
$sock = [Windows.Networking.Sockets.StreamSocket]::new()
if (-not (AwaitAct ($sock.ConnectAsync($sp.ConnectionHostName, $sp.ConnectionServiceName)) 20000)) {
    Write-Output "CONNECT-TIMEOUT"; exit 1
}
if ($Cmd -and $Cmd.Length -gt 0) {
    $wCtor = [Windows.Storage.Streams.DataWriter].GetConstructor(@($outType))
    $w = $wCtor.Invoke(@($sock.OutputStream))
    $w.WriteString($Cmd + "`r`n")
    $written = AwaitOp ($w.StoreAsync()) ([uint32]) 8000
    Write-Output ("TX " + $Cmd + " (" + $written + ")")
}
$rCtor = [Windows.Storage.Streams.DataReader].GetConstructor(@($inType))
$r = $rCtor.Invoke(@($sock.InputStream))
$sb = ""
$t0 = Get-Date
while (((Get-Date) - $t0).TotalSeconds -lt $Listen) {
    $cnt = AwaitOp ($r.LoadAsync(512)) ([uint32]) 20000
    if ($null -eq $cnt) { Write-Output "LOAD-TIMEOUT"; break }
    if ($cnt -eq 0) { Write-Output "EOF"; break }
    $sb += $r.ReadString($cnt)
    if ($sb.Length -gt 8000) { break }
}
Write-Output "---"
Write-Output $sb
try { $sock.Dispose() } catch { }

