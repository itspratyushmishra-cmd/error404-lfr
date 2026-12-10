import json
import os
import re
import subprocess

PS_HOTSPOT_SCRIPT = r"""
param([string]$Action)
$ErrorActionPreference = 'Stop'
Add-Type -AssemblyName System.Runtime.WindowsRuntime
$asTaskGeneric = ([System.WindowsRuntimeSystemExtensions].GetMethods() | Where-Object {
    $_.Name -eq 'AsTask' -and $_.GetParameters().Count -eq 1 -and
    $_.GetParameters()[0].ParameterType.Name -eq 'IAsyncOperation`1'
})[0]
Function Await($WinRtTask, $ResultType) {
    $asTask = $asTaskGeneric.MakeGenericMethod($ResultType)
    $netTask = $asTask.Invoke($null, @($WinRtTask))
    $netTask.Wait(-1) | Out-Null
    $netTask.Result
}

$profile = [Windows.Networking.Connectivity.NetworkInformation,Windows.Networking.Connectivity,ContentType=WindowsRuntime]::GetInternetConnectionProfile()
if ($null -eq $profile) {
    $profiles = [Windows.Networking.Connectivity.NetworkInformation,Windows.Networking.Connectivity,ContentType=WindowsRuntime]::GetConnectionProfiles()
    if ($profiles.Count -gt 0) { $profile = $profiles[0] }
}
if ($null -eq $profile) {
    @{ ok = $false; state = "NoProfile"; error = "No active network adapter found for WinRT hotspot." } | ConvertTo-Json -Compress
    exit 0
}
$mgr = [Windows.Networking.NetworkOperators.NetworkOperatorTetheringManager,Windows.Networking.NetworkOperators,ContentType=WindowsRuntime]::CreateFromConnectionProfile($profile)
if ($Action -eq 'start') {
    $null = Await ($mgr.StartTetheringAsync()) ([Windows.Networking.NetworkOperators.NetworkOperatorTetheringOperationResult])
} elseif ($Action -eq 'stop') {
    $null = Await ($mgr.StopTetheringAsync()) ([Windows.Networking.NetworkOperators.NetworkOperatorTetheringOperationResult])
}
$cfg = $mgr.GetCurrentAccessPointConfiguration()
@{
    ok = $true
    state = $mgr.TetheringOperationalState.ToString()
    ssid = $cfg.Ssid
    passphrase = $cfg.Passphrase
    clients = $mgr.ClientCount
} | ConvertTo-Json -Compress
"""


def _detect_hotspot_ip() -> str:
    if os.name != "nt":
        return ""
    try:
        out = subprocess.check_output(["ipconfig"], text=True, errors="ignore", timeout=5)
        for m in re.finditer(r"192\.168\.137\.\d+", out):
            return m.group(0)
    except Exception:
        pass
    return "192.168.137.1"


def _run_ps(action: str) -> dict:
    if os.name != "nt":
        return {"ok": False, "state": "Unsupported", "active": False, "error": "Windows only"}
    try:
        res = subprocess.run(
            ["powershell", "-NoProfile", "-ExecutionPolicy", "Bypass", "-Command", PS_HOTSPOT_SCRIPT, "-Action", action],
            capture_output=True, text=True, timeout=20,
            creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0),
        )
        raw = (res.stdout or "").strip().splitlines()
        data = json.loads(raw[-1]) if raw else {"ok": False, "error": (res.stderr or "").strip()[:300]}
        state = str(data.get("state") or "Unknown")
        data["active"] = state.lower() == "on"
        data["ip"] = _detect_hotspot_ip() if data["active"] else ""
        return data
    except Exception as exc:
        return {"ok": False, "state": "Error", "active": False, "error": str(exc)}


def get_hotspot_status() -> dict:
    return _run_ps("status")


def start_hotspot() -> dict:
    return _run_ps("start")


def stop_hotspot() -> dict:
    return _run_ps("stop")


def open_hotspot_settings() -> None:
    if os.name == "nt":
        os.startfile("ms-settings:network-mobilehotspot")  # type: ignore[attr-defined]
