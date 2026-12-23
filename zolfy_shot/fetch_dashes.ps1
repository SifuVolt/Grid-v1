$ErrorActionPreference = "Stop"

$root = Split-Path -Parent $PSScriptRoot
$destination = Join-Path $PSScriptRoot "upstream\dashes.bin"
$url = "https://raw.githubusercontent.com/Vermatten/Zolfy-Botpack/f6d957ab670e2f5a7776e594b1610cef416fd503/Zolfy/rlbot/dashes.bin"

Write-Host "Downloading the archived Zolfy dash-plan library..."
Invoke-WebRequest -Uri $url -OutFile $destination

$size = (Get-Item $destination).Length
if ($size -ne 8240000) {
    Remove-Item $destination -ErrorAction SilentlyContinue
    throw "Unexpected dashes.bin size: $size bytes (expected 8240000)."
}

Write-Host "Verified dashes.bin ($size bytes) at $destination"
