$ErrorActionPreference = "Stop"

$destination = Join-Path $PSScriptRoot "upstream\dashes.bin"
$url = "https://raw.githubusercontent.com/Vermatten/Zolfy-Botpack/7bd475996c9f4d44bc1d71893c4e8037c54f5dd8/Zolfy/rlbot/dashes.bin"

Write-Host "Downloading the pinned current Zolfy dash-plan library..."
Invoke-WebRequest -UseBasicParsing -Uri $url -OutFile $destination

$size = (Get-Item $destination).Length
if ($size -ne 8240000) {
    Remove-Item $destination -ErrorAction SilentlyContinue
    throw "Unexpected dashes.bin size: $size bytes (expected 8240000)."
}

Write-Host "Verified dashes.bin ($size bytes) at $destination"
