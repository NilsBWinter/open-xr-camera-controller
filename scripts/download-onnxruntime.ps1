# Downloads Microsoft's ONNX Runtime for Windows (pinned version and
# checksum) into target\download and copies its DLLs next to the built
# program (target\debug, target\release), where the app loads them from
# (`load-dynamic`, see Cargo.toml). Run once after a fresh clone or
# `cargo clean`; scripts/package-windows.ps1 runs it too.
#
# Prints the folder of the unpacked release (DLLs in lib\, licenses at the
# top), for the packaging script.
$ErrorActionPreference = 'Stop'
Set-Location (Join-Path $PSScriptRoot '..')

# Must match the API version of the `ort` crate (api-31 -> 1.31).
$ortVersion = '1.31.0'
$ortZip = "onnxruntime-win-x64-$ortVersion.zip"
$ortSha256 = '3958d8a44984160692c1b4ffd0de3cb48f8c39f9d34bb31e433db06e30b82195'

$cache = "target\download\$ortZip"
if (-not (Test-Path $cache)) {
    New-Item -ItemType Directory -Force (Split-Path $cache) | Out-Null
    Invoke-WebRequest "https://github.com/microsoft/onnxruntime/releases/download/v$ortVersion/$ortZip" -OutFile $cache
}
if ((Get-FileHash $cache -Algorithm SHA256).Hash -ne $ortSha256) { throw "${ortZip}: wrong checksum" }
$dir = "target\download\onnxruntime-win-x64-$ortVersion"
if (-not (Test-Path $dir)) { Expand-Archive $cache -DestinationPath 'target\download' }

foreach ($profile in 'debug', 'release') {
    New-Item -ItemType Directory -Force "target\$profile" | Out-Null
    Copy-Item "$dir\lib\onnxruntime.dll", "$dir\lib\onnxruntime_providers_shared.dll" "target\$profile"
}
Write-Host "ONNX Runtime $ortVersion copied to target\debug and target\release"
(Resolve-Path $dir).Path
