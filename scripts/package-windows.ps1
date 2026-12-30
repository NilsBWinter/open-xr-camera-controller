# Builds the Windows release package on Windows with the MSVC toolchain:
# dist\Open-XR-Camera-Controller-<version>-windows-x64.zip with the app, the
# SteamVR driver DLL, ONNX Runtime, the models and the driver registration
# script. Run by .github/workflows/release.yml.
#
# The driver must be built with MSVC: SteamVR is, and MinGW's GCC passes a
# returned struct (DriverPose_t GetPose()) in other registers.
# Needs: Rust (x86_64-pc-windows-msvc), Visual Studio Build Tools (C++), bash
# + curl for the model download (Git for Windows).
$ErrorActionPreference = 'Stop'
Set-Location (Join-Path $PSScriptRoot '..')

$version = (Select-String -Path Cargo.toml -Pattern '^version = "(.*)"' | Select-Object -First 1).Matches[0].Groups[1].Value
$name = "Open-XR-Camera-Controller-$version-windows-x64"
$out = "dist\$name"

# ONNX Runtime for Windows (Microsoft's release; the app loads its DLL at
# start). Must match the API version of the `ort` crate (api-31 -> 1.31).
$ortVersion = '1.31.0'
$ortZip = "onnxruntime-win-x64-$ortVersion.zip"
$ortSha256 = '3958d8a44984160692c1b4ffd0de3cb48f8c39f9d34bb31e433db06e30b82195'

function Check($what) { if ($LASTEXITCODE -ne 0) { throw "$what failed ($LASTEXITCODE)" } }

cargo build --release; Check 'cargo build'
bash scripts/download-models.sh; Check 'model download'

# The driver DLL, built with MSVC (static runtime: no redistributable needed).
$vswhere = "${env:ProgramFiles(x86)}\Microsoft Visual Studio\Installer\vswhere.exe"
$vs = & $vswhere -latest -products * -requires Microsoft.VisualStudio.Component.VC.Tools.x86.x64 -property installationPath
Import-Module (Join-Path $vs 'Common7\Tools\Microsoft.VisualStudio.DevShell.dll')
Enter-VsDevShell -VsInstallPath $vs -SkipAutomaticLocation -DevCmdArguments '-arch=x64 -host_arch=x64'
$build = 'target\driver-msvc'
New-Item -ItemType Directory -Force $build | Out-Null
cl /nologo /std:c++17 /O2 /EHsc /MT /LD /W3 `
    /external:W0 /external:I vr-driver\third_party\openvr /external:I vr-driver\third_party\openvr_samples `
    vr-driver\src\driver.cpp vr-driver\third_party\openvr_samples\hand_simulation.cpp `
    /Fo"$build\\" /Fe"$build\driver_oxr_camera.dll" /link ws2_32.lib
Check 'driver build'

$ortCache = "target\download\$ortZip"
if (-not (Test-Path $ortCache)) {
    New-Item -ItemType Directory -Force (Split-Path $ortCache) | Out-Null
    Invoke-WebRequest "https://github.com/microsoft/onnxruntime/releases/download/v$ortVersion/$ortZip" -OutFile $ortCache
}
if ((Get-FileHash $ortCache -Algorithm SHA256).Hash -ne $ortSha256) { throw "${ortZip}: wrong checksum" }
$ortDir = "target\download\onnxruntime-win-x64-$ortVersion"
if (-not (Test-Path $ortDir)) { Expand-Archive $ortCache -DestinationPath 'target\download' }

if (Test-Path $out) { Remove-Item -Recurse -Force $out }
New-Item -ItemType Directory -Force "$out\models", "$out\oxr_camera\bin\win64", "$out\licenses\onnxruntime" | Out-Null
Copy-Item 'target\release\Open-XR-Camera-Controller.exe' $out
Copy-Item "$ortDir\lib\onnxruntime.dll", "$ortDir\lib\onnxruntime_providers_shared.dll" $out
Copy-Item "$ortDir\LICENSE", "$ortDir\ThirdPartyNotices.txt" "$out\licenses\onnxruntime"
Copy-Item models\*.onnx "$out\models"
Copy-Item vr-driver\oxr_camera\driver.vrdrivermanifest "$out\oxr_camera"
Copy-Item "$build\driver_oxr_camera.dll" "$out\oxr_camera\bin\win64"
Copy-Item scripts\register-vr-driver.ps1 $out
Copy-Item LICENSE "$out\licenses\LICENSE"
Copy-Item vr-driver\third_party\openvr\LICENSE "$out\licenses\openvr-LICENSE"
Copy-Item vr-driver\third_party\openvr_samples\LICENSE "$out\licenses\openvr_samples-LICENSE"
@'
Open XR Camera Controller (Windows x64)

1. Close SteamVR, then register the SteamVR driver once: right-click
   register-vr-driver.ps1 > "Run with PowerShell", or in PowerShell:
     powershell -ExecutionPolicy Bypass -File register-vr-driver.ps1
   (add -Remove to undo).
2. Start Open-XR-Camera-Controller.exe from this folder.
   The virtual gamepad is not available on Windows yet; the VR controllers are.
3. Voice hints use the Windows speech voice on the default audio output.

Models: MoveNet Lightning and MediaPipe hand landmarks (Google, Apache-2.0),
ONNX conversions by Xenova and OpenCV Zoo. ONNX Runtime: Microsoft, MIT.
'@ | Set-Content -Encoding utf8 "$out\README.txt"

Compress-Archive -Force -Path $out -DestinationPath "dist\$name.zip"
Write-Host "Package ready: dist\$name.zip"
