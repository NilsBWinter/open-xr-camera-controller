# Builds the SteamVR driver DLL on Windows with MSVC into
# vr-driver\oxr_camera\bin\win64\, the folder register-vr-driver.ps1
# registers (Linux: make -C vr-driver).
#
# Must be MSVC: SteamVR is, and MinGW's GCC returns structs
# (DriverPose_t GetPose()) in other registers. Static C++ runtime (/MT): no
# redistributable needed. Needs Visual Studio or its Build Tools with C++.
$ErrorActionPreference = 'Stop'
Set-Location (Join-Path $PSScriptRoot '..')

$vswhere = "${env:ProgramFiles(x86)}\Microsoft Visual Studio\Installer\vswhere.exe"
$vs = & $vswhere -latest -products * -requires Microsoft.VisualStudio.Component.VC.Tools.x86.x64 -property installationPath
if (-not $vs) { throw 'Visual Studio with the C++ tools (MSVC x64) not found' }
Import-Module (Join-Path $vs 'Common7\Tools\Microsoft.VisualStudio.DevShell.dll')
Enter-VsDevShell -VsInstallPath $vs -SkipAutomaticLocation -DevCmdArguments '-arch=x64 -host_arch=x64' | Out-Null

$out = 'vr-driver\oxr_camera\bin\win64'
$obj = 'target\driver-msvc'
New-Item -ItemType Directory -Force $out, $obj | Out-Null
$includes = '/external:W0', '/external:I', 'vr-driver\third_party\openvr', '/external:I', 'vr-driver\third_party\openvr_samples'
$flags = '/nologo', '/std:c++17', '/O2', '/EHsc', '/MT', '/c'
# Valve's sample code is kept unmodified; its warnings are silenced (/w),
# as with -w on Linux.
cl @flags /W3 @includes vr-driver\src\driver.cpp /Fo"$obj\driver.obj" | Out-Host
if ($LASTEXITCODE -eq 0) {
    cl @flags /w @includes vr-driver\third_party\openvr_samples\hand_simulation.cpp /Fo"$obj\hand.obj" | Out-Host
}
if ($LASTEXITCODE -eq 0) {
    link /nologo /DLL /OUT:"$out\driver_oxr_camera.dll" /IMPLIB:"$obj\driver_oxr_camera.lib" `
        "$obj\driver.obj" "$obj\hand.obj" ws2_32.lib | Out-Host
}
if ($LASTEXITCODE -ne 0) { throw "driver build failed ($LASTEXITCODE)" }
Write-Host "Built $out\driver_oxr_camera.dll"
