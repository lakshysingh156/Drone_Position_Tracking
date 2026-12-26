# Creates the "ROS 2 Terminal" shortcut on the Windows desktop.
# It opens Windows Terminal (or falls back to wsl.exe) with the Ubuntu-22.04
# WSL distribution, whose .bashrc already sources ROS 2 Humble + the workspace.
#
# Run from Windows PowerShell:  powershell -ExecutionPolicy Bypass -File setup\windows_create_shortcut.ps1

$desktop = [Environment]::GetFolderPath('Desktop')
$lnkPath = Join-Path $desktop 'ROS 2 Terminal.lnk'
$wt = Join-Path $env:LOCALAPPDATA 'Microsoft\WindowsApps\wt.exe'
$wsl = Join-Path $env:SystemRoot 'System32\wsl.exe'

$shell = New-Object -ComObject WScript.Shell
$lnk = $shell.CreateShortcut($lnkPath)

if (Test-Path $wt) {
    $lnk.TargetPath = $wt
    $lnk.Arguments = '-w -1 new-tab --title "ROS 2 Humble" wsl.exe -d Ubuntu-22.04 --cd ~'
} else {
    $lnk.TargetPath = $wsl
    $lnk.Arguments = '-d Ubuntu-22.04 --cd ~'
}
$lnk.WorkingDirectory = $env:USERPROFILE
$lnk.IconLocation = "$wsl,0"
$lnk.Description = 'ROS 2 Humble terminal (Ubuntu 22.04 on WSL2) - sources /opt/ros/humble and ~/ros2_ws'
$lnk.Save()

Write-Host "Shortcut created: $lnkPath"
