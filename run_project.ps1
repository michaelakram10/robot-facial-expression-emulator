# run_project.ps1 - full pipeline:
#   vision_tracker.py --UDP 5005--> FaceDigitalTwin.slx (CAD twin) --USB serial--> Uno + PCA9685
#
# Usage: .\run_project.bat [-Com COM5|auto|none] [-Camera 0] [-Photo PATH] [-NoTracker] [-DryRun]
#   -NoTracker  twin only, packets come from the phone app (docs/phone_system.md)
#   -Com COM5  (default) the Uno; twin only (with a warning) if COM5 is not plugged in
#   -Com auto  the only COM port
#   -Com none  twin only, the head is not driven
# Stop:  q in the tracker window, then Stop in Simulink (servos return to centre).

param(
    [string]$Com = "COM5",
    [int]$Port = 5005,
    [int]$Camera = 0,
    [string]$Photo = "",
    [switch]$NoTracker,
    [switch]$Bridge,
    [switch]$DryRun
)

$ErrorActionPreference = "Stop"
$proj = Split-Path -Parent $MyInvocation.MyCommand.Path

if ($Port -ne 5005) {
    throw "FaceDigitalTwin.slx listens on 5005. Rebuild the model to change the port."
}

$pyCmd = Get-Command py -ErrorAction SilentlyContinue
if (-not $pyCmd) {
    throw "Python launcher 'py' not found (Python 3.12 with opencv/mediapipe required)."
}
$python = (& $pyCmd.Source -3.12 -c "import sys; print(sys.executable)" 2>$null | Select-Object -First 1)
if (-not $python -or -not (Test-Path -LiteralPath $python)) {
    throw "Python 3.12 not found. Install it with: py -3.12 -m pip install -r requirements.txt"
}

$matlab = "M:\Matlab\bin\matlab.exe"
if (-not (Test-Path -LiteralPath $matlab)) {
    $cmd = Get-Command matlab -ErrorAction SilentlyContinue
    if ($cmd) { $matlab = $cmd.Source } else { throw "MATLAB not found." }
}

foreach ($file in @('FaceDigitalTwin.slx', 'face_landmarker.task', 'vision_tracker.py',
                    'face_hw.m', 'face_config.m', 'cad\bodies\bodies.json')) {
    if (-not (Test-Path -LiteralPath (Join-Path $proj $file))) {
        throw "Missing $file in $proj"
    }
}

# serial port for the head
$ports = @([System.IO.Ports.SerialPort]::GetPortNames())
if ($Com -eq "auto") {
    if ($ports.Count -eq 0) {
        Write-Warning "No COM port found: the twin runs, the head is not driven. Plug in the Uno or pass -Com."
        $Com = "none"
    } elseif ($ports.Count -gt 1) {
        throw "Several COM ports ($($ports -join ', ')). Pass -Com COMx."
    } else {
        $Com = $ports[0]
    }
} elseif ($Com -ne "none" -and $Com -ne "mock" -and ($ports -notcontains $Com)) {
    Write-Warning "$Com not found (ports: $($ports -join ', ')): the twin runs, the head is not driven."
    $Com = "none"
}

$trackerArgs = @('vision_tracker.py', '--port', "$Port")
if ($Photo) {
    $trackerArgs += @('--photo', ('"' + $Photo + '"'))
} else {
    $trackerArgs += @('--camera', "$Camera")
}

$phone = [int][bool]$NoTracker      # face_udp.m corrects the phone's neck axes
$matlabCmd = "setenv('FACE_COM','$Com'); setenv('FACE_PHONE','$phone');open_system('FaceDigitalTwin'); " +
             "set_param('FaceDigitalTwin','SimMechanicsOpenEditorOnUpdate','on'); " +
             "set_param('FaceDigitalTwin/Preset','Value','-1'); set_param('FaceDigitalTwin/EStop','Value','0'); " +
             "set_param('FaceDigitalTwin','SimulationCommand','start'); disp('Twin running on UDP $Port, head on $Com')"

if ($DryRun) {
    Write-Host "Head: $Com"
    Write-Host "$matlab -sd `"$proj`" -r `"$matlabCmd`""
    if (-not $NoTracker) { Write-Host "$python $($trackerArgs -join ' ')" }
    return
}

if (Get-NetUDPEndpoint -LocalPort $Port -ErrorAction SilentlyContinue) {
    throw "UDP $Port is in use. Close the old MATLAB session (or serial_bridge.py) first."
}

Write-Host "1) Starting MATLAB: Simulink CAD twin + head on $Com (UDP $Port) ..."
Start-Process -FilePath $matlab -ArgumentList @('-sd', ('"' + $proj + '"'), '-r', ('"' + $matlabCmd + '"')) | Out-Null

$deadline = (Get-Date).AddSeconds(180)
while (-not (Get-NetUDPEndpoint -LocalPort $Port -ErrorAction SilentlyContinue)) {
    if ((Get-Date) -gt $deadline) {
        throw "MATLAB did not open UDP $Port. Check its command window for errors."
    }
    Start-Sleep -Milliseconds 500
}

if ($NoTracker) {
    if ($Bridge) {
        if (Get-NetUDPEndpoint -LocalPort 5006 -ErrorAction SilentlyContinue) {
            Write-Host "Twin ready. The phone bridge window is already open."
        } else {
            Start-Process -FilePath $python -ArgumentList 'phone_bridge.py' -WorkingDirectory $proj | Out-Null
            Write-Host "Twin ready. Open the app: it finds this laptop by itself (audio included)."
            Write-Host "If it keeps searching, type this PC's IP as 'Robot head IP' in Settings."
        }
    } else {
        Write-Host "Twin ready: set this PC's IP as 'Laptop twin IP' in the phone app."
    }
    return
}
Write-Host "2) Starting Python tracker ..."
Start-Process -FilePath $python -ArgumentList $trackerArgs -WorkingDirectory $proj | Out-Null

Write-Host "Tracker: q quit | 0-4 presets | l live | c recalibrate | t train | e lock"
Write-Host "Simulink: Preset block 0..4 = test poses, EStop = 1 centres the head,"
Write-Host "          HW Enable = 0 stops sending to the head. Stop = servos back to centre."
