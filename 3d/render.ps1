# Buat ulang data PCB, gambar render, STL cetak, dan cek tabrakan model 3D drone.
# Jalankan dari PowerShell:  powershell -ExecutionPolicy Bypass -File D:\drone\3d\render.ps1
#   -SkipStl    hanya gambar (cepat, beberapa detik). Tanpa ini total sekitar 8 menit
#               (STL frame/tray/dudukan kamera + 7 cek tabrakan).
param([switch]$SkipStl)

# OpenSCAD menulis log ke stderr; jangan jadikan itu error terminating di PowerShell 5.1
$ErrorActionPreference = "Continue"
$Here = $PSScriptRoot
$Scad = "D:\OpenSCAD\openscad.com"
$KiPy = "D:\KiCad\bin\python.exe"

# PowerShell 5.1 membuang tanda kutip di argumen program native, jadi kutip harus di-escape: part=\"frame\"
function Invoke-Scad([string]$Part, [string[]]$Extra) {
    $a = @("-D", "part=\`"$Part\`"") + $Extra + @("drone.scad")
    $log = & $Scad @a 2>&1 | ForEach-Object { "$_" } | Out-String
    if ($log -match "ERROR|unknown variable|Assertion") {
        Write-Host "  GAGAL ($Part):" -ForegroundColor Red
        Write-Host ($log -split "`n" | Select-String "ERROR|WARNING|Assertion" | Out-String)
        return $null
    }
    return $log
}

Push-Location $Here
try {
    # 1. Data PCB dari KiCad
    & $KiPy (Join-Path $Here "..\generator\gen_scad.py") | Select-Object -First 1

    # 2. Gambar
    New-Item -ItemType Directory -Force render, stl, check | Out-Null
    $views = @(
        @{ f = "iso_depan.png"; cam = "0,0,2,55,0,215,175";   sz = "1600,1200"; p = "assembly" },
        @{ f = "iso_bawah.png"; cam = "0,0,-2,125,0,150,175"; sz = "1600,1200"; p = "assembly" },
        @{ f = "atas.png";      cam = "0,0,0,0,0,0,190";      sz = "1200,1200"; p = "assembly"; o = $true },
        @{ f = "bawah.png";     cam = "0,0,0,180,0,0,190";    sz = "1200,1200"; p = "assembly"; o = $true },
        @{ f = "samping.png";   cam = "0,0,3,90,0,90,150";    sz = "1600,800";  p = "assembly"; o = $true },
        @{ f = "terurai.png";   cam = "0,0,4,70,0,200,300";   sz = "1400,1600"; p = "exploded" },
        @{ f = "kamera.png";    cam = "2,4,10,55,0,215,120";  sz = "1600,1200"; p = "assembly" },
        @{ f = "kamera_samping.png"; cam = "2,6,10,90,0,90,75"; sz = "1600,1000"; p = "assembly"; o = $true }
    )
    foreach ($v in $views) {
        $x = @("-o", "render\$($v.f)", "--imgsize=$($v.sz)", "--camera=$($v.cam)", "--colorscheme=Tomorrow")
        if ($v.o) { $x += "--projection=o" }
        if ($null -ne (Invoke-Scad $v.p $x)) { Write-Host "render\$($v.f)" }
    }

    if (-not $SkipStl) {
        # 3. STL untuk dicetak
        foreach ($p in "frame", "tray", "cam_mount") {
            $log = Invoke-Scad $p @("-o", "stl\$p.stl")
            if ($null -ne $log -and $log -notmatch "top level object is empty") { Write-Host "stl\$p.stl" }
            elseif ($null -ne $log) { Write-Host "  stl\$p.stl KOSONG" -ForegroundColor Red }
        }
        # 4. Cek tabrakan: hasil irisan harus kosong
        foreach ($c in "check_prop_fc", "check_frame_fc", "check_prop_frame", "check_battery",
                       "check_prop_camera", "check_camera_fc", "check_camera_antenna") {
            Remove-Item "check\$c.stl" -ErrorAction SilentlyContinue
            $log = Invoke-Scad $c @("-o", "check\$c.stl")
            if ($null -eq $log) { continue }
            if ($log -match "top level object is empty") { Write-Host "$c : OK (tidak ada tabrakan)" }
            else { Write-Host "$c : ADA TABRAKAN -> buka check\$c.stl" -ForegroundColor Red }
        }
    }
} finally { Pop-Location }
