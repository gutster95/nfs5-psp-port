# Deploys the engine + converted data to the portable PPSSPP memstick, runs the autotest and builds a contact
# sheet of the screenshots.
# Usage: powershell -ExecutionPolicy Bypass -File proto\run_ppsspp_test.ps1 [-Name run] [-Mode shots|bench]
#        [-Tracks all|alps,monaco1] [-Car 993] [-Timeout 1800]
param([string]$Name = "run", [string]$Mode = "shots", [string]$Tracks = "all", [string]$Car = "993", [int]$Traffic = 0, [int]$Direction = 0, [int]$Camera = 2,
      [int]$Timeout = 1800, [string]$Keys = "", [int]$Seconds = 10, [string]$FeTrack = "", [int]$FeLaps = 0, [int]$FeKoOpp = 0, [int]$FeForce = 0, [int]$FeReplay = 0,  [string]$FeScreen = "", [string]$Profile = "", [int]$Roof = 0, [int]$RearView = 0, [int]$Idle = 0, [int]$CamLog = 0, [int]$Startup = 0, [int]$Lights = 0, [int]$Slice = -1, [int]$View = -1, [int]$Night = -1, [int]$WxNode = -1, [int]$Offroad = 0, [int]$SmackTest = 0, [int]$Scene = 0, [int]$NoSmk = 0, [int]$SmackBox = 0, [int]$Cops = 0, [int]$FxOff = 0, [int]$Intro = 0, [int]$Mission = -1, [int]$Sweep = 0, [int]$SweepN = 0, [int]$Holes = 0, [int]$Decal = -1, [string]$FeScreens = "", [int]$MipBias = -8, [int]$CkSkip = 0, [int]$MemHog = 0, [int]$GridFirst = 0)
$root = Split-Path -Parent $PSScriptRoot
$game = "$root\emu\ppsspp\memstick\PSP\GAME\NFS5PROTO"
New-Item -ItemType Directory -Force $game | Out-Null
Copy-Item "$root\proto\src\EBOOT.PBP" $game -Force
robocopy "$root\proto\data" "$game\data" /MIR /NJH /NJS /NFL /NDL /XF *.bin | Out-Null
Remove-Item "$game\track.bin", "$game\car.bin" -ErrorAction SilentlyContinue
"mode $Mode`ntracks $Tracks`ncar $Car`nseconds $Seconds`nme 0`ntraffic $Traffic`ndirection $Direction`ncamera $Camera`nkeys $Keys`nfetrack $FeTrack`nfelaps $FeLaps`nfekoopp $FeKoOpp`nfeforce $FeForce`nfereplay $FeReplay`nfescreen $FeScreen`nprofile $Profile`nroof $Roof`nrearview $RearView`nidle $Idle`ncamlog $CamLog`nstartup $Startup`nlights $Lights`nslice $Slice`nview $View`nnight $Night`nwxnode $WxNode`noffroad $Offroad`nsmacktest $SmackTest`nscene $Scene`nnosmk $NoSmk`nsmackbox $SmackBox`ncops $Cops`nfxoff $FxOff`nintro $Intro`nmission $Mission`nsweep $Sweep`nsweepn $SweepN`nholes $Holes`ndecal $Decal`nfescreens $(if ($FeScreens) {1} else {0})`nmipbias $MipBias`nckskip $CkSkip`nmemhog $MemHog`ngridfirst $GridFirst" | Set-Content "$game\autotest.txt" -Encoding ascii
if ($FeScreens) { Copy-Item $FeScreens "$game\fescreens.txt" -Force }
Remove-Item "$game\results.txt", "$game\shot_*.bmp" -ErrorAction SilentlyContinue
$p = Start-Process "$root\emu\ppsspp\PPSSPPWindows64.exe" -ArgumentList "`"$game\EBOOT.PBP`"" -PassThru
$t0 = Get-Date
while (((Get-Date) - $t0).TotalSeconds -lt $Timeout) {
    Start-Sleep -Seconds 3
    if ((Test-Path "$game\results.txt") -and (Select-String -Path "$game\results.txt" -Pattern "^done" -Quiet)) { break }
    if ($p.HasExited) { break }
}
Start-Sleep 1
Stop-Process -Id $p.Id -Force -ErrorAction SilentlyContinue
"elapsed $([int]((Get-Date)-$t0).TotalSeconds)s"
if (Test-Path "$game\results.txt") { Get-Content "$game\results.txt" } else { "no results.txt" }
New-Item -ItemType Directory -Force "$root\proto\shots" | Out-Null
python -I -c "from PIL import Image, ImageDraw; import glob,sys,os; fs=sorted(glob.glob(sys.argv[1]+'/shot_*.bmp')); cols=4; s=Image.new('RGB',(480*cols,272*((len(fs)+cols-1)//cols)),'white'); [ (s.paste(Image.open(f).convert('RGB'),((i%cols)*480,(i//cols)*272)), ImageDraw.Draw(s).text(((i%cols)*480+4,(i//cols)*272+258),os.path.basename(f),fill=(255,255,0))) for i,f in enumerate(fs)]; s.save(sys.argv[2]); print(len(fs),'shots ->',sys.argv[2])" "$game" "$root\proto\shots\${Name}_sheet.png"
